"""Generate or verify synthetic AP214 stock using only Python and cadquery-ocp-novtk 8.0.1.2.0."""

import argparse
import io
import json
import math
import re
from hashlib import sha256
from pathlib import Path

import OCP
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepGProp import BRepGProp
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.collections import Sequence_TCollection_AsciiString as Sequence
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Message import Message_Messenger
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_OUT, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

# Independent acceptance data. Bounds are xmin, ymin, zmin, xmax, ymax, zmax.
# Cylinder tuples are x, y, radius, zmin, zmax.
EXPECTED = {
    "near.step": (
        (-36, -24, -6, 36, 24, 3),
        20736 - 179 * math.pi,
        [(-20, -9, 3, 0, 3), (3, -1, 6, -6, 0), (19, -10, 2, 0, 2.5)],
        [],
    ),
    "far.step": (
        (-36, -24, 8, 36, 24, 18),
        21120 - 194.125 * math.pi,
        [(3, -1, 6, 12, 18), (22, 6, 2.5, 8.5, 12)],
        [(-6, 9, 8, 10, 15, 8)],
    ),
    "donor.step": (
        (8, -26, 3, 68, 14, 14),
        18640 - 8 * math.pi,
        [(21, -14, 3, 3, 11), (51, 0, 2, 3, 14), (51, 0, 6, 11, 14)],
        [(58, -26, 3, 58, -19, 11), (58, -19, 3, 68, -19, 11)],
    ),
}
# Material and void probes avoid boundaries and distinguish projections from cuts.
PROBES = {
    "near.step": {
        TopAbs_IN: [(-20, -9, 2.9), (19, -10, 2.4), (-25, 10, -1)],
        TopAbs_OUT: [(3, -1, -3), (-25, 10, 1)],
    },
    "far.step": {
        TopAbs_IN: [(2, 12, 8.1), (22, 6, 8.6), (-25, 10, 13)],
        TopAbs_OUT: [(3, -1, 15), (-25, 10, 11)],
    },
    "donor.step": {
        TopAbs_IN: [(54, 0, 13), (57, -22, 5), (64, -18, 5)],
        TopAbs_OUT: [(51, 0, 13), (51, 0, 4), (21, -14, 4), (64, -22, 5)],
    },
}
HEADER = """ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Solid'),'2;1');
FILE_NAME('stock','2000-01-01T00:00:00',(''),(''),'OCCT','OCCT','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));
ENDSEC;
DATA;
"""


def check(condition, detail):
    if not condition:
        raise ValueError(detail)


def pieces(shape, kind):
    explorer = TopExp_Explorer(shape, kind)
    while explorer.More():
        yield explorer.Current()
        explorer.Next()


def box(x, y, z, dx, dy, dz):
    return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz).Shape()


def cylinder(x, y, r, z0, z1):
    axis = gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1))
    return BRepPrimAPI_MakeCylinder(axis, r, z1 - z0).Shape()


def boolean(operation, stock, tool):
    result = operation(stock, tool)
    check(result.IsDone(), "Boolean operation failed")
    result.SimplifyResult()
    solids = list(pieces(result.Shape(), TopAbs_SOLID))
    check(len(solids) == 1, "Expected a single solid")
    return solids[0]


def make_solids():
    # All cutters overrun the part. Each projection overlaps its plate by 0.5 mm.
    near = box(-36, -24, -6, 72, 48, 6)
    near = boolean(BRepAlgoAPI_Fuse, near, cylinder(-20, -9, 3, -0.5, 3))
    near = boolean(BRepAlgoAPI_Fuse, near, cylinder(19, -10, 2, -0.5, 2.5))
    yield "near.step", boolean(BRepAlgoAPI_Cut, near, cylinder(3, -1, 6, -7, 1))

    far = box(-36, -24, 12, 72, 48, 6)
    far = boolean(BRepAlgoAPI_Fuse, far, box(-6, 9, 8, 16, 6, 4.5))
    far = boolean(BRepAlgoAPI_Fuse, far, cylinder(22, 6, 2.5, 8.5, 12.5))
    yield "far.step", boolean(BRepAlgoAPI_Cut, far, cylinder(3, -1, 6, 11, 19))

    donor = box(8, -26, 3, 60, 40, 8)
    donor = boolean(BRepAlgoAPI_Cut, donor, box(58, -27, 2, 11, 8, 10))
    donor = boolean(BRepAlgoAPI_Fuse, donor, cylinder(51, 0, 6, 10.5, 14))
    donor = boolean(BRepAlgoAPI_Cut, donor, cylinder(51, 0, 2, 2, 15))
    yield "donor.step", boolean(BRepAlgoAPI_Cut, donor, cylinder(21, -14, 3, 2, 12))


def export(shape):
    writer = STEPControl_Writer()
    messenger = Message_Messenger()
    messenger.ChangePrinters().Clear()
    writer.WS().TransferWriter().FinderProcess().SetMessenger(messenger)
    check(writer.Transfer(shape, STEPControl_AsIs) == IFSelect_RetDone, "Transfer failed")
    stream = io.BytesIO()
    check(writer.WriteStream(stream) == IFSelect_RetDone, "STEP write failed")
    raw = stream.getvalue().decode("ascii").replace("\r\n", "\n")
    header, data = raw.split("\nDATA;\n")
    check("FILE_SCHEMA(('AUTOMOTIVE_DESIGN " in header, "Expected AP214")
    data, count = re.subn(r"'Open CASCADE STEP translator [^']*'", "'stock'", data)
    check(count == 2, "Unexpected product metadata")
    return (HEADER + data).encode("ascii")


def bounds(shape):
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, b, False, False)
    return (*b.CornerMin().Coord(), *b.CornerMax().Coord())


def close(seq, expected):
    return all(abs(a - b) < 1e-7 for a, b in zip(seq, expected, strict=True))


def verify(name, data):
    target, volume, required_cylinders, required_planes = EXPECTED[name]
    text = data.decode("ascii")
    check(text.startswith(HEADER), "Unexpected STEP header")
    allowed = {
        "",
        "stock",
        "international standard",
        "automotive_design",
        "design",
        "part",
        "part definition",
        "mechanical",
        "core data for automotive mechanical design processes",
        "2D SPACE",
        "3D Context with UNIT and UNCERTAINTY",
        "Context #1",
        "confusion accuracy",
        "distance_accuracy_value",
    }
    extra = set(re.findall(r"'([^']*)'", text[len(HEADER) :])) - allowed
    check(not extra, f"Unexpected text in STEP body: {extra!r}")
    reader = STEPControl_Reader()
    check(reader.ReadStream(name, io.BytesIO(data)) == IFSelect_RetDone, "STEP read failed")
    lengths = Sequence()
    reader.FileUnits(lengths, Sequence(), Sequence())
    check(lengths.Length() == 1 and lengths.Value(1).ToCString() == "millimetre", "Units")
    check(reader.NbRootsForTransfer() == 1 and reader.TransferRoots() == 1, "Root count")
    shape = reader.OneShape()
    check(reader.NbShapes() == 1 and shape.ShapeType() == TopAbs_SOLID, "Single solid")
    shells = list(pieces(shape, TopAbs_SHELL))
    check(len(shells) == 1 and BRep_Tool.IsClosed_s(shells[0]), "Expected one closed shell")
    check(BRepCheck_Analyzer(shape).IsValid(), "Invalid solid")
    extent = bounds(shape)
    check(close(extent, target), f"{name} bounds: {extent}")
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props, True)
    check(abs(props.Mass() - volume) < 1e-7, f"{name} volume: {props.Mass()}")
    planes = []
    cylinders = []
    for face in pieces(shape, TopAbs_FACE):
        surface = BRepAdaptor_Surface(TopoDS.Face(face))
        if surface.GetType() == GeomAbs_Plane:
            planes.append(bounds(face))
        else:
            check(surface.GetType() == GeomAbs_Cylinder, "Unexpected curved face")
            cyl = surface.Cylinder()
            check(abs(cyl.Axis().Direction().Z()) > 1 - 1e-12, "Axis tilt")
            x, y, _ = cyl.Location().Coord()
            bb = bounds(face)
            cylinders.append((x, y, cyl.Radius(), bb[2], bb[5]))
    cylinders.sort()
    for actual, expected in zip(cylinders, required_cylinders, strict=True):
        check(close(actual, expected), f"{name} cylinder: {actual}")
    for plane in required_planes:
        check(any(close(item, plane) for item in planes), f"{name} plane missing: {plane}")
    classifier = BRepClass3d_SolidClassifier(shape)
    for state, points in PROBES[name].items():
        for point in points:
            classifier.Perform(gp_Pnt(*point), 1e-7)
            check(classifier.State() == state, f"{name} material mismatch at {point}")
    return {
        "sha256": sha256(data).hexdigest(),
        "bytes": len(data),
        "unit": "millimetre",
        "valid": True,
        "solids": 1,
        "closed_shells": 1,
        "bounds_xyz_min_max_mm": extent,
        "center_of_mass_mm": props.CentreOfMass().Coord(),
        "volume_analytic_mm3": volume,
        "volume_read_mm3": props.Mass(),
        "volume_absolute_error_mm3": abs(props.Mass() - volume),
        "cylinders_x_y_r_zmin_zmax_mm": cylinders,
        "planar_face_count": len(planes),
        "checked_key_or_notch_faces_mm": required_planes,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument(
        "--verify", action="store_true", help="Read existing stock and evidence only"
    )
    args = parser.parse_args()
    root = args.directory
    proof = root / "evidence.json"
    if args.verify:
        for path in [proof, *(root / name for name in EXPECTED)]:
            check(path.is_file() and not path.is_symlink(), f"Expected plain file: {path.name}")
        saved = json.loads(proof.read_bytes())
    else:
        root.mkdir(parents=True, exist_ok=True)
        for path in [proof, *(root / name for name in EXPECTED)]:
            check(not path.exists() and not path.is_symlink(), f"Refusing overwrite: {path.name}")
        payload = {name: export(solid) for name, solid in make_solids()}
        for name, data in payload.items():
            verify(name, data)
        for name, data in payload.items():
            with (root / name).open("xb") as stream:
                stream.write(data)
    files = {name: verify(name, (root / name).read_bytes()) for name in EXPECTED}
    if args.verify:
        for name, item in files.items():
            check(item["sha256"] == saved["files"][name]["sha256"], f"{name} digest mismatch")
    else:
        for name, item in files.items():
            check(item["sha256"] == sha256(payload[name]).hexdigest(), "Disk write mismatch")
        with proof.open("x", encoding="ascii", newline="\n") as stream:
            json.dump({"ocp": OCP.__version__, "files": files}, stream, indent=2, allow_nan=False)
            stream.write("\n")
    for name, item in files.items():
        print(name, item["sha256"], item["volume_read_mm3"])


if __name__ == "__main__":
    main()
