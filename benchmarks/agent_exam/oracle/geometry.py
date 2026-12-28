"""Direct Open CASCADE queries on world-space, millimetre STEP bodies.

The kernel is shared with the application. No application importer, feature
recognizer, distance, comparison or path report participates in these queries.
"""

import io
import math
from itertools import permutations

from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.BRepPrimAPI import (
    BRepPrimAPI_MakeBox,
    BRepPrimAPI_MakeCylinder,
    BRepPrimAPI_MakePrism,
    BRepPrimAPI_MakeTorus,
)
from OCP.collections import Sequence_TCollection_AsciiString as Sequence
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import (
    TopAbs_COMPOUND,
    TopAbs_COMPSOLID,
    TopAbs_FACE,
    TopAbs_IN,
    TopAbs_OUT,
    TopAbs_SHELL,
    TopAbs_SOLID,
)
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Iterator

EPS = 1e-6
AREA = 1e-5
VOL = 1e-5
Y = (0, 1, 0)
Z = (0, 0, 1)


class Invalid(ValueError):
    """The delivered data violate an input requirement."""


class Uncertain(RuntimeError):
    """Inconclusive measurement. Never treat it as zero."""


def pieces(shape, kind=TopAbs_SOLID):
    explorer = TopExp_Explorer(shape, kind)
    while explorer.More():
        yield explorer.Current()
        explorer.Next()


def _leaves(shape):
    if shape.ShapeType() == TopAbs_SOLID:
        yield shape
        return
    if shape.ShapeType() not in (TopAbs_COMPOUND, TopAbs_COMPSOLID):
        raise Invalid("Unexpected non-solid geometry in STEP")
    children = TopoDS_Iterator(shape)
    if not children.More():
        raise Invalid("Empty compound in STEP")
    while children.More():
        yield from _leaves(children.Value())
        children.Next()


def read_step(data, count):
    reader = STEPControl_Reader()
    if reader.ReadStream("inspection.step", io.BytesIO(data)) != IFSelect_RetDone:
        raise Invalid("STEP parse failed")
    lengths = Sequence()
    reader.FileUnits(lengths, Sequence(), Sequence())
    units = {lengths.Value(i).ToCString() for i in range(1, lengths.Length() + 1)}
    if units != {"millimetre"}:
        raise Invalid(f"Expected millimetres, read {sorted(units)}")
    roots = reader.NbRootsForTransfer()
    if not roots or reader.TransferRoots() != roots:
        raise Invalid("Incomplete STEP root transfer")
    solids = list(_leaves(reader.OneShape()))
    if len(solids) != count:
        raise Invalid(f"Expected {count} physical solids, read {len(solids)}")
    for solid in solids:
        validate(solid)
    return solids


def validate(solid):
    shells = list(pieces(solid, TopAbs_SHELL))
    if (
        solid.ShapeType() != TopAbs_SOLID
        or not shells
        or not all(BRep_Tool.IsClosed_s(shell) for shell in shells)
        or not BRepCheck_Analyzer(solid).IsValid()
        or volume(solid) <= VOL
    ):
        raise Invalid("Expected a valid closed solid with positive signed volume")


def bounds(shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    if box.IsVoid() or box.IsOpen():
        raise Uncertain("Cannot measure finite extents")
    return (*box.CornerMin().Coord(), *box.CornerMax().Coord())


def by_extents(actual, expected):
    """Resolve small sets of occurrences without trusting names or topology order."""
    if len(actual) != len(expected) or len(actual) > 5:
        raise Invalid(f"Expected {len(expected)} features, measured {len(actual)}")
    costs = [[math.dist(bounds(a), bounds(b)) for a in actual] for b in expected]
    order = min(
        permutations(range(len(actual))),
        key=lambda indices: sum(row[i] for row, i in zip(costs, indices, strict=True)),
    )
    return [actual[i] for i in order]


def volume(shape):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props, 1e-9, True)
    value = props.Mass()
    if not math.isfinite(value) or value < -VOL:
        raise Uncertain("Inconsistent signed volume")
    return value


def area(shape):
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(shape, props, 1e-9)
    return props.Mass()


def box(x0, x1, y0, y1, z0, z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()


def cylinder(origin, axis, radius, length):
    placement = gp_Ax2(gp_Pnt(*origin), gp_Dir(*axis))
    return BRepPrimAPI_MakeCylinder(placement, radius, length).Shape()


def vertical(x, y, r, z0, z1):
    return cylinder((x, y, z0), Z, r, z1 - z0)


def horizontal(x, z, r, y0, y1):
    return cylinder((x, y0, z), Y, r, y1 - y0)


def elbow():
    # -X cross -Y is +Z. At the second end the tangent points along +Y.
    axes = gp_Ax2(gp_Pnt(64, 28, 4), gp_Dir(-1, 0, 0), gp_Dir(0, -1, 0))
    return BRepPrimAPI_MakeTorus(axes, 12, 4, math.pi / 2).Shape()


def translate(shape, x=0, y=0, z=0):
    tr = gp_Trsf()
    tr.SetTranslation(gp_Vec(x, y, z))
    return BRepBuilderAPI_Transform(shape, tr, True).Shape()


def rotate(shape, pivot, axis, degrees):
    tr = gp_Trsf()
    tr.SetRotation(gp_Ax1(gp_Pnt(*pivot), gp_Dir(*axis)), math.radians(degrees))
    return BRepBuilderAPI_Transform(shape, tr, True).Shape()


def _boolean(op, shape, tools):
    for tool in tools:
        operation = op(shape, tool)
        if not operation.IsDone() or operation.Shape().IsNull():
            raise Uncertain(f"{op.__name__} failed")
        shape = operation.Shape()
        if not BRepCheck_Analyzer(shape).IsValid():
            raise Uncertain(f"{op.__name__} produced invalid geometry")
    return shape


def cut(shape, *tools):
    return _boolean(BRepAlgoAPI_Cut, shape, tools)


def fuse(shape, *tools):
    return _boolean(BRepAlgoAPI_Fuse, shape, tools)


def common(shape, other):
    return _boolean(BRepAlgoAPI_Common, shape, [other])


def as_solid(shape):
    solids = list(pieces(shape))
    if len(solids) != 1:
        raise Uncertain(f"Expected one connected control solid, got {len(solids)}")
    validate(solids[0])
    return solids[0]


def gap(shape, other):
    query = BRepExtrema_DistShapeShape(shape, other)
    if not query.IsDone() or not query.NbSolution():
        raise Uncertain("Distance measurement failed")
    return query.Value()


def planes(shape, axis):
    """Read the exact support plane, avoiding bounding-box tolerance padding."""
    for face in pieces(shape, TopAbs_FACE):
        f = TopoDS.Face(face)
        surface = BRepAdaptor_Surface(f)
        if surface.GetType() == GeomAbs_Plane:
            plane = surface.Plane()
            if abs(plane.Axis().Direction().Coord()[axis]) > 1 - 1e-12:
                yield plane.Location().Coord()[axis], f


def at_plane(shape, axis, position):
    for level, face in planes(shape, axis):
        if abs(level - position) < EPS:
            yield face


def contact_area(shape, other, axis, position):
    # Intersect the actual trimmed faces. Zero face distance alone is ambiguous.
    return sum(
        area(common(f, g))
        for f in at_plane(shape, axis, position)
        for g in at_plane(other, axis, position)
    )


def sweep_face(shape, axis, start, length):
    vec = [0, 0, 0]
    vec[axis] = length
    slabs = [
        BRepPrimAPI_MakePrism(face, gp_Vec(*vec)).Shape() for face in at_plane(shape, axis, start)
    ]
    if not slabs:
        raise Invalid("Missing through profile on entrance plane")
    return fuse(*slabs)


def supports(shape, axis=2):
    """Cylinder supports crossing the coordinate-zero plane, coalescing split faces."""
    lines = []
    for face in pieces(shape, TopAbs_FACE):
        surface = BRepAdaptor_Surface(TopoDS.Face(face))
        if surface.GetType() != GeomAbs_Cylinder:
            continue
        cyl = surface.Cylinder()
        d = cyl.Axis().Direction().Coord()
        if abs(d[axis]) < EPS:
            continue
        if d[axis] < 0:
            d = tuple(-v for v in d)
        p = cyl.Location().Coord()
        point = tuple(u - p[axis] * v / d[axis] for u, v in zip(p, d, strict=True))
        key = (*point, *d, cyl.Radius())
        if all(math.dist(old, key) > EPS for old in lines):
            lines.append(key)
    return sorted(lines)


def contains(solid, point):
    state = BRepClass3d_SolidClassifier(solid, gp_Pnt(*point), 1e-7).State()
    if state not in (TopAbs_IN, TopAbs_OUT):
        raise Uncertain(f"Material boundary at probe {point}")
    return state == TopAbs_IN
