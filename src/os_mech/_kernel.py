"""Private Open CASCADE boundary. Lengths are in mm, volumes in mm³."""

import math
from collections.abc import Iterator
from contextlib import contextmanager
from io import BytesIO

from OCP.BOPAlgo import BOPAlgo_PaveFiller
from OCP.BRepAlgoAPI import BRepAlgoAPI_Check, BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepPrimAPI import (
    BRepPrimAPI_MakeBox,
    BRepPrimAPI_MakeCylinder,
    BRepPrimAPI_MakePrism,
    BRepPrimAPI_MakeRevol,
)
from OCP.collections import List_TopoDS_Shape
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.Message import Message_Messenger
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.TopAbs import TopAbs_COMPOUND, TopAbs_SOLID
from OCP.TopoDS import TopoDS_Iterator, TopoDS_Shape

from . import advanced
from . import solids as composition
from ._quadrature import signed_volume
from ._sphere_gap import refine_distance
from .errors import KernelError

_BOOLEAN = {"cut": BRepAlgoAPI_Cut, "fuse": BRepAlgoAPI_Fuse, "common": BRepAlgoAPI_Common}


@contextmanager
def _occt_errors(code: str, feature: str | None = None) -> Iterator[None]:
    # OCP binds native failures as separate exception classes without a shared base.
    try:
        yield
    except KernelError as exc:
        if feature is not None:
            exc.feature = feature
        raise
    except Exception as exc:
        raise KernelError(code, f"Open CASCADE failed ({type(exc).__name__})", feature) from exc


def volume(shape: TopoDS_Shape) -> float:
    """Volume of a closed, positively oriented solid, without tessellation."""
    with _occt_errors("volume_failed"):
        value = signed_volume(shape)
        if not math.isfinite(value) or value <= 0:
            raise KernelError("invalid_volume", "Expected a finite positive solid volume")
        return value


def _solids(shape: TopoDS_Shape) -> Iterator[TopoDS_Shape]:
    # Boolean operations wrap their results in compounds, including an empty
    # compound for a disjoint intersection. Reject stray faces or edges.
    if shape.IsNull():
        raise KernelError("invalid_solid", "Open CASCADE returned a null shape")
    if shape.ShapeType() == TopAbs_COMPOUND:
        children = TopoDS_Iterator(shape)
        while children.More():
            yield from _solids(children.Value())
            children.Next()
    elif shape.ShapeType() == TopAbs_SOLID and BRepCheck_Analyzer(shape).IsValid():
        yield shape
    else:
        raise KernelError("invalid_solid", "Expected a valid solid")


def _boolean(op: str, left: TopoDS_Shape, right: TopoDS_Shape) -> TopoDS_Shape:
    # A feature may feed multiple later operations. Keep its topology untouched.
    args, tools = List_TopoDS_Shape(), List_TopoDS_Shape()
    args.Append(left)
    tools.Append(right)
    builder = _BOOLEAN[op]()
    builder.SetNonDestructive(True)
    builder.SetArguments(args)
    builder.SetTools(tools)
    builder.Build()
    if not builder.IsDone():
        raise KernelError("boolean_failed", f"Could not compute {op}")
    return builder.Shape()


def _sweep(feature: dict) -> TopoDS_Shape:
    revolve = feature["op"] == "revolve"
    polygon = BRepBuilderAPI_MakePolygon()
    for i, (u, v) in enumerate(feature["profile"]):
        polygon.Add(gp_Pnt(u, 0, v) if revolve else gp_Pnt(u, v, feature["z"]))
        if i and not polygon.Added():
            raise KernelError("invalid_profile", "Profile edge collapsed")
    polygon.Close()
    if not polygon.IsDone() or not polygon.Added():
        raise KernelError("invalid_profile", "Could not close profile")
    face = BRepBuilderAPI_MakeFace(polygon.Wire(), True)
    if not face.IsDone() or not BRepCheck_Analyzer(face.Face()).IsValid():
        raise KernelError("invalid_profile", "Expected a simple planar profile")
    if revolve:
        return BRepPrimAPI_MakeRevol(face.Face(), gp_Ax1()).Shape()
    return BRepPrimAPI_MakePrism(face.Face(), gp_Vec(0, 0, feature["height"])).Shape()


def _feature(feature: dict, shapes: dict[str, TopoDS_Shape]) -> TopoDS_Shape:
    op = feature["op"]
    if op in advanced.OPERATIONS:
        from ._advanced import make

        return make(feature, shapes)
    if op == "brep":
        from ._exchange import make_brep

        return make_brep(feature)
    if op in composition.OPERATIONS:
        from ._solids import make

        return make(feature, shapes)
    if op in ("shell", "fillet", "chamfer"):
        from ._finishing import make

        return make(feature, shapes[feature["source"]])
    if op in ("loft", "sweep") or isinstance(feature.get("profile"), dict):
        from ._forming import make

        return make(feature)
    if op == "transform":
        return shapes[feature["source"]]
    if op == "box":
        return BRepPrimAPI_MakeBox(gp_Pnt(*feature["origin"]), *feature["size"]).Shape()
    if op == "cylinder":
        axis = gp_Ax2(gp_Pnt(*feature["origin"]), gp_Dir(0, 0, 1))
        return BRepPrimAPI_MakeCylinder(axis, feature["radius"], feature["height"]).Shape()
    if op in ("extrude", "revolve"):
        return _sweep(feature)
    return _boolean(op, shapes[feature["left"]], shapes[feature["right"]])


def _evaluate(feature: dict, shapes: dict[str, TopoDS_Shape]) -> TopoDS_Shape:
    """Evaluate one node in its local frame, then validate the placed solid."""
    with _occt_errors("build_failed", feature["id"]):
        shape = _feature(feature, shapes)
        if "frame" in feature:
            from ._placement import place

            shape = place(shape, feature["frame"])
        solids = list(_solids(shape))
        if len(solids) != 1:
            raise KernelError("solid_count", f"Expected one solid, got {len(solids)}")
        if feature["op"] in (
            *advanced.OPERATIONS,
            "loft",
            "sweep",
            "shell",
            "fillet",
            "chamfer",
        ) or isinstance(feature.get("profile"), dict):
            # Topological validity alone can miss swept sections folding over the bend centre.
            if not BRepAlgoAPI_Check(solids[0], True, True).IsValid():
                raise KernelError("invalid_geometry", "Solid failed the Boolean suitability check")
        volume(solids[0])
        return solids[0]


def build(design: dict) -> TopoDS_Shape:
    """Build a resolved design and validate every intermediate feature."""
    shapes = {}
    for feature in design["features"]:
        shapes[feature["id"]] = _evaluate(feature, shapes)
    return shapes[design["result"]]


def _intersection(a, b):
    # Own the intersection data so a near-contact check can inspect the split
    # boundaries without intersecting the same two shapes a second time.
    filler = BOPAlgo_PaveFiller()
    filler.SetNonDestructive(True)
    filler.AddArgument(a)
    filler.AddArgument(b)
    filler.Perform()
    if filler.HasErrors():
        raise KernelError("boolean_failed", "Could not intersect the two solids")
    common = BRepAlgoAPI_Common(a, b, filler)
    if not common.IsDone():
        raise KernelError("boolean_failed", "Could not compute common")
    # An intersection can have many components even for two connected parts.
    volume_mm3 = math.fsum(volume(s) for s in _solids(common.Shape()))
    return volume_mm3, filler, () if volume_mm3 else tuple(common.SectionEdges())


def measure(a: TopoDS_Shape, b: TopoDS_Shape, supports=None) -> dict:
    """Compute interference and closest points without applying a clearance policy."""
    from .engine import CONTACT_GUARD_MM

    with _occt_errors("measurement_failed"):
        overlap, filler, sections = _intersection(a, b)
        if overlap > 0:
            return {"interference_mm3": overlap, "gap_mm": 0.0, "nearest_mm": None}
        distance = BRepExtrema_DistShapeShape(a, b)
        if not distance.IsDone() or not distance.NbSolution() or distance.InnerSolution():
            raise KernelError("measurement_failed", "Could not establish surface distance")
        gap = distance.Value()
        points = [list(distance.PointOnShape1(1).Coord()), list(distance.PointOnShape2(1).Coord())]
        if gap < 0 or not all(map(math.isfinite, (gap, *points[0], *points[1]))):
            raise KernelError("measurement_failed", "Invalid surface distance or closest points")
        if gap > 0:
            gap, points = refine_distance(a, b, gap, points)
        result = {"interference_mm3": 0.0, "gap_mm": gap, "nearest_mm": points}
        if gap <= CONTACT_GUARD_MM:
            from ._contact import evidence

            result["contact_evidence"] = evidence(
                a, b, distance, filler, sections, gap, points, supports
            )
        return result


def step_bytes(shape: TopoDS_Shape) -> bytes:
    """Write STEP in memory without sending transfer statistics to stdout."""
    with _occt_errors("step_failed"):
        writer = STEPControl_Writer()
        messenger = Message_Messenger()
        messenger.ChangePrinters().Clear()
        writer.WS().TransferWriter().FinderProcess().SetMessenger(messenger)
        if writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone:
            raise KernelError("step_failed", "Could not transfer solid to STEP")
        stream = BytesIO()
        if writer.WriteStream(stream) != IFSelect_RetDone or not stream.getvalue():
            raise KernelError("step_failed", "Could not write STEP data")
        return stream.getvalue()
