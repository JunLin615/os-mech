"""Physical face and edge selection for inward shells and edge finishing."""

import math

from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Check
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy, BRepBuilderAPI_MakeVertex
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepFilletAPI import BRepFilletAPI_MakeChamfer, BRepFilletAPI_MakeFillet
from OCP.BRepGProp import BRepGProp
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakeThickSolid
from OCP.collections import IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher as ShapeMap
from OCP.collections import List_TopoDS_Shape
from OCP.gp import gp_Pnt
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_OUT, TopAbs_VERTEX
from OCP.TopExp import TopExp
from OCP.TopoDS import TopoDS, TopoDS_Shape

from . import _kernel, _surfaces
from .errors import KernelError

EDGE_TOL_MM = 1e-7
OFFSET_TOL_MM = 1e-6


def _unique(shape, kind):
    # Two adjacent faces often reference the same edge in opposite directions.
    items = ShapeMap()
    TopExp.MapShapes_s(shape, kind, items)
    for i in range(1, items.Size() + 1):
        yield items.FindKey(i)


def _distance(first, second) -> float:
    query = BRepExtrema_DistShapeShape(first, second)
    if not query.IsDone() or not query.NbSolution() or query.InnerSolution():
        raise KernelError("distance_failed", "Could not establish boundary distance")
    value = query.Value()
    if not math.isfinite(value) or value < 0:
        raise KernelError("distance_failed", "Invalid boundary distance")
    return value


def _result(builder, op: str) -> TopoDS_Shape:
    if not builder.IsDone():
        raise KernelError(f"{op}_failed", f"Could not construct {op}")
    solids = list(_kernel._solids(builder.Shape()))
    if len(solids) != 1:
        raise KernelError("solid_count", f"Expected one solid after {op}, got {len(solids)}")
    _kernel.volume(solids[0])
    return solids[0]


def _edges(shape, points: list) -> list:
    edges = [TopoDS.Edge(item) for item in _unique(shape, TopAbs_EDGE)]
    edges = [edge for edge in edges if not BRep_Tool.Degenerated_s(edge)]
    selected = []
    for i, xyz in enumerate(points):
        point = gp_Pnt(*xyz)
        vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
        found = [edge for edge in edges if _distance(vertex, edge) <= EDGE_TOL_MM]
        if not found:
            raise KernelError("edge_not_found", f"edges[{i}] misses every edge")
        if len(found) != 1 or any(
            point.Distance(BRep_Tool.Pnt_s(TopoDS.Vertex(v))) <= EDGE_TOL_MM
            for v in _unique(found[0], TopAbs_VERTEX)
        ):
            raise KernelError("ambiguous_edge", f"edges[{i}] needs a unique edge interior")
        if any(found[0].IsSame(previous) for previous in selected):
            raise KernelError("duplicate_edge", f"edges[{i}] repeats an earlier edge")
        selected.append(found[0])
    return selected


def _finish_edges(feature: dict, shape: TopoDS_Shape) -> TopoDS_Shape:
    op = feature["op"]
    edges = _edges(shape, feature["edges"])
    if op == "fillet":
        builder = BRepFilletAPI_MakeFillet(shape)
        size = feature["radius"]
    else:
        builder = BRepFilletAPI_MakeChamfer(shape)
        size = feature["distance"]
    requested = ShapeMap()
    for edge in edges:
        requested.Add(edge)
    for i, edge in enumerate(edges):
        if builder.Contour(edge):
            continue
        builder.Add(size, edge)
        contour = builder.Contour(edge)
        if not contour:
            raise KernelError("unsupported_edge", f"Could not add edges[{i}] to {op}")
        # OCCT can extend a finish along a tangent chain. Check the entire contour.
        for j in range(1, builder.NbEdges(contour) + 1):
            if not requested.Contains(builder.Edge(contour, j)):
                raise KernelError("implicit_contour", f"edges[{i}] would finish unlisted edges")
    builder.Build()
    result = _result(builder, op)
    for i, edge in enumerate(edges):
        point = gp_Pnt(*feature["edges"][i])
        state = BRepClass3d_SolidClassifier(result, point, EDGE_TOL_MM).State()
        if state not in (TopAbs_IN, TopAbs_OUT) or builder.Generated(edge).IsEmpty():
            raise KernelError("edge_unchanged", f"Could not verify {op} at edges[{i}]")
    return result


def _opening_area(face, cavity) -> float:
    props = GProp_GProps()
    overlap = _kernel._boolean("common", face, cavity)
    BRepGProp.SurfaceProperties_s(overlap, props, Eps=1e-9)
    area = props.Mass()
    if not math.isfinite(area) or area < 0:
        raise KernelError("shell_opening", "Could not verify opening area")
    return area


def _verify_shell(source, result, openings: list, retained: list, thickness: float) -> None:
    # Collapsed offsets can return a valid-looking solid identical to the stock.
    removed = _kernel.volume(source) - _kernel.volume(result)
    if removed <= 0:
        raise KernelError("shell_no_removal", "Expected an inward shell to reduce stock volume")
    if not BRepAlgoAPI_Check(result, True, True).IsValid():
        raise KernelError("shell_failed", "Invalid offset geometry")
    if list(_kernel._solids(_kernel._boolean("cut", result, source))):
        raise KernelError("shell_extension", "The inward shell added material outside its source")
    cavity = _kernel._boolean("cut", source, result)
    pieces = list(_kernel._solids(cavity))
    measured = math.fsum(_kernel.volume(piece) for piece in pieces)
    if not pieces or not math.isclose(measured, removed, rel_tol=1e-7, abs_tol=1e-9):
        raise KernelError("shell_cavity", "Cannot account for removed material")

    # Every removed component must reach a requested opening over a positive area.
    reached = set()
    for piece in pieces:
        connected = {
            i for i, face in enumerate(openings) if _opening_area(face, piece) > OFFSET_TOL_MM**2
        }
        if not connected:
            raise KernelError("shell_opening", "Cavity misses all requested openings")
        reached.update(connected)
    if len(reached) != len(openings):
        raise KernelError("shell_opening", "At least one requested opening is closed")
    for face in retained:
        if abs(_distance(face, cavity) - thickness) > OFFSET_TOL_MM:
            raise KernelError("shell_thickness", "Cavity offset disagrees with a retained face")


def _shell(feature: dict, source: TopoDS_Shape, copy: BRepBuilderAPI_Copy) -> TopoDS_Shape:
    thickness = feature["thickness"]
    if thickness <= OFFSET_TOL_MM:
        raise KernelError("shell_thickness", "Thickness must exceed the offset tolerance")
    openings = []
    closing = List_TopoDS_Shape()
    for i, selector in enumerate(feature["openings"]):
        faces = _surfaces.select(source, selector)
        if not faces:
            raise KernelError("opening_not_found", f"openings[{i}] misses every face")
        if len(faces) > 1:
            raise KernelError("ambiguous_opening", f"openings[{i}] matches {len(faces)} faces")
        if any(faces[0].IsSame(previous) for previous in openings):
            raise KernelError("duplicate_opening", f"openings[{i}] repeats an earlier face")
        openings.append(faces[0])
        closing.Append(copy.ModifiedShape(faces[0]))

    retained = []
    for item in _unique(source, TopAbs_FACE):
        if any(item.IsSame(opening) for opening in openings):
            continue
        face = TopoDS.Face(item)
        support = _surfaces._support(face)
        if support.get("side") == "outer" and support["radius"] - thickness <= OFFSET_TOL_MM:
            raise KernelError("shell_thickness", "Thickness collapses an outer cylindrical radius")
        retained.append(face)
    if not retained:
        raise KernelError("shell_opening", "A shell needs at least one retained face")

    builder = BRepOffsetAPI_MakeThickSolid()
    builder.MakeThickSolidByJoin(copy.Shape(), closing, -thickness, OFFSET_TOL_MM)
    result = _result(builder, "shell")
    _verify_shell(source, result, openings, retained, thickness)
    return result


def make(feature: dict, source_shape: TopoDS_Shape) -> TopoDS_Shape:
    """Build on a deep copy so a failed native operation cannot modify its source."""
    op = feature["op"]
    with _kernel._occt_errors(f"{op}_failed", feature.get("id")):
        copy = BRepBuilderAPI_Copy(source_shape, copyGeom=True, copyMesh=False)
        if not copy.IsDone() or copy.Shape().IsNull():
            raise KernelError("copy_failed", "Could not isolate the finishing operand")
        if op == "shell":
            return _shell(feature, source_shape, copy)
        return _finish_edges(feature, copy.Shape())
