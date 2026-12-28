"""Private analytic curve, loft and pipe builders for resolved local features."""

import math
from itertools import pairwise

from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepAlgoAPI import BRepAlgoAPI_Check
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeWire,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe, BRepOffsetAPI_ThruSections
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism, BRepPrimAPI_MakeRevol
from OCP.GC import GC_MakeArcOfCircle
from OCP.GeomAbs import GeomAbs_Circle
from OCP.GeomAPI import GeomAPI_ProjectPointOnCurve
from OCP.GeomFill import GeomFill_IsCorrectedFrenet
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.Precision import Precision
from OCP.TopoDS import TopoDS_Shape

from .errors import KernelError
from .frames import Frame

_LENGTH = Precision.Confusion_s()
_ANGLE = 1e-7


def _segments(data, close):
    if not isinstance(data, dict):
        yield from pairwise(data)
        yield data[-1], data[0]
        return
    start = current = data["start"]
    for entry in data["segments"]:
        if "line" in entry:
            end = entry["line"]
            yield current, end
        else:
            arc = entry["arc"]
            end = arc["to"]
            yield current, arc["through"], end
        current = end
    if close and current != start:
        yield current, start


def _edge(points, label, code):
    length = points[0].Distance(points[-1])
    if not math.isfinite(length):
        raise KernelError(code, f"{label} has unrepresentable coordinates")
    if length <= _LENGTH:
        raise KernelError(code, f"{label} has coincident endpoints")
    if len(points) == 3:
        if min(points[1].Distance(p) for p in (points[0], points[-1])) <= _LENGTH:
            raise KernelError(code, f"{label} has a coincident arc point")
        arc = GC_MakeArcOfCircle(*points)
        if not arc.IsDone():
            raise KernelError(code, f"Could not construct {label} as a circular arc")
        projection = GeomAPI_ProjectPointOnCurve(points[1], arc.Value())
        if not projection.NbPoints() or projection.LowerDistance() > _LENGTH:
            raise KernelError(code, f"{label} misses its through point")
        builder = BRepBuilderAPI_MakeEdge(arc.Value())
    else:
        builder = BRepBuilderAPI_MakeEdge(*points)
    if not builder.IsDone():
        raise KernelError(code, f"Could not construct {label}")
    edge = builder.Edge()
    curve = BRepAdaptor_Curve(edge)
    if (
        curve.Value(curve.FirstParameter()).Distance(points[0]) > _LENGTH
        or curve.Value(curve.LastParameter()).Distance(points[-1]) > _LENGTH
    ):
        raise KernelError(code, f"{label} does not follow the supplied endpoints")
    return edge, curve


def _wire(data, point, *, spine=False):
    label, code = ("Path", "invalid_path") if spine else ("Profile", "invalid_profile")
    closed = not spine
    builder = BRepBuilderAPI_MakeWire()
    curves = []
    for i, segment in enumerate(_segments(data, close=closed)):
        points = [point(*p) for p in segment]
        edge, curve = _edge(points, f"{label} segment {i}", code)
        builder.Add(edge)
        # A later successful Add can hide a dropped edge, so check every call.
        if not builder.IsDone() or builder.Wire().NbChildren() != i + 1:
            raise KernelError(code, f"{label} segment {i} did not join the wire")
        curves.append(curve)
    if not curves or builder.Wire().Closed() != closed:
        raise KernelError(code, "Expected an open path" if spine else "Expected a closed profile")
    wire = builder.Wire()
    if not BRepAlgoAPI_Check(wire, True, True).IsValid():
        raise KernelError(code, f"{label} has a collapsed or self-intersecting wire")
    return wire, curves


def _section(profile, origin=(0, 0, 0), *, revolve=False):
    def point(u, v):
        if revolve:
            return gp_Pnt(u, 0, v)
        return gp_Pnt(origin[0] + u, origin[1] + v, origin[2])

    wire, _ = _wire(profile, point)
    if revolve:
        from ._surfaces import bounds

        # A circular arc can cross the axis even with three positive input radii.
        if bounds(wire)["min"][0] < -_LENGTH:
            raise KernelError("invalid_profile", "Revolution profile crosses the axis")
    builder = BRepBuilderAPI_MakeFace(wire, True)
    if not builder.IsDone() or not BRepCheck_Analyzer(builder.Face()).IsValid():
        raise KernelError("invalid_profile", "Expected a simple planar profile")
    return wire, builder.Face()


def _finish(builder, operation):
    if not builder.IsDone() or builder.Shape().IsNull():
        raise KernelError("forming_failed", f"Could not construct {operation}")
    return builder.Shape()


def _loft(feature):
    builder = BRepOffsetAPI_ThruSections(True, feature["ruled"], _LENGTH)
    builder.SetMutableInput(False)
    builder.CheckCompatibility(True)
    previous = None
    for i, section in enumerate(feature["sections"]):
        z = section["z"]
        if previous is not None and z - previous <= _LENGTH:
            raise KernelError("invalid_loft", f"Loft section {i} is too close to its predecessor")
        wire, _ = _section(section["profile"], (0, 0, z))
        builder.AddWire(wire)
        previous = z
    builder.Build()
    return _finish(builder, "loft")


def _tangent(curve, parameter):
    derivative = gp_Vec()
    curve.D1(parameter, gp_Pnt(), derivative)
    return gp_Dir(derivative)


def _sweep_volume(face, curves, start):
    """Check tangent continuity and local folds, then integrate centroid travel."""
    from ._placement import place
    from ._surfaces import bounds

    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(face, props, Eps=1e-9)
    centroid = props.CentreOfMass()
    x, y, tangent = gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)
    distance = 0.0
    for i, curve in enumerate(curves):
        first, last = curve.FirstParameter(), curve.LastParameter()
        if not tangent.IsEqual(_tangent(curve, first), _ANGLE):
            detail = "Initial path tangent must be +Z" if not i else f"Kink at path segment {i}"
            raise KernelError("invalid_path", detail)
        tangent = _tangent(curve, last)
        if curve.GetType() != GeomAbs_Circle:
            distance += curve.Value(first).Distance(curve.Value(last))
            continue

        circle = curve.Circle()
        inward = gp_Dir(gp_Vec(curve.Value(first), circle.Location()))
        u, v = x.Dot(inward), y.Dot(inward)
        # Project the original curved section onto the current inward direction.
        # An axis-aligned box of the section would overestimate its reach.
        basis = Frame(origin=start, x=(u, v, 0))
        reach = bounds(place(face, basis.inverse().to_dict()))["max"][0]
        if circle.Radius() - reach <= _LENGTH:
            raise KernelError("invalid_path", f"Profile reaches the bend axis at segment {i}")
        offset = (centroid.X() - start[0]) * u + (centroid.Y() - start[1]) * v
        angle = last - first
        distance += (circle.Radius() - offset) * angle
        x = x.Rotated(circle.Axis(), angle)
        y = y.Rotated(circle.Axis(), angle)
    return distance * props.Mass()


def _sweep(feature):
    from ._kernel import volume

    path = feature["path"]
    wire, curves = _wire(path, gp_Pnt, spine=True)
    _, face = _section(feature["profile"], path["start"])
    expected = _sweep_volume(face, curves, path["start"])
    if not math.isfinite(expected) or expected <= 0:
        raise KernelError("sweep_failed", "Expected a finite positive swept volume")
    pipe = BRepOffsetAPI_MakePipe(wire, face, GeomFill_IsCorrectedFrenet)
    result = _finish(pipe, "sweep")
    if not math.isclose(volume(result), expected, rel_tol=1e-7, abs_tol=1e-6):
        raise KernelError("sweep_failed", "Swept volume disagrees with profile and path")
    return result


def make(feature: dict) -> TopoDS_Shape:
    """Build a local shape. The common kernel places and checks the final solid."""
    from ._kernel import _occt_errors

    with _occt_errors("forming_failed", feature.get("id")):
        op = feature["op"]
        if op == "loft":
            return _loft(feature)
        if op == "sweep":
            return _sweep(feature)
        if op == "revolve":
            _, face = _section(feature["profile"], revolve=True)
            return _finish(BRepPrimAPI_MakeRevol(face, gp_Ax1()), op)
        if op == "extrude":
            _, face = _section(feature["profile"], (0, 0, feature["z"]))
            return _finish(BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, feature["height"])), op)
        raise KernelError("unsupported_op", "Unknown forming operation")
