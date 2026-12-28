"""Direct B-spline solids, rail surfaces and trimmed normal offsets."""

import math
from itertools import pairwise, product

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepAlgoAPI import BRepAlgoAPI_Check
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeWire,
)
from OCP.BRepLib import BRepLib
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipeShell, BRepOffsetAPI_MakeThickSolid
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.collections import Array1_double, Array1_gp_Pnt
from OCP.GCPnts import GCPnts_AbscissaPoint
from OCP.Geom import Geom_BSplineCurve, Geom_Circle
from OCP.Geom2d import Geom2d_Circle, Geom2d_Line
from OCP.Geom2dAPI import Geom2dAPI_InterCurveCurve
from OCP.GeomAPI import GeomAPI
from OCP.GeomLProp import GeomLProp_SLProps
from OCP.gp import gp_Ax2, gp_Ax2d, gp_Dir, gp_Dir2d, gp_Pln, gp_Pnt, gp_Pnt2d, gp_Vec
from OCP.TopoDS import TopoDS

from . import _advanced as cad
from . import _forming
from ._advanced_pipe import check_path
from ._advanced_support import check_support
from .errors import KernelError


def _curve(data, z=None):
    points = [gp_Pnt(*p) if z is None else gp_Pnt(*p, z) for p in data["poles"]]
    return Geom_BSplineCurve(
        cad.array(Array1_gp_Pnt, points),
        cad.array(Array1_double, data["weights"]),
        *cad.knots(data["knots"]),
        data["degree"],
    )


def _extrude(f):
    z = f["z"]
    plane = gp_Pln(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1))
    edges = []
    for data in f["curves"]:
        c = _curve(data, z)
        check = Geom2dAPI_InterCurveCurve(GeomAPI.To2d_s(c, plane), cad.TOL)
        if check.NbSegments():
            raise KernelError("invalid_profile", "Unresolved or overlapping spline")
        for i in range(1, check.NbPoints() + 1):
            hit = check.Point(i)
            if not (
                c.IsClosed() and c.StartPoint().Distance(gp_Pnt(hit.X(), hit.Y(), z)) <= cad.TOL
            ):
                raise KernelError("invalid_profile", "Spline crosses itself")
        # Retain sharp corners as distinct edges even when the input is one curve.
        values = sorted(set(data["knots"]))
        for a, b in pairwise(values):
            edges.append(BRepBuilderAPI_MakeEdge(c, a, b).Edge())
    first, last = f["curves"][0]["poles"][0], f["curves"][-1]["poles"][-1]
    if last != first:
        edges.append(BRepBuilderAPI_MakeEdge(gp_Pnt(*last, z), gp_Pnt(*first, z)).Edge())
    region = cad.face(BRepBuilderAPI_MakeFace(cad.wire(edges), True))
    return BRepPrimAPI_MakePrism(region, gp_Vec(0, 0, f["height"])).Shape()


def _samples(knots):
    points = sorted(set(knots))
    for a, b in pairwise(points):
        yield a
        yield a + (b - a) / 2
    yield points[-1]


def _sweep(f):
    data, radius = f["path"], f["radius"]
    c = _curve(data)
    if not c.IsCN(1) or c.IsClosed() or radius <= cad.TOL:
        raise KernelError("invalid_path", "A pipe needs an open C1 path and a resolved radius")
    check_path(c, radius + cad.TOL)
    edge = BRepBuilderAPI_MakeEdge(c).Edge()
    curve = BRepAdaptor_Curve(edge)
    axis = gp_Ax2(c.StartPoint(), _forming._tangent(curve, c.FirstParameter()))
    ring = BRepBuilderAPI_MakeEdge(Geom_Circle(axis, radius)).Edge()
    spine = BRepBuilderAPI_MakeWire(edge).Wire()
    pipe = BRepOffsetAPI_MakePipeShell(spine)
    pipe.SetMode(False)  # Corrected Frenet frame
    pipe.SetTolerance(1e-8, 1e-8, 1e-7)
    pipe.SetMaxDegree(14)
    pipe.SetMaxSegments(256)
    pipe.Add(cad.wire([ring]))
    pipe.Build()
    if not pipe.IsDone() or not 0 <= pipe.ErrorOnSurface() <= cad.TOL or not pipe.MakeSolid():
        raise KernelError("sweep_failed", "Could not approximate the pipe within surface tolerance")
    solid = _forming._finish(pipe, "spline_sweep")
    length = GCPnts_AbscissaPoint.Length_s(curve, 1e-9)
    return cad.check_volume(solid, math.pi * radius**2 * length, "sweep_failed")


def _guided(rails):
    # Linear interpolation between synchronized rational rails is exact.
    # Each constant-height section therefore follows the whole guide polygon.
    patches = []
    for a, b in pairwise([*rails, rails[0]]):
        s = cad.surface(
            [a["poles"], b["poles"]],
            [a["weights"], b["weights"]],
            1,
            a["degree"],
            v_knots=a["knots"],
        )
        patches.append(cad.face(BRepBuilderAPI_MakeFace(s, cad.TOL)))
    for i in (0, -1):
        patches.append(cad.planar([r["poles"][i] for r in rails]))
    return cad.sew(patches)


def _loop(surface, loop):
    """Lift counterclockwise UV boundaries while preserving their exact pcurves."""
    if isinstance(loop, dict):
        axis = gp_Ax2d(gp_Pnt2d(*loop["center"]), gp_Dir2d(1.0, 0.0))
        curve = Geom2d_Circle(axis, loop["radius"])
        spans = [(curve, i * math.pi / 2, (i + 1) * math.pi / 2) for i in range(4)]
    else:
        spans = []
        a, b = loop[0]
        area = sum((u - a) * (y - b) - (v - b) * (x - a) for (u, v), (x, y) in pairwise(loop))
        points = loop if area > 0 else loop[::-1]
        for (u, v), (x, y) in pairwise([*points, points[0]]):
            line = Geom2d_Line(gp_Pnt2d(u, v), gp_Dir2d(x - u, y - v))
            spans.append((line, 0.0, math.hypot(x - u, y - v)))
    edges = []
    for curve, start, end in spans:
        edge = BRepBuilderAPI_MakeEdge(curve, surface, start, end).Edge()
        if not BRepLib.BuildCurve3d_s(edge, 1e-8):
            raise KernelError("trim_failed", "Could not lift a UV segment onto its support")
        edges.append(edge)
    return cad.wire(edges)


def _trim(surface, trim):
    if trim is None:
        return cad.face(BRepBuilderAPI_MakeFace(surface, cad.TOL))
    if isinstance(trim, dict) and "outer" in trim:
        outer, holes = trim["outer"], trim["holes"]
    else:
        outer, holes = trim, []
    builder = BRepBuilderAPI_MakeFace(surface, _loop(surface, outer), True)
    for hole in holes:
        builder.Add(TopoDS.Wire(_loop(surface, hole).Reversed()))
    result = cad.face(builder)
    if result.NbChildren() != 1 + len(holes) or not BRepAlgoAPI_Check(result, True, True).IsValid():
        raise KernelError("invalid_trim", "Invalid UV trim boundary")
    return result


def _patch(patch):
    if "polygon" in patch:
        return cad.planar(patch["polygon"])
    surface = cad.surface(**patch["surface"])
    check_support(surface)
    return _trim(surface, patch.get("trim"))


def _thicken(f):
    data, distance = f["surface"], f["thickness"]
    surface = cad.surface(**data)
    if abs(distance) <= cad.TOL or not surface.IsCNu(1) or not surface.IsCNv(1):
        raise KernelError("invalid_offset", "Thickening needs a C1 support and a resolved distance")

    check_support(surface, distance)
    face = _trim(surface, f.get("trim"))
    builder = BRepOffsetAPI_MakeThickSolid()
    builder.MakeThickSolidBySimple(face, distance)
    if not builder.IsDone() or builder.Generated(face).Size() != 1:
        raise KernelError("thicken_failed", "Could not identify the parallel face")
    offset = BRep_Tool.Surface_s(TopoDS.Face(builder.Generated(face).First()))
    # Check the generated support against signed normal displacement
    # at independent witnesses in every knot span.
    for u, v in product(_samples(data["u_knots"]), _samples(data["v_knots"])):
        props = GeomLProp_SLProps(surface, u, v, 1, 1e-12)
        if not props.IsNormalDefined():
            raise KernelError("invalid_offset", "Missing surface normal")
        p = props.Value().Translated(gp_Vec(props.Normal()).Multiplied(distance))
        if not p.Distance(offset.Value(u, v)) <= cad.TOL:
            raise KernelError("thicken_failed", "Parallel surface misses its normal offset")
    return cad.oriented(builder.Shape())


def form(f):
    op = f["op"]
    if op == "spline_extrude":
        return _extrude(f)
    if op == "spline_sweep":
        return _sweep(f)
    if op == "guided_loft":
        return _guided(f["rails"])
    if op == "surface_thicken":
        return _thicken(f)
    if op == "sew":
        return cad.sew([_patch(p) for p in f["patches"]])
    raise KernelError("unsupported_op", "Unknown advanced operation")
