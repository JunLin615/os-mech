"""Private builders for resolved advanced features in local coordinates."""

import math
from itertools import groupby

from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Check
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeSolid,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_Sewing,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepLib import BRepLib
from OCP.collections import Array1_double, Array1_int, Array2_double, Array2_gp_Pnt
from OCP.Geom import Geom_BSplineSurface
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopoDS import TopoDS, TopoDS_Shape

from . import _finishing, _forming, _kernel
from .errors import KernelError

TOL = 1e-7


def array(cls, items):
    result = cls(1, len(items))
    for i, item in enumerate(items, 1):
        result.SetValue(i, item)
    return result


def _net(cls, items):
    result = cls(1, len(items), 1, len(items[0]))
    for i, row in enumerate(items, 1):
        for j, p in enumerate(row, 1):
            result.SetValue(i, j, p)
    return result


def knots(expanded):
    data = [(k, len(list(g))) for k, g in groupby(expanded)]
    return array(Array1_double, [k for k, _ in data]), array(Array1_int, [m for _, m in data])


def surface(poles, weights, u_degree, v_degree, u_knots=None, v_knots=None):
    """Build a tensor product in [u][v] order. Omitted knots denote a single span."""
    ku, mu = knots(u_knots or [0.0] * (u_degree + 1) + [1.0] * (u_degree + 1))
    kv, mv = knots(v_knots or [0.0] * (v_degree + 1) + [1.0] * (v_degree + 1))
    grid = [[gp_Pnt(*p) for p in row] for row in poles]
    return Geom_BSplineSurface(
        _net(Array2_gp_Pnt, grid), _net(Array2_double, weights), ku, kv, mu, mv, u_degree, v_degree
    )


def wire(edges):
    builder = BRepBuilderAPI_MakeWire()
    for i, edge in enumerate(edges):
        builder.Add(edge)
        if not builder.IsDone() or builder.Wire().NbChildren() != i + 1:
            raise KernelError("invalid_profile", f"Could not join boundary edge {i}")
    if not builder.IsDone() or not builder.Wire().Closed():
        raise KernelError("invalid_profile", "Expected a closed boundary")
    result = builder.Wire()
    if not BRepAlgoAPI_Check(result, True, True).IsValid():
        raise KernelError("invalid_profile", "Boundary intersects itself or contains a short edge")
    return result


def face(builder):
    if not builder.IsDone() or not BRepCheck_Analyzer(builder.Face()).IsValid():
        raise KernelError("invalid_face", "Could not construct a valid trimmed face")
    return builder.Face()


def planar(points):
    boundary, _ = _forming._wire(points, gp_Pnt)
    return face(BRepBuilderAPI_MakeFace(boundary, True))


def oriented(shape):
    if shape.IsNull() or shape.ShapeType() != TopAbs_SOLID:
        raise KernelError("invalid_solid", "Expected one solid")
    solid = TopoDS.Solid(shape)
    if not BRepLib.OrientClosedSolid_s(solid) or not BRepCheck_Analyzer(solid).IsValid():
        raise KernelError("invalid_solid", "Expected a closed orientable solid")
    return solid


def sew(faces):
    """Sew without discarding a face or accepting open or nonmanifold edges."""
    builder = BRepBuilderAPI_Sewing(TOL)
    builder.SetMaxTolerance(TOL)
    for f in faces:
        builder.Add(f)
    builder.Perform()
    shell = builder.SewedShape()
    if (
        builder.NbDeletedFaces()
        or builder.NbFreeEdges()
        or builder.NbMultipleEdges()
        or shell.IsNull()
        or shell.ShapeType() != TopAbs_SHELL
        or not BRep_Tool.IsClosed_s(shell)
        or sum(1 for _ in _finishing._unique(shell, TopAbs_FACE)) != len(faces)
    ):
        raise KernelError("sew_failed", "Expected all patches to bound one closed manifold shell")
    return oriented(BRepBuilderAPI_MakeSolid(TopoDS.Shell(shell)).Solid())


def check_volume(shape, expected, code, rel_tol=1e-7):
    if (
        not math.isfinite(expected)
        or expected <= 0
        or not math.isclose(_kernel.volume(shape), expected, rel_tol=rel_tol, abs_tol=1e-10)
    ):
        raise KernelError(code, "Constructed volume disagrees with the requested geometry")
    return shape


def make(feature: dict, shapes: dict[str, TopoDS_Shape]) -> TopoDS_Shape:
    """Construct one solid before placement and common kernel checks."""
    op = feature["op"]
    with _kernel._occt_errors(f"{op}_failed", feature.get("id")):
        if op in ("helix", "thread"):
            from ._advanced_screw import screw

            return screw(feature)
        if op == "sheet_metal":
            from ._advanced_sheet import sheet

            return sheet(feature)
        if op in ("draft", "offset", "deform"):
            from ._advanced_modifiers import modify

            return modify(feature, shapes[feature["source"]])
        from ._advanced_splines import form

        return form(feature)
