"""Exact circular bends and through punches in a constant-width strip."""

import cmath
import math

from OCP.BRepAlgoAPI import BRepAlgoAPI_Check
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Vec

from . import _advanced as cad
from . import _forming, _kernel
from .advanced_sheet import develop
from .errors import KernelError


def _punch(stock, axis, radius, thickness):
    if radius <= cad.TOL:
        raise KernelError("invalid_hole", "Punch radius must exceed the geometric tolerance")
    tool = BRepPrimAPI_MakeCylinder(axis, radius, thickness).Shape()
    solids = list(_kernel._solids(_kernel._boolean("cut", stock, tool)))
    if len(solids) != 1:
        raise KernelError("invalid_hole", "A punch must leave one valid strip")
    removed = _kernel.volume(stock) - _kernel.volume(solids[0])
    expected = math.pi * radius**2 * thickness
    if removed <= 0 or not math.isclose(removed, expected, rel_tol=1e-7, abs_tol=1e-10):
        raise KernelError("invalid_hole", "Punch did not remove the requested through volume")
    return solids[0]


def _formed(f):
    t = f["thickness"]
    # Represent the XZ plane as complex numbers. Multiplication by i turns
    # the tangent towards the upper skin. Both skins share each bend axis.
    point, direction = 0.5j * t, 1 + 0j
    axes = []
    lower, upper = [], []
    middle = 0.0
    for i, length in enumerate(f["lengths"]):
        axes.append((point, direction))
        end = point + length * direction
        middle += length
        for path, offset in ((lower, -t / 2), (upper, t / 2)):
            delta = 1j * offset * direction
            path.append((point + delta, end + delta))
        if i == len(f["bends"]):
            break
        bend = f["bends"][i]
        angle = math.radians(bend["angle_deg"])
        sign = math.copysign(1, angle)
        radius = bend["inside_radius"] + t / 2
        center = end + 1j * direction * sign * radius
        middle += abs(angle) * radius
        for path, offset in ((lower, -t / 2), (upper, t / 2)):
            arm = 1j * direction * (offset - sign * radius)
            path.append(tuple(center + arm * cmath.exp(1j * a) for a in (0, angle / 2, angle)))
        direction *= cmath.exp(1j * angle)
        point = center - 1j * direction * sign * radius

    boundary = [
        *lower,
        (lower[-1][-1], upper[-1][-1]),
        *(edge[::-1] for edge in reversed(upper)),
        (upper[0][0], lower[0][0]),
    ]
    edges = []
    for i, segment in enumerate(boundary):
        points = [gp_Pnt(z.real, 0, z.imag) for z in segment]
        edge, _ = _forming._edge(points, f"Strip segment {i}", "invalid_bend")
        edges.append(edge)
    region = cad.face(BRepBuilderAPI_MakeFace(cad.wire(edges), True))
    stock = BRepPrimAPI_MakePrism(region, gp_Vec(0, f["width"], 0)).Shape()
    cad.check_volume(stock, middle * t * f["width"], "invalid_bend")

    for hole in f.get("holes", ()):
        origin, tangent = axes[hole["leg"]]
        x, y = hole["center"]
        normal = 1j * tangent
        bottom = origin + x * tangent - 0.5 * t * normal
        axis = gp_Ax2(gp_Pnt(bottom.real, y, bottom.imag), gp_Dir(normal.real, 0, normal.imag))
        stock = _punch(stock, axis, hole["radius"], t)
    return stock


def sheet(f):
    stock = _formed(f)
    if f["state"] == "formed":
        return stock
    # Do not issue a flat solid for an impossible requested fold.
    if not BRepAlgoAPI_Check(stock, True, True).IsValid():
        raise KernelError("invalid_bend", "The folded strip failed geometric validation")
    pattern = develop(f, "feature")
    stock = BRepPrimAPI_MakeBox(pattern["length_mm"], f["width"], f["thickness"]).Shape()
    for hole in pattern["holes"]:
        axis = gp_Ax2(gp_Pnt(*hole["center_mm"], 0), gp_Dir(0, 0, 1))
        stock = _punch(stock, axis, hole["radius_mm"], f["thickness"])
    return stock
