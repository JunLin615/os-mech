"""Verified draft, signed offsets and a local C1 bulge on an identified plane."""

import math
from itertools import product

from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_Copy,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeVertex,
)
from OCP.BRepOffsetAPI import BRepOffsetAPI_DraftAngle, BRepOffsetAPI_MakeOffsetShape
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.GeomAbs import (
    GeomAbs_Arc,
    GeomAbs_BSplineSurface,
    GeomAbs_C0,
    GeomAbs_Cone,
    GeomAbs_Intersection,
    GeomAbs_Plane,
)
from OCP.gp import gp_Dir, gp_Pln, gp_Pnt, gp_Vec
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS

from . import _advanced as cad
from . import _finishing, _kernel, _surfaces
from ._advanced_support import check_support
from .errors import KernelError
from .frames import Frame

_TOL = 1e-6


def _faces(shape):
    return [TopoDS.Face(x) for x in _finishing._unique(shape, TopAbs_FACE)]


def _one(shape, selector):
    found = _surfaces.select(shape, selector)
    if not found:
        raise KernelError("face_not_found", "Selector misses every face")
    if len(found) != 1:
        raise KernelError("ambiguous_face", "Select one unique physical face")
    return found[0]


def _generated(builder, source):
    generated = builder.Generated(source)
    if generated.Size() != 1 or generated.First().ShapeType() != TopAbs_FACE:
        raise KernelError("invalid_result", "Could not identify one corresponding generated face")
    return TopoDS.Face(generated.First())


def _verify_draft(face, source, plane, angle):
    surface = BRepAdaptor_Surface(face)
    cylinder = source["type"] == "cylinder"
    if surface.GetType() != (GeomAbs_Cone if cylinder else GeomAbs_Plane):
        raise KernelError("draft_failed", "Unexpected surface after taper")
    base = gp_Pnt(*source["point"])
    origin, pull = plane.Location(), gp_Vec(plane.Axis().Direction())
    normal = gp_Vec(*source["axis" if cylinder else "normal"])
    us = surface.FirstUParameter(), surface.LastUParameter()
    vs = surface.FirstVParameter(), surface.LastVParameter()
    for u, v in product(us, vs):
        point = surface.Value(u, v)
        run = gp_Vec(origin, point).Dot(pull)
        delta = gp_Vec(base, point)
        if cylinder:
            shift = delta.Crossed(normal).Magnitude() - source["radius"]
            if source["side"] == "inner":
                shift = -shift
        else:
            shift = delta.Dot(normal)
        if not abs(shift + run * math.tan(angle)) <= _TOL:
            raise KernelError(
                "draft_failed", "Taper misses the specified neutral plane or pull angle"
            )


def _draft(f, source):
    selected = []
    for selector in f["faces"]:
        face = _one(source, selector)
        if any(face.IsSame(other) for other in selected):
            raise KernelError("duplicate_face", "Draft repeats a selected face")
        selected.append(face)

    neutral = f["neutral"]
    pull = gp_Dir(*neutral["normal"])
    plane = gp_Pln(gp_Pnt(*neutral["point"]), pull)
    angle = math.radians(f["angle_deg"])
    if abs(angle) <= 1e-9:
        raise KernelError("invalid_draft", "Draft angle is below angular tolerance")
    builder = BRepOffsetAPI_DraftAngle(source)
    for i, face in enumerate(selected):
        builder.Add(face, pull, angle, plane)
        if not builder.AddDone():
            raise KernelError("draft_failed", f"Could not add draft on faces[{i}]")
    builder.Build()
    result = _finishing._result(builder, "draft")
    modified = list(builder.ModifiedFaces())
    if len(modified) != len(selected) or any(
        not any(face.IsSame(other) for other in modified) for face in selected
    ):
        raise KernelError("implicit_contour", "Draft must affect exactly the requested faces")
    for face in selected:
        _verify_draft(_generated(builder, face), _surfaces._support(face), plane, angle)
    return result


def _offset(f, source):
    distance = f["distance"]
    if abs(distance) <= _TOL:
        raise KernelError("invalid_offset", "Distance must exceed the offset tolerance")
    faces = _faces(source)
    for face in faces:
        support = _surfaces._support(face)
        if support["type"] == "cylinder":
            shift = distance if support["side"] == "outer" else -distance
            if support["radius"] + shift <= _TOL:
                raise KernelError("invalid_offset", "Offset collapses a cylindrical radius")
        surface = BRepAdaptor_Surface(face)
        if GeomAbs_C0 in (surface.UContinuity(), surface.VContinuity()):
            raise KernelError("invalid_offset", "Offsets require C1 supports")
        if surface.GetType() == GeomAbs_BSplineSurface:
            signed = -distance if face.Orientation() == TopAbs_REVERSED else distance
            check_support(surface.BSpline(), signed)

    builder = BRepOffsetAPI_MakeOffsetShape()
    join = GeomAbs_Arc if f["join"] == "round" else GeomAbs_Intersection
    builder.PerformByJoin(source, distance, _TOL, Join=join)
    result = _finishing._result(builder, "offset")
    smaller, larger = (source, result) if distance > 0 else (result, source)
    if _kernel.volume(smaller) >= _kernel.volume(larger):
        raise KernelError("offset_failed", "Unexpected offset volume change")
    for face in faces:
        other = _generated(builder, face)
        gap = _finishing._distance(face, other)
        if abs(gap - abs(distance)) > _TOL:
            raise KernelError("offset_failed", "A corresponding face misses the requested distance")
    if list(_kernel._solids(_kernel._boolean("cut", smaller, larger))):
        raise KernelError(
            "offset_failed", "The inward boundary is not contained in the outer solid"
        )
    return result


def _deform(f, source):
    target = _one(source, f["face"])
    height = f["height"]
    a, b = f["size"]
    if min(abs(height), a, b) <= _TOL:
        raise KernelError("invalid_patch", "Patch size and height must exceed tolerance")
    frame = Frame(f["center"], f["x"], f["face"]["normal"])
    center = BRepBuilderAPI_MakeVertex(gp_Pnt(*frame.origin)).Vertex()
    if _finishing._distance(center, target) > cad.TOL:
        raise KernelError("invalid_patch", "Patch center must lie on the selected trimmed face")

    footprint = cad.planar(
        [frame.point((x * a / 2, y * b / 2, 0)) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    )
    for edge in _finishing._unique(target, TopAbs_EDGE):
        if _finishing._distance(footprint, edge) <= _TOL:
            raise KernelError("invalid_patch", "Entire footprint must clear free edges and cutouts")
    # Require the entire height envelope to clear the other faces. This
    # catches breakthrough even when the other face is inside the prism.
    prism = BRepPrimAPI_MakePrism(footprint, gp_Vec(*frame.direction((0, 0, height)))).Shape()
    retained = [face for face in _faces(source) if not face.IsSame(target)]
    if any(_finishing._distance(prism, face) <= _TOL for face in retained):
        raise KernelError("invalid_patch", "Patch height envelope reaches another boundary")
    trimmed = _faces(_kernel._boolean("cut", target, footprint))
    if len(trimmed) != 1:
        raise KernelError("invalid_patch", "Expected a single surrounding face")

    # h * 16u²(1-u)² * 16v²(1-v)². Only the central Bernstein coefficient
    # is nonzero. Boundary displacement and first derivatives vanish.
    grid = []
    for i in range(5):
        row = []
        for j in range(5):
            z = height * 64 / 9 if i == j == 2 else 0.0
            row.append(frame.point(((i - 2) * a / 4, (j - 2) * b / 4, z)))
        grid.append(row)
    support = cad.surface(grid, [[1.0] * 5] * 5, 4, 4)
    patch = cad.face(BRepBuilderAPI_MakeFace(support, cad.TOL))
    result = cad.sew([*retained, *trimmed, patch])
    expected = height * a * b * (8 / 15) ** 2
    change = _kernel.volume(result) - _kernel.volume(source)
    if not math.isclose(change, expected, rel_tol=1e-7, abs_tol=1e-9):
        raise KernelError("deform_failed", "Volume change disagrees with the patch integral")
    return result


def modify(f, source):
    copy = BRepBuilderAPI_Copy(source, copyGeom=True, copyMesh=False)
    if not copy.IsDone() or copy.Shape().IsNull():
        raise KernelError("copy_failed", "Could not isolate modifier input")
    if f["op"] == "draft":
        return _draft(f, copy.Shape())
    if f["op"] == "offset":
        return _offset(f, copy.Shape())
    return _deform(f, copy.Shape())
