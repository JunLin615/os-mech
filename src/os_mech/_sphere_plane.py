"""Contact of an exterior spherical patch with a supporting trimmed plane."""

import math

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.ElSLib import ElSLib
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Plane
from OCP.gp import gp_Ax3, gp_Pnt, gp_Trsf, gp_Vec
from OCP.Precision import Precision
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FORWARD, TopAbs_REVERSED
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

from ._references import _inside
from ._section import _distance, _members
from ._sphere_gap import _faces, _on_face, _spheres
from ._surfaces import bounds
from .engine import CONTACT_GUARD_MM, SPHERE_PLANE_LIMIT_MM, _matches_section, _sphere_plane_limit


def _trim_clear(face, point, width):
    if BRep_Tool.Tolerance_s(face) > CONTACT_GUARD_MM:
        return False
    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
    for node in _members(face, TopAbs_EDGE):
        edge = TopoDS.Edge(node)
        # A pole or parametric seam alone does not end a spherical patch.
        if BRep_Tool.Degenerated_s(edge) or BRep_Tool.IsClosed_s(edge, face):
            continue
        if _distance(vertex, edge) <= width + BRep_Tool.Tolerance_s(edge):
            return False
    return True


def _circle(sections, foot, normal, signed, radius, limit):
    # A Boolean warning leaves the section data unverified.
    if sections is None or len(sections) > 1:
        return None
    if not sections:
        return 0.0
    curve = BRepAdaptor_Curve(TopoDS.Edge(sections[0]))
    if curve.GetType() != GeomAbs_Circle:
        return None
    circle = curve.Circle()
    size = circle.Radius()
    if (
        abs(curve.LastParameter() - curve.FirstParameter() - math.tau) <= 1e-12
        and circle.Location().Distance(foot) <= limit
        and normal.IsParallel(circle.Axis().Direction(), 1e-12)
        and size > 0
        and _matches_section(size, signed, radius, limit)
    ):
        return size


def _supports(ball, plate, face, foot, normal, signed, limit):
    # Place complete solids in the plane frame. A nearby tip, a boss on the
    # plate or a continuation of the stem can invalidate a local tangent.
    transform = gp_Trsf()
    transform.SetTransformation(gp_Ax3(foot, normal))
    local = TopLoc_Location(transform)
    high = bounds(plate.Moved(local))["max"][2]
    low = bounds(ball.Moved(local))["min"][2]
    if max(abs(high), abs(low), abs(high - low), abs(low - signed)) > limit:
        return None
    for other in _faces(ball):
        if not other.IsSame(face) and bounds(other.Moved(local))["min"][2] <= CONTACT_GUARD_MM:
            return None
    return [high, low]


def _polar_extremum(sphere, near, shift, limit):
    """OCCT can snap both closest points to a polar vertex at zero gap."""
    if shift > Precision.Confusion_s():
        return False
    centre = sphere.Location()
    axis = gp_Vec(sphere.Position().Direction())
    return any(
        centre.Translated(axis.Multiplied(sign * sphere.Radius())).Distance(near) <= limit
        for sign in (-1, 1)
    )


def sphere_plane(a, b, points, sections, gap, scale):
    """Verify both finite supports and correct a snapped polar witness in place."""
    unresolved = {"method": "unresolved", "reason": "unverified_sphere_plane"}
    limit = _sphere_plane_limit(scale)
    for side, ball, plate in ((0, a, b), (1, b, a)):
        near = gp_Pnt(*points[side])
        opposite = gp_Pnt(*points[1 - side])
        for face, sphere in _spheres(ball):
            centre, radius = sphere.Location(), sphere.Radius()
            if abs(centre.Distance(near) - radius) > CONTACT_GUARD_MM:
                continue
            if not _on_face(face, sphere, near):
                continue
            for flat in _faces(plate):
                surface = BRepAdaptor_Surface(flat)
                if surface.GetType() != GeomAbs_Plane:
                    continue
                plane = surface.Plane()
                normal = plane.Axis().Direction()
                if plane.Direct() != (flat.Orientation() == TopAbs_FORWARD):
                    normal.Reverse()
                vector = gp_Vec(normal)
                distance = gp_Vec(plane.Location(), centre).Dot(vector)
                signed = distance - radius
                if abs(signed) > CONTACT_GUARD_MM or plane.Distance(opposite) > CONTACT_GUARD_MM:
                    continue
                foot = centre.Translated(vector.Multiplied(-distance))
                point = centre.Translated(vector.Multiplied(-radius))
                shift = max(point.Distance(near), foot.Distance(opposite))
                coordinates = (*centre.Coord(), radius, *plane.Location().Coord())
                if (
                    face.Orientation() not in (TopAbs_FORWARD, TopAbs_REVERSED)
                    or flat.Orientation() not in (TopAbs_FORWARD, TopAbs_REVERSED)
                    or sphere.Direct() != (face.Orientation() == TopAbs_FORWARD)
                    or radius <= 4 * CONTACT_GUARD_MM
                    or not limit
                    or max(map(math.ulp, coordinates)) > SPHERE_PLANE_LIMIT_MM
                    or max(gap, abs(signed), abs(point.Distance(foot) - gap)) > limit
                    or (shift > limit and not _polar_extremum(sphere, near, shift, limit))
                    or not _inside(flat, *ElSLib.Parameters_s(plane, foot))
                    or not _on_face(face, sphere, point)
                ):
                    return unresolved
                circle = _circle(sections, foot, normal, signed, radius, limit)
                if circle is None:
                    return unresolved
                clearance = CONTACT_GUARD_MM + circle
                if not _trim_clear(flat, foot, clearance) or not _trim_clear(
                    face, point, clearance
                ):
                    return unresolved
                limits = _supports(ball, plate, face, foot, normal, signed, limit)
                if limits is None:
                    return unresolved
                if shift > limit:
                    # Replace only after proving the analytic points lie in
                    # the retained patches and support the complete solids.
                    points[side] = list(point.Coord())
                    points[1 - side] = list(foot.Coord())
                return {
                    "method": "sphere_plane",
                    "sphere_index": side,
                    "sphere_center_mm": list(centre.Coord()),
                    "radius_mm": radius,
                    "normal": list(normal.Coord()),
                    "point_mm": list(foot.Coord()),
                    "section_radius_mm": circle,
                    "signed_gap_mm": signed,
                    "limits_mm": limits,
                    "limit_mm": limit,
                    "scale_mm": scale,
                }
