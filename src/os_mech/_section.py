"""Private BRep measurements of transverse sections and finite material probes."""

import math
from itertools import pairwise

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeVertex,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepTools import BRepTools, BRepTools_WireExplorer
from OCP.GeomAbs import (
    GeomAbs_BezierCurve,
    GeomAbs_BSplineCurve,
    GeomAbs_Circle,
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_Ellipse,
    GeomAbs_Line,
    GeomAbs_Plane,
    GeomAbs_Sphere,
    GeomAbs_Torus,
)
from OCP.GeomConvert import GeomConvert_BSplineCurveToBezierCurve
from OCP.gp import gp_Ax3, gp_Dir, gp_Lin, gp_Pln, gp_Pnt, gp_Trsf, gp_Vec
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.IntCurveSurface import IntCurveSurface_In, IntCurveSurface_Out, IntCurveSurface_Tangent
from OCP.Precision import Precision
from OCP.TopAbs import (
    TopAbs_COMPOUND,
    TopAbs_EDGE,
    TopAbs_FACE,
    TopAbs_FORWARD,
    TopAbs_IN,
    TopAbs_ON,
    TopAbs_OUT,
    TopAbs_REVERSED,
    TopAbs_VERTEX,
    TopAbs_WIRE,
)
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Iterator, TopoDS_Shape

from ._kernel import _boolean, _occt_errors
from ._quadrature import face_properties, length
from ._surfaces import _support, bounds
from .engine import CONTACT_GUARD_MM as _GUARD
from .errors import KernelError
from .frames import Frame


def _members(shape, kind):
    explorer = TopExp_Explorer(shape, kind)
    while explorer.More():
        yield explorer.Current()
        explorer.Next()


def _pieces(shape, kind):
    if shape.IsNull() or not BRepCheck_Analyzer(shape).IsValid():
        raise KernelError("invalid_intersection", "Invalid intersection shape")
    if shape.ShapeType() == kind:
        yield shape
    elif shape.ShapeType() == TopAbs_COMPOUND:
        children = TopoDS_Iterator(shape)
        while children.More():
            yield from _pieces(children.Value(), kind)
            children.Next()
    else:
        raise KernelError("ambiguous_intersection", "Unexpected intersection dimension")


def _distance(a, b):
    query = BRepExtrema_DistShapeShape(a, b)
    if not query.IsDone() or not query.NbSolution() or not math.isfinite(query.Value()):
        raise KernelError("distance_failed", "Could not establish separation")
    return query.Value()


def _positive(value):
    if not math.isfinite(value) or value <= 0:
        raise KernelError("invalid_measurement", "Expected a finite positive measurement")
    return value


def _check_resolution(*values):
    if any(not math.isfinite(v) or math.ulp(v) > _GUARD for v in values):
        raise KernelError("insufficient_precision", "Coordinates exceed the measurement resolution")


def _cutting_face(shape, frame: Frame, inverse: Frame):
    # Enclose the entire projected bounding box, even if the requested origin
    # lies far outside the stock. A finite face also supports distance queries.
    box = bounds(shape)
    center = [a / 2 + b / 2 for a, b in zip(box["min"], box["max"], strict=True)]
    u, v, w = inverse.point(center)
    extent = _positive(math.dist(box["min"], box["max"]) + 1)
    _check_resolution(*center, u, v, w, extent)
    normal = gp_Dir(*frame.z)
    plane = gp_Pln(gp_Ax3(gp_Pnt(*frame.origin), normal, gp_Dir(*frame.x)))
    builder = BRepBuilderAPI_MakeFace(plane, u - extent, u + extent, v - extent, v + extent)
    if not builder.IsDone():
        raise KernelError("section_failed", "Could not construct cutting face")
    cutter = builder.Face()
    for node in _members(shape, TopAbs_FACE):
        surface = BRepAdaptor_Surface(TopoDS.Face(node))
        if surface.GetType() == GeomAbs_Plane:
            support = surface.Plane()
            if (
                normal.IsParallel(support.Axis().Direction(), 1e-10)
                and plane.Distance(support.Location()) <= _GUARD
            ):
                raise KernelError("coincident_face", "Section coincides with a boundary face")
        elif surface.GetType() == GeomAbs_Cylinder:
            support = surface.Cylinder()
            if (
                normal.IsNormal(support.Axis().Direction(), 1e-10)
                and abs(plane.Distance(support.Location()) - support.Radius()) <= _GUARD
                and _distance(cutter, node) <= _GUARD
            ):
                raise KernelError("tangent_section", "Section grazes a cylindrical face")
        elif surface.GetType() == GeomAbs_Sphere:
            sphere = surface.Sphere()
            if (
                abs(plane.Distance(sphere.Location()) - sphere.Radius()) <= _GUARD
                and _distance(cutter, node) <= _GUARD
            ):
                raise KernelError("tangent_section", "Section grazes a spherical face")
        elif surface.GetType() == GeomAbs_Torus:
            torus = surface.Torus()
            axis = torus.Axis().Direction()
            # Critical signed heights of a torus along the cutting normal are
            # ± the projected major radius ± the rolling circle radius. An
            # internal cavity can disappear while a surrounding section survives.
            tilt = math.hypot(*gp_Vec(normal).Crossed(gp_Vec(axis)).Coord())
            major, minor = torus.MajorRadius() * tilt, torus.MinorRadius()
            height = plane.Distance(torus.Location())
            if (
                min(abs(height - level) for level in (major + minor, abs(major - minor))) <= _GUARD
                and _distance(cutter, node) <= _GUARD
            ):
                raise KernelError("tangent_section", "Section grazes a toroidal face")
        elif surface.GetType() == GeomAbs_Cone:
            cone = surface.Cone()
            if (
                plane.Distance(cone.Apex()) <= _GUARD
                and abs(abs(normal.Dot(cone.Axis().Direction())) - abs(math.sin(cone.SemiAngle())))
                <= 1e-10
                and _distance(cutter, node) <= _GUARD
            ):
                raise KernelError("tangent_section", "Section grazes a conical face")
    return cutter


def _within_chord(arc, tolerance):
    # A positive-weight Bezier curve lies in the convex hull of its poles.
    # A radius-tolerance neighbourhood of the finite chord is also convex.
    start, end = arc.StartPoint(), arc.EndPoint()
    chord = gp_Vec(start, end)
    square = chord.SquareMagnitude()
    for i in range(1, arc.NbPoles() + 1):
        point = arc.Pole(i)
        t = gp_Vec(start, point).Dot(chord) / square if square else 0.0
        nearest = start.Translated(chord.Multiplied(min(1.0, max(0.0, t))))
        if arc.Weight(i) <= 0 or point.Distance(nearest) > tolerance:
            return False
    return True


class _Contours:
    """Project exact edges into one plane and optionally sample their curves."""

    def __init__(self, inverse: Frame, deflection: float):
        self.inverse = inverse
        self.deflection = deflection
        self.remaining = 65536

    def xy(self, point):
        return list(self.inverse.point(point.Coord())[:2])

    def spline_points(self, curve):
        lo, hi = curve.FirstParameter(), curve.LastParameter()
        if curve.GetType() == GeomAbs_BezierCurve:
            arc = curve.Bezier().Copy()
            arc.Segment(lo, hi)
            work = [(arc, 0)]
        else:
            spline = curve.BSpline()
            if spline.NbKnots() > self.remaining:
                return None
            pieces = GeomConvert_BSplineCurveToBezierCurve(spline, lo, hi, 1e-12)
            work = [(pieces.Arc(i), 0) for i in range(pieces.NbArcs(), 0, -1)]
        points = []
        while work:
            arc, depth = work.pop()
            if self.remaining < 2 or depth > 24:
                return None
            self.remaining -= 1
            if _within_chord(arc, self.deflection):
                if not points:
                    self.remaining -= 1
                    points.append(self.xy(arc.StartPoint()))
                points.append(self.xy(arc.EndPoint()))
            else:
                left = arc.Copy()
                left.Segment(0.0, 0.5)
                arc.Segment(0.5, 1.0)
                work.extend(((arc, depth + 1), (left, depth + 1)))
        return points or None

    def curve(self, edge):
        curve = BRepAdaptor_Curve(edge)
        start, end = curve.FirstParameter(), curve.LastParameter()
        if edge.Orientation() == TopAbs_REVERSED:
            start, end = end, start
        kind = curve.GetType()
        record = {
            "type": kind.name.removeprefix("GeomAbs_").lower(),
            "length_mm": _positive(length(curve)),
            "start_mm": self.xy(curve.Value(start)),
            "end_mm": self.xy(curve.Value(end)),
            "samples_mm": None,
        }
        if kind in (GeomAbs_BezierCurve, GeomAbs_BSplineCurve):
            try:
                with _occt_errors("sampling_failed"):
                    points = self.spline_points(curve)
                    if points and start > end:
                        points.reverse()
                    record["samples_mm"] = points
            except KernelError:
                pass  # Optional points cannot invalidate the measured length or area.
            return record
        if kind == GeomAbs_Line:
            count = 1
        elif kind in (GeomAbs_Circle, GeomAbs_Ellipse):
            if kind == GeomAbs_Circle:
                conic = curve.Circle()
                radius = record["radius_mm"] = _positive(conic.Radius())
            else:
                conic = curve.Ellipse()
                radius = record["major_radius_mm"] = _positive(conic.MajorRadius())
                record["minor_radius_mm"] = _positive(conic.MinorRadius())
            record["center_mm"] = self.xy(conic.Location())
            # The second derivative in angular parameter has norm at most
            # the major radius. Chord interpolation error is at most R * du² / 8.
            step = min(math.pi / 2, math.sqrt(8 * self.deflection / radius))
            if step == 0 or abs(end - start) > step * self.remaining:
                return record
            count = max(1, math.ceil(abs(end - start) / step))
        else:
            return record
        if count + 1 <= self.remaining:
            record["samples_mm"] = [
                self.xy(curve.Value(start + (end - start) * i / count)) for i in range(count + 1)
            ]
            self.remaining -= count + 1
        return record

    def region(self, face):
        area, centre = face_properties(face, strict=True)
        outer = BRepTools.OuterWire_s(face)
        loops = []
        for node in _members(face, TopAbs_WIRE):
            wire = TopoDS.Wire(node)
            edges = BRepTools_WireExplorer(wire, face)
            curves = []
            while edges.More():
                curves.append(self.curve(edges.Current()))
                edges.Next()
            if not BRep_Tool.IsClosed_s(wire) or len(curves) != wire.NbChildren():
                raise KernelError("incomplete_loop", "Section boundary is incomplete")
            loops.append(
                {
                    "role": "outer" if wire.IsSame(outer) else "hole",
                    "curves": curves,
                    "perimeter_mm": _positive(math.fsum(c["length_mm"] for c in curves)),
                }
            )
        if sum(loop["role"] == "outer" for loop in loops) != 1:
            raise KernelError("ambiguous_loop", "Expected exactly one outer wire per face")
        return {
            "area_mm2": _positive(area),
            "centroid_mm": self.xy(centre),
            "perimeter_mm": math.fsum(loop["perimeter_mm"] for loop in loops),
            "loops": sorted(loops, key=lambda loop: loop["role"] != "outer"),
        }


def slice_solid(shape: TopoDS_Shape, frame: Frame, deflection: float) -> dict:
    with _occt_errors("section_failed"):
        _check_resolution(*frame.origin)
        inverse = frame.inverse()
        cutter = _cutting_face(shape, frame, inverse)
        contours = _Contours(inverse, deflection)
        faces = _pieces(_boolean("common", cutter, shape), TopAbs_FACE)
        regions = [contours.region(TopoDS.Face(face)) for face in faces]
        if not regions and _distance(cutter, shape) <= _GUARD:
            raise KernelError("tangent_section", "Section touches the solid without a clear cut")
        return {
            "regions": regions,
            "area_mm2": math.fsum(region["area_mm2"] for region in regions),
            "perimeter_mm": math.fsum(region["perimeter_mm"] for region in regions),
        }


def _seam(face, point):
    # A closed cylinder, for example, has a parameter seam on a smooth face.
    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
    for edge in _members(face, TopAbs_EDGE):
        if BRep_Tool.IsClosed_s(TopoDS.Edge(edge), face) and _distance(vertex, edge) <= _GUARD:
            return True
    return False


def _sphere_boundary(face, point, event):
    # A real trim can meet the same vertex as a parameter seam. Inspect every
    # edge, even after finding the seam, before treating the pole as smooth.
    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
    seam = pole = trimmed = False
    nearest = None
    for node in _members(face, TopAbs_EDGE):
        edge = TopoDS.Edge(node)
        if BRep_Tool.Degenerated_s(edge):
            u0, u1, v0, v1 = BRepTools.UVBounds_s(face, edge)
            if (
                abs(u1 - u0 - math.tau) <= 1e-9
                and abs(v1 - v0) <= 1e-9
                and abs(abs(v0) - math.pi / 2) <= 1e-9
                and any(
                    BRep_Tool.Pnt_s(TopoDS.Vertex(v)).Distance(point) <= _GUARD
                    for v in _members(edge, TopAbs_VERTEX)
                )
            ):
                pole = True
            continue
        distance = _distance(vertex, edge)
        if BRep_Tool.IsClosed_s(edge, face):
            seam |= distance <= _GUARD
        else:
            nearest = distance if nearest is None else min(nearest, distance)
            trimmed |= distance <= _GUARD + BRep_Tool.Tolerance_s(edge)
    event.update(seam=seam, full_pole=pole, trim_distance_mm=nearest)
    if trimmed:
        return "physical_trim"
    if not seam:
        return "missing_seam"
    return None


def _pole_transition(query, i, line, length, classifier, event):
    # At a sphere pole dS/du collapses. The outward radius still has a
    # well-defined direction, including on a mirrored face or a cavity.
    radius, dot = event["sphere_radius_mm"], event["normal_dot"]
    if event["pole_distance_mm"] > _GUARD or not event.get("full_pole"):
        return "grazing" if abs(dot) < 0.5 else "unconfirmed_pole"
    if (
        radius <= 4 * _GUARD
        or event["radial_error_mm"] > _GUARD
        or BRep_Tool.Tolerance_s(query.Face(i)) > _GUARD
    ):
        return "unresolved_support"
    if abs(dot) < 0.5:
        return "grazing"

    # A fixed few guard lengths can be classified outside on *both* sides
    # of a large sphere. Scale the witnesses, keeping each inside its own
    # open interval on this finite probe. Never step across a nearby face.
    t = event["distance_mm"]
    lo = query.WParameter(i - 1) if i > 1 else 0.0
    hi = query.WParameter(i + 1) if i < query.NbPnt() else length
    step = min(max(4 * _GUARD, 1e-6 * radius), (t - lo) / 2, (hi - t) / 2)
    if not step > _GUARD:
        return "short_neighbor"
    event["witness_step_mm"] = step
    states = []
    for s in (t - step, t + step):
        point = line.Location().Translated(gp_Vec(line.Direction()).Multiplied(s))
        classifier.Perform(point, _GUARD)
        states.append(classifier.State())
    event["witness_states"] = [state.name.removeprefix("TopAbs_").lower() for state in states]
    expected = [TopAbs_OUT, TopAbs_IN] if dot < 0 else [TopAbs_IN, TopAbs_OUT]
    if states != expected:
        return "unconfirmed_sides"
    event.update(transition="enter" if dot < 0 else "exit", method="spherical_pole")
    return None


_TRANSITIONS = {
    IntCurveSurface_In: "enter",
    IntCurveSurface_Out: "exit",
    IntCurveSurface_Tangent: "tangent",
}


def _face_event(query, i, line, length, classifier, offset):
    face, point = query.Face(i), query.Pnt(i)
    surface = BRepAdaptor_Surface(face)
    kind, state = surface.GetType(), query.State(i)
    native = _TRANSITIONS[query.Transition(i)]
    position = list(point.Translated(offset).Coord())
    distance = query.WParameter(i)
    _check_resolution(distance, *position)
    event = {
        "distance_mm": distance,
        "point_mm": position,
        "surface": kind.name.removeprefix("GeomAbs_").lower(),
        "face_state": state.name.removeprefix("TopAbs_").lower(),
        "native_transition": native,
        "transition": None,
    }
    reason = None
    if kind == GeomAbs_Sphere:
        sphere = surface.Sphere()
        center = list(sphere.Location().Translated(offset).Coord())
        radial = gp_Vec(sphere.Location(), point)
        norm = _positive(radial.Magnitude())
        outward = sphere.Direct() == (face.Orientation() == TopAbs_FORWARD)
        dot = radial.Dot(gp_Vec(line.Direction())) / norm
        pole_distance = radial.Crossed(gp_Vec(sphere.Position().Direction())).Magnitude()
        _check_resolution(*center, sphere.Radius(), dot, pole_distance)
        event.update(
            sphere_center_mm=center,
            sphere_radius_mm=sphere.Radius(),
            sphere_direct=sphere.Direct(),
            face_reversed=face.Orientation() == TopAbs_REVERSED,
            normal_dot=dot if outward else -dot,
            radial_error_mm=abs(norm - sphere.Radius()),
            pole_distance_mm=pole_distance,
        )
        if face.Orientation() not in (TopAbs_FORWARD, TopAbs_REVERSED):
            reason = "ambiguous_orientation"
        elif state == TopAbs_ON:
            reason = _sphere_boundary(face, point, event)
    elif kind == GeomAbs_Plane:
        event["plane_axis"] = list(surface.Plane().Axis().Direction().Coord())
        _check_resolution(*event["plane_axis"])

    if not reason and native == "tangent":
        reason = (
            _pole_transition(query, i, line, length, classifier, event)
            if kind == GeomAbs_Sphere
            else "tangent"
        )
    elif not reason and (
        state == TopAbs_IN
        or (state == TopAbs_ON and (kind == GeomAbs_Sphere or _seam(face, point)))
    ):
        event.update(transition=native, method="native")
    elif not reason:
        reason = "face_boundary"
    if reason:
        event["reason"] = reason
    return event


def _crossings(shape, line, length, classifier, offset, events, supports, restore):
    query = IntCurvesFace_ShapeIntersector()
    query.Load(shape, _GUARD)
    query.Perform(line, 0, length)
    if not query.IsDone():
        raise KernelError("probe_failed", "Could not intersect all boundary faces")
    # Preserve every raw hit for diagnostics, even if one of them prevents
    # the whole segment from yielding material intervals.
    for i in range(1, query.NbPnt() + 1):
        events.append(_face_event(query, i, line, length, classifier, offset))
        if supports is not None:
            # Retain the crossed face's native support for precision-sensitive
            # interval reductions. Undo the temporary placement as a location,
            # without subtracting the shift from an already rounded hit point.
            face = query.Face(i)
            if restore is not None:
                face = TopoDS.Face(face.Moved(restore))
            support = _support(face)
            if support["type"] == "sphere":
                sphere = BRepAdaptor_Surface(face).Sphere()
                support.update(point=sphere.Location().Coord(), radius=sphere.Radius())
            elif support["type"] == "cone":
                cone = BRepAdaptor_Surface(face).Cone()
                support.update(
                    point=cone.Location().Coord(),
                    axis=cone.Axis().Direction().Coord(),
                    radius=cone.RefRadius(),
                    angle=cone.SemiAngle(),
                )
                _check_resolution(
                    *support["point"], *support["axis"], support["radius"], support["angle"]
                )
            elif support["type"] not in ("plane", "cylinder"):
                support["tolerance"] = BRep_Tool.Tolerance_s(face)
            supports.append(support)
    distances = []
    for i, event in enumerate(events):
        if event["transition"] is None:
            if event["native_transition"] == "tangent":
                raise KernelError("tangent_probe", "No verified transverse crossing at a contact")
            raise KernelError("boundary_hit", "Probe hits a face boundary")
        if event["transition"] != ("exit" if i % 2 else "enter"):
            raise KernelError("ambiguous_probe", "Boundary crossings do not alternate")
        distances.append(event["distance_mm"])
    if len(distances) % 2:
        raise KernelError("incomplete_probe", "Missing entry or exit crossing")
    return distances


def inside_material(shape: TopoDS_Shape, point) -> bool:
    """Require a strictly interior witness after clipping back to a finite probe."""
    with _occt_errors("probe_failed"):
        _check_resolution(*point)
        return BRepClass3d_SolidClassifier(shape, gp_Pnt(*point), _GUARD).State() == TopAbs_IN


def verify_bracket(shape: TopoDS_Shape, outside, inside, tolerance):
    """Require two strict classifications around a crossing with no analytic root."""
    with _occt_errors("probe_failed"):
        _check_resolution(*outside, *inside, tolerance)
        tolerance = max(
            tolerance, Precision.Confusion_s(), 2 * max(map(math.ulp, outside + inside))
        )
        if 2 * tolerance >= math.dist(outside, inside):
            raise KernelError("ambiguous_probe", "Witnesses cannot resolve a material crossing")
        classifier = BRepClass3d_SolidClassifier(shape)
        for point, expected in ((outside, TopAbs_OUT), (inside, TopAbs_IN)):
            classifier.Perform(gp_Pnt(*point), tolerance)
            if classifier.State() != expected:
                raise KernelError("ambiguous_probe", "Could not bracket a material crossing")


def _verify_clip(shape, edge, start, crossings):
    # Check all witnesses independently against the solid/segment Boolean.
    ends = []
    for node in _pieces(_boolean("common", edge, shape), TopAbs_EDGE):
        curve = BRepAdaptor_Curve(TopoDS.Edge(node))
        for u in (curve.FirstParameter(), curve.LastParameter()):
            ends.append(start.Distance(curve.Value(u)))
    if len(ends) != len(crossings) or not all(
        abs(a - b) <= _GUARD for a, b in zip(sorted(ends), crossings, strict=True)
    ):
        raise KernelError("inconsistent_probe", "Clipped edges disagree with face crossings")


def probe(
    shape: TopoDS_Shape,
    start: list,
    end: list,
    length: float,
    events: list | None = None,
    *,
    supports: list | None = None,
) -> list[dict]:
    with _occt_errors("probe_failed"):
        _check_resolution(*start, *end, length)
        a, b = gp_Pnt(*start), gp_Pnt(*end)
        offset = gp_Vec()
        restore = None
        # A short segment far from the origin loses significant digits in
        # line/cylinder intersections. Use the same midpoint in either
        # direction, translating a view of the solid without copying geometry.
        # Full screening lines already near the origin need no placement.
        if max(map(abs, (*start, *end))) > length:
            shift = gp_Vec(*(-(x / 2 + y / 2) for x, y in zip(start, end, strict=True)))
            move = gp_Trsf()
            move.SetTranslation(shift)
            offset = shift.Reversed()
            placement = TopLoc_Location(move)
            shape = shape.Moved(placement)
            if supports is not None:
                restore = placement.Inverted()
            a.Translate(shift)
            b.Translate(shift)
        classifier = BRepClass3d_SolidClassifier(shape)
        for point in (a, b):
            classifier.Perform(point, _GUARD)
            if classifier.State() != TopAbs_OUT:
                raise KernelError("endpoint_not_outside", "Both endpoints must be outside material")
        direction = gp_Dir(*(y - x for x, y in zip(start, end, strict=True)))
        line = gp_Lin(a, direction)
        crossings = _crossings(
            shape,
            line,
            length,
            classifier,
            offset,
            [] if events is None else events,
            supports,
            restore,
        )
        edge = BRepBuilderAPI_MakeEdge(a, b).Edge()
        if not crossings:
            if _distance(edge, shape) <= _GUARD:
                raise KernelError("boundary_hit", "Could not establish separation from the solid")
            return []
        _verify_clip(shape, edge, a, crossings)

        def point_at(origin, t):
            return [x + t * d for x, d in zip(origin, direction.Coord(), strict=True)]

        intervals = []
        for index, (lo, hi) in enumerate(pairwise([0.0, *crossings, length])):
            if hi - lo <= 2 * _GUARD:
                raise KernelError("ambiguous_probe", "Crossings are too close to distinguish")
            classifier.Perform(gp_Pnt(*point_at(a.Coord(), lo / 2 + hi / 2)), _GUARD)
            if classifier.State() != (TopAbs_IN if index % 2 else TopAbs_OUT):
                raise KernelError("ambiguous_probe", "Unconfirmed interior or exterior interval")
            if index % 2:
                intervals.append(
                    {
                        "start_mm": lo,
                        "end_mm": hi,
                        "thickness_mm": hi - lo,
                        "entry_mm": point_at(start, lo),
                        "exit_mm": point_at(start, hi),
                    }
                )
        return intervals
