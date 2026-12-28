"""Independent support and material evidence for an empty near-contact Boolean."""

import math
from collections import Counter
from itertools import combinations, islice

from OCP.BOPAlgo import BOPAlgo_AlertUnableToOrientTheShape, BOPAlgo_Builder
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.collections import IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher as ShapeMap
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_Sphere
from OCP.gp import gp_Lin, gp_Pnt
from OCP.Message import Message_Warning
from OCP.Precision import Precision
from OCP.TopAbs import (
    TopAbs_EDGE,
    TopAbs_FACE,
    TopAbs_FORWARD,
    TopAbs_IN,
    TopAbs_REVERSED,
    TopAbs_SHELL,
    TopAbs_SOLID,
    TopAbs_VERTEX,
)
from OCP.TopExp import TopExp
from OCP.TopoDS import TopoDS

from ._kernel import _occt_errors
from ._sphere_plane import sphere_plane
from ._surfaces import bounds
from .engine import CONTACT_GUARD_MM, _axis_precision
from .errors import KernelError


def _members(shape, kind):
    result = ShapeMap()
    TopExp.MapShapes_s(shape, kind, result)
    return result


def _items(shape_map):
    # Indexed access avoids OCP's costly generic iterator on large maps.
    for index in range(1, len(shape_map) + 1):
        yield shape_map.FindKey(index)


def _separation(left, right):
    # A single non-overlapping pair of projections suffices for the entire
    # solids, even for edge or point contacts. Never widen these intervals.
    # Keep the strongest separation. At an edge one projection can
    # touch exactly while a different axis shows a nonzero opening.
    support, separation = None, -1.0
    for i, axis in enumerate("XYZ"):
        for a, b in ((left, right), (right, left)):
            high, low = a["max"][i], b["min"][i]
            if high <= low and low - high > separation:
                separation = low - high
                support = {"method": "separating_axis", "axis": axis, "limits_mm": [high, low]}
    return support


def _opposed(faces, precision, scale):
    """Check the two *input* supports before OCCT merged coincident geometry."""
    surfaces = [BRepAdaptor_Surface(TopoDS.Face(f)) for f in faces]
    kind = surfaces[0].GetType()
    if kind != surfaces[1].GetType():
        return None
    if kind == GeomAbs_Plane:
        p, q = (s.Plane() for s in surfaces)
    elif kind == GeomAbs_Cylinder:
        p, q = (s.Cylinder() for s in surfaces)
    elif kind == GeomAbs_Sphere:
        p, q = (s.Sphere() for s in surfaces)
    else:
        return None

    def direct(s, face):
        return s.Position().Direct() == (face.Orientation() == TopAbs_FORWARD)

    if any(f.Orientation() not in (TopAbs_FORWARD, TopAbs_REVERSED) for f in faces):
        return None
    opposed = direct(p, faces[0]) != direct(q, faces[1])
    if kind == GeomAbs_Sphere:
        # Short arcs revolved independently can reconstruct different sphere
        # centres. Bound the discrepancy over the *entire* spherical supports.
        error = p.Location().Distance(q.Location()) + abs(p.Radius() - q.Radius())
        if opposed and error <= Precision.Intersection_s():
            return "sphere", error
        return None
    u, v = p.Axis().Direction(), q.Axis().Direction()
    if not u.IsParallel(v, 64 * math.ulp(1.0)):
        return None
    # Bound the displacement due to tilt over the entire input extent.
    tilt = min(math.dist(u.Coord(), v.Coord()), math.dist(u.Coord(), v.Reversed().Coord()))
    drift = 2 * math.sqrt(3) * scale * tilt
    if kind == GeomAbs_Plane:
        error = drift + max(p.Distance(q.Location()), q.Distance(p.Location()))
        if opposed == (u.Dot(v) > 0) and error <= precision:
            return "plane", error
    elif opposed:
        error = (
            drift
            + abs(p.Radius() - q.Radius())
            + max(gp_Lin(p.Axis()).Distance(q.Location()), gp_Lin(q.Axis()).Distance(p.Location()))
        )
        if error <= precision:
            return "cylinder", error


def _pole_warning(alert):
    # Coincident spherical poles have no oriented tangent. A warning about
    # even one non-degenerate edge invalidates the partition certificate.
    if not isinstance(alert, BOPAlgo_AlertUnableToOrientTheShape):
        return False
    edges = _members(alert.GetShape(), TopAbs_EDGE)
    return bool(len(edges)) and all(BRep_Tool.Degenerated_s(TopoDS.Edge(e)) for e in _items(edges))


def _partition(a, b, filler, precision, scale, supports=None):
    """Require two distinct intact cells and account for their full interface."""
    if filler.HasWarnings():
        return None
    split = BOPAlgo_Builder()
    split.SetNonDestructive(True)
    split.AddArgument(a)
    split.AddArgument(b)
    split.PerformWithFiller(filler)
    if split.HasErrors() or split.Shape().NbChildren() != 2:
        return None
    cells = []
    for source in (a, b):
        parts = list(split.Modified(source))
        if len(parts) != 1 or split.IsDeleted(source) or parts[0].ShapeType() != TopAbs_SOLID:
            return None
        if not BRepCheck_Analyzer(parts[0]).IsValid():
            return None
        cells.append(parts[0])
    if cells[0].IsSame(cells[1]):
        return None
    left, right = sorted((_members(c, TopAbs_FACE) for c in cells), key=len)
    origins = split.Origins()
    originals = [_members(s, TopAbs_FACE) for s in (a, b)]
    shared, counts, residual = [], Counter(), 0.0
    matches_for_recheck = []
    for f in _items(left):
        if not right.Contains(f):
            continue
        other = right.FindKey(right.FindIndex(f))
        if not f.Reversed().IsEqual(other) or not origins.IsBound(f):
            return None
        parents = list(origins.Find(f))
        if len(parents) != 2:
            return None
        pair = []
        for faces in originals:
            matches = [faces.FindKey(faces.FindIndex(p)) for p in parents if faces.Contains(p)]
            if len(matches) != 1:
                return None
            pair.append(matches[0])
        match = _opposed(pair, precision, scale)
        if match is None:
            return None
        name, error = match
        if supports is not None:
            matches_for_recheck.append((name, pair))
        counts[name] += 1
        residual = max(residual, error)
        shared.append(f)
    if not shared:
        return None
    if split.HasWarnings() and (
        not counts["sphere"]
        or not all(_pole_warning(w) for w in split.GetReport().GetAlerts(Message_Warning))
    ):
        return None
    # A real seat elsewhere in the same pair cannot excuse an additional
    # isolated intersection. Include vertices as well as shared edge curves.
    for kind in (TopAbs_EDGE, TopAbs_VERTEX):
        covered = ShapeMap()
        for face in shared:
            TopExp.MapShapes_s(face, kind, covered)
        x, y = sorted((_members(c, kind) for c in cells), key=len)
        if any(y.Contains(s) and not covered.Contains(s) for s in _items(x)):
            return None
    if supports is not None:
        supports.extend(matches_for_recheck)
    return {"method": "opposed_faces", "faces": dict(counts), "support_error_mm": residual}


def _centroid(points):
    return [math.fsum(xs) / len(points) for xs in zip(*points, strict=True)]


def _candidates(distance, left, right):
    # Extrema can land on the boundary of a small lens of common material.
    # Try its centre first, then a bounded set of chords and interior slices.
    points = [
        _centroid((distance.PointOnShape1(i).Coord(), distance.PointOnShape2(i).Coord()))
        for i in range(1, 1 + min(8, distance.NbSolution()))
    ]
    yield _centroid(points)
    centre = [
        max(left["min"][i], right["min"][i]) / 2 + min(left["max"][i], right["max"][i]) / 2
        for i in range(3)
    ]
    yield centre
    for pair in combinations(points, 2):
        mid = _centroid(pair)
        yield mid
        for i, value in enumerate(centre):
            yield [*mid[:i], value, *mid[i + 1 :]]


def support_anchor(shape, point):
    """Locate a nearby native boundary point for choosing a coordinate origin."""
    return support_feature(shape, point)[0]


def support_feature(shape, point):
    """Keep the actual vertex, edge or face selected for the native witness."""
    with _occt_errors("contact_recheck_failed"):
        vertex = BRepBuilderAPI_MakeVertex(gp_Pnt(*point)).Vertex()
        best = None
        for shell in _items(_members(shape, TopAbs_SHELL)):
            query = BRepExtrema_DistShapeShape(vertex, shell)
            if not query.IsDone() or not query.NbSolution() or not math.isfinite(query.Value()):
                raise KernelError("distance_failed", "Could not locate a local contact origin")
            candidate = query.Value(), query.PointOnShape2(1).Coord()
            if best is None or candidate < best:
                best = candidate
                feature = query.SupportOnShape2(1)
        if best is None or not all(map(math.isfinite, best[1])):
            raise KernelError("distance_failed", "No finite local contact origin")
        return best[1], feature


def _interior(a, b, candidates):
    guard = max(
        CONTACT_GUARD_MM,
        *(
            BRep_Tool.MaxTolerance_s(s, t)
            for s in (a, b)
            for t in (TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX)
        ),
    )
    classifiers = [BRepClass3d_SolidClassifier(s) for s in (a, b)]
    shells = [_members(s, TopAbs_SHELL) for s in (a, b)]
    for xyz in candidates:
        if not all(math.isfinite(x) for x in xyz):
            continue
        point = gp_Pnt(*xyz)
        for classifier in classifiers:
            classifier.Perform(point, guard)
            if classifier.State() != TopAbs_IN:
                break
        else:
            # Distance to the solid itself is zero for an interior point.
            # Measure every boundary shell, including any internal cavities.
            vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
            margins = []
            for group in shells:
                distances = []
                for shell in _items(group):
                    d = BRepExtrema_DistShapeShape(vertex, shell)
                    if not d.IsDone() or not d.NbSolution() or d.InnerSolution():
                        return None
                    if not math.isfinite(d.Value()):
                        return None
                    distances.append(d.Value())
                margins.append(min(distances, default=0.0))
            if min(margins) > guard:
                return {
                    "method": "common_interior",
                    "point_mm": xyz,
                    "boundary_distances_mm": margins,
                    "guard_mm": guard,
                }


def evidence(a, b, distance, filler, sections, gap, points, supports=None):
    """A missed interior witness never constitutes a separation certificate."""
    try:
        with _occt_errors("contact_recheck_failed"):
            left, right = bounds(a), bounds(b)
            scale = max(
                1.0, *(abs(x) for box in (left, right) for row in box.values() for x in row)
            )
            precision = 64 * math.ulp(scale)
            if precision > CONTACT_GUARD_MM:
                return {"method": "unresolved", "reason": "coordinate_precision"}
            support = _separation(left, right)
            if support:
                hi, lo = support["limits_mm"]
                if lo - hi > gap + _axis_precision(hi, lo):
                    return {"method": "unresolved", "reason": "inconsistent_distance"}
                curves = None if filler.HasWarnings() else sections
                return sphere_plane(a, b, points, curves, gap, scale) or support
            candidates = _candidates(distance, left, right)
            partition = None
            if not sections:
                partition = _partition(
                    a, b, filler, min(precision, Precision.Intersection_s()), scale, supports
                )
                if partition:
                    # An independent material witness overrides even an
                    # apparently intact split. Reserve the longer search
                    # for pairs lacking a support certificate.
                    candidates = islice(candidates, 2)
            witness = _interior(a, b, candidates)
            if witness:
                return witness
            if partition:
                return partition
            if not filler.HasWarnings():
                tangent = sphere_plane(a, b, points, sections, gap, scale)
                if tangent:
                    return tangent
            return {"method": "unresolved", "reason": "unverified_interface"}
    except KernelError as exc:
        return {"method": "unresolved", "reason": exc.code}
