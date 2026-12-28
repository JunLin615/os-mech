"""Cross-check close contacts in the original part coordinates."""

import math
from fractions import Fraction
from itertools import product

from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_Sphere
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCP.TopoDS import TopoDS

from ._interval_precision import _dot, _root, _subtract
from ._kernel import _occt_errors
from ._sphere_gap import _faces
from .errors import KernelError


def _up(value):
    number = float(value)
    return math.nextafter(number, math.inf) if number < value else number


def _vector(point):
    return tuple(map(Fraction, point.Coord()))


def _source(shape, history, placed, kind):
    # Use OCCT's actual face history. The closest point may be on a rim or
    # on a *different* interface of a multi-bearing part.
    for face in _faces(shape):
        target = face
        for transform in history:
            target = transform.ModifiedShape(target)
        if not target.IsSame(placed):
            continue
        surface = BRepAdaptor_Surface(face, False)
        if kind == "sphere" and surface.GetType() == GeomAbs_Sphere:
            return surface.Sphere()
        if kind == "cylinder" and surface.GetType() == GeomAbs_Cylinder:
            return surface.Cylinder()
        if kind == "plane" and surface.GetType() == GeomAbs_Plane:
            return surface.Plane()
        break
    raise KernelError("contact_recheck_failed", "Could not trace the original support face")


def _distance2(kind, p, q, a, b):
    delta = _subtract(a.local(b.point(_vector(q.Location()))), _vector(p.Location()))
    norm = _dot(delta, delta)
    if kind == "sphere":
        return norm
    axis = _vector(p.Axis().Direction())
    axial = _dot(delta, axis) ** 2 / _dot(axis, axis)
    return axial if kind == "plane" else norm - axial


def support_error(shapes, frames, history, supports):
    """Retain the centre, axis and plane displacement lost on moving a large solid."""
    with _occt_errors("contact_recheck_failed"):
        a, b = frames
        error = 0
        for kind, faces in supports:
            p, q = (
                _source(shape, trace, face, kind)
                for shape, trace, face in zip(shapes, history, faces, strict=True)
            )
            square = max(_distance2(kind, p, q, a, b), _distance2(kind, q, p, b, a))
            distance, rounding = _root(square)
            radial = 0 if kind == "plane" else abs(Fraction(p.Radius()) - Fraction(q.Radius()))
            error = max(error, distance + rounding + radial)
        return _up(error)


def _aligned_axis(direction):
    if direction.count(0) == 2:
        return next(i for i, d in enumerate(direction) if d)


def _kind(part):
    # A rigid feature changes placement, not the class of the result.
    features = {f["id"]: f for f in part._design.get("features", ())}
    result = features.get(part._design.get("result"))
    while result and result["op"] == "transform":
        result = features[result["source"]]
    return result["op"] if result else None


def _carrier(shape, feature):
    """Find a round support at the selected feature, even on a cut or fused part."""
    from ._contact import _members

    kind = feature.ShapeType()
    if kind == TopAbs_EDGE:
        curve = BRepAdaptor_Curve(TopoDS.Edge(feature))
        if curve.GetType() == GeomAbs_Circle:
            # A disk contains the full trimmed rim, including both seam endpoints.
            return curve.Circle(), "disk"
    for face in (feature,) if kind == TopAbs_FACE else _faces(shape):
        surface = BRepAdaptor_Surface(TopoDS.Face(face), False)
        if surface.GetType() not in (GeomAbs_Cylinder, GeomAbs_Sphere):
            continue
        if kind != TopAbs_FACE and not _members(face, kind).Contains(feature):
            continue
        if surface.GetType() == GeomAbs_Sphere:
            return surface.Sphere(), "ball"
        return surface.Cylinder(), "bar"


def _envelope(feature, frame, reference, carrier):
    """A superset of the selected feature, independent of any distant lugs."""
    from ._surfaces import bounds

    box = bounds(feature)
    corners = product(*zip(box["min"], box["max"], strict=True))
    placed = [reference.local(frame.point(tuple(map(Fraction, p)))) for p in corners]
    limits = [(min(row), max(row)) for row in zip(*placed, strict=True)]
    if carrier:
        support, kind = carrier
        centre = reference.local(frame.point(_vector(support.Location())))
        radius = Fraction(support.Radius())
        if kind != "ball":
            direction = frame.direction(_vector(support.Axis().Direction()))
            axis = _aligned_axis(tuple(_dot(row, direction) for row in reference.inverse))
            if axis is not None:
                line = [(x, x) for x in centre]
                if kind == "bar":
                    line[axis] = limits[axis]
                return line, axis, radius
        if kind != "bar":
            return [(x, x) for x in centre], None, radius
    return limits, None, 0


def _witness_distance(carrier, frame, opposite, anchor, point):
    """Check the original opposite anchor against the unrounded curved support."""
    support, kind = carrier
    delta = _subtract(frame.local(opposite.point(point)), _vector(support.Location()))
    axis = _vector(support.Axis().Direction())
    axis2 = _dot(axis, axis)
    along = _dot(delta, axis)
    radial, rounding = _root(_dot(delta, delta) - along**2 / axis2)
    # For tilted rims and cylinders use the circle through the selected
    # station. Retain the axial component even at a seam vertex.
    if kind == "bar":
        along -= _dot(_subtract(anchor, _vector(support.Location())), axis)
    clearance = abs(radial - Fraction(support.Radius())) + rounding
    distance, rounding = _root(clearance**2 + along**2 / axis2)
    return distance + rounding


def _primitive(part, frame, reference):
    """Represent a box, ball or finite round bar before any world rounding."""
    from ._surfaces import bounds

    kind = _kind(part)

    def point(p):
        return reference.local(frame.point(tuple(map(Fraction, p))))

    def axis(d):
        return _aligned_axis(tuple(_dot(row, frame.direction(d)) for row in reference.inverse))

    if kind == "sphere":
        surface = BRepAdaptor_Surface(next(_faces(part._shape)), False)
        if surface.GetType() == GeomAbs_Sphere:
            ball = surface.Sphere()
            c = point(ball.Location().Coord())
            return list(zip(c, c, strict=True)), None, Fraction(ball.Radius())
    if kind not in ("box", "cylinder"):
        return None
    box = bounds(part._shape)
    lo, hi = box["min"], box["max"]
    radius, longitudinal = 0, None
    for face in _faces(part._shape):
        surface = BRepAdaptor_Surface(face, False)
        if surface.GetType() == GeomAbs_Plane:
            normal = _vector(surface.Plane().Axis().Direction())
            if _aligned_axis(normal) is None or axis(normal) is None:
                return None
        elif kind == "cylinder" and surface.GetType() == GeomAbs_Cylinder:
            bar = surface.Cylinder()
            direction = _vector(bar.Axis().Direction())
            native = _aligned_axis(direction)
            longitudinal = axis(direction)
            if native is None or longitudinal is None:
                return None
            for i, v in enumerate(bar.Location().Coord()):
                if i != native:
                    lo[i] = hi[i] = v
            radius = Fraction(bar.Radius())
        else:
            return None
    if kind == "cylinder" and not radius:
        return None
    intervals = [sorted(x) for x in zip(point(lo), point(hi), strict=True)]
    return intervals, longitudinal, radius


def _length_upper(components):
    distance, rounding = _root(sum(max(v, 0) ** 2 for v in components))
    return distance + rounding


def _radial_gap(items, walls, dimensions):
    """Distance in a cross section, including when one rim fits inside the other.

    The smallest distance between centres checks external contact. The
    largest distance checks the hole side of each circular support. A
    trimmed rim is contained by the circle, not by its interior alone.
    """
    a, b = (item[0] for item in items)
    closest, farthest = [], []
    for k in dimensions:
        (x, y), (u, v) = a[k], b[k]
        closest.append(max(x - v, u - y))
        farthest.append(max(y - u, v - x))
    if len(dimensions) == 2:
        radii = [radius if axis is not None else 0 for _, axis, radius in items]
    else:
        radii = [radius for _, _, radius in items]
    if not any(radii) and max(closest) <= 0:
        return max(closest)
    outside = _length_upper(closest) - sum(radii)
    if not any(walls):
        return outside
    far, rounding = _root(_dot(farthest, farthest))
    inside = max(
        (r if wall else 0) - other for r, wall, other in zip(radii, walls, radii[::-1], strict=True)
    )
    return max(outside, inside - (far - rounding))


def _distance(items, walls):
    axes = {item[1] for item in items if item[1] is not None}
    if not axes:
        return _radial_gap(items, walls, range(3))
    axis = axes.pop()
    (x, y), (u, v) = (item[0][axis] for item in items)
    axial = max(x - v, u - y)
    radial = _radial_gap(items, walls, [k for k in range(3) if k != axis])
    # Either a rim or an end plane might separate the parts. Neither
    # component alone bounds a diagonal approach to the end of a bore.
    distance = _length_upper([axial, radial]) if max(axial, radial) > 0 else max(axial, radial)
    return distance - sum(r for _, k, r in items if k is None)


def _circle_to_edge(parts, frames, features, gap):
    """Find a second pair of points when the kernel chose an endpoint.

    A full circle may pass nearer the inside of an adjacent segment.
    Project only onto the finite segment and keep the displacement out of
    its plane. A trimmed arc might not contain the required direction.
    """
    from OCP.GeomAbs import GeomAbs_Line
    from OCP.TopAbs import TopAbs_VERTEX

    from ._contact import _items, _members

    for i, corner in enumerate(features):
        if corner.ShapeType() != TopAbs_VERTEX:
            continue
        rim = features[1 - i]
        if rim.ShapeType() != TopAbs_EDGE:
            continue
        curve = BRepAdaptor_Curve(TopoDS.Edge(rim))
        if (
            curve.GetType() != GeomAbs_Circle
            or not curve.IsClosed()
            or curve.LastParameter() - curve.FirstParameter() < math.tau
        ):
            continue
        circle = curve.Circle()
        frame, other = frames[i], frames[1 - i]
        centre = frame.local(other.point(_vector(circle.Location())))
        direction = other.direction(_vector(circle.Axis().Direction()))
        normal = tuple(_dot(row, direction) for row in frame.inverse)
        for edge in _items(_members(parts[i]._shape, TopAbs_EDGE)):
            if not _members(edge, TopAbs_VERTEX).Contains(corner):
                continue
            line = BRepAdaptor_Curve(TopoDS.Edge(edge))
            if line.GetType() != GeomAbs_Line:
                continue
            start = _vector(line.Value(line.FirstParameter()))
            end = _vector(line.Value(line.LastParameter()))
            segment = _subtract(end, start)
            if _dot(segment, normal) or not any(segment):
                continue
            delta = _subtract(centre, start)
            t = _dot(delta, segment) / _dot(segment, segment)
            if not 0 < t < 1:
                continue
            foot = _subtract(delta, (t * d for d in segment))
            axial = _dot(foot, normal) ** 2 / _dot(normal, normal)
            distance, error = _root(_dot(foot, foot) - axial)
            radial = abs(distance - Fraction(circle.Radius())) + error
            length, error = _root(radial**2 + axial)
            gap = min(gap, length + error)
    return gap


def _face_opening(ball, plate, feature, gap):
    """A sphere can approach the interior of a plane more closely than its edge."""
    from OCP.ElSLib import ElSLib
    from OCP.gp import gp_Pnt

    from ._contact import _members
    from ._references import _inside
    from ._sphere_plane import _trim_clear
    from .engine import CONTACT_GUARD_MM

    centre = tuple(span[0] for span in ball[0])
    for face in _faces(plate._shape):
        if not _members(face, feature.ShapeType()).Contains(feature):
            continue
        surface = BRepAdaptor_Surface(face, False)
        if surface.GetType() != GeomAbs_Plane:
            continue
        plane = surface.Plane()
        normal = _vector(plane.Axis().Direction())
        offset = _dot(normal, _subtract(centre, _vector(plane.Location())))
        factor = offset / _dot(normal, normal)
        distance, rounding = _root(factor * offset)
        separation = distance - ball[2]
        if separation < rounding or separation + rounding >= gap:
            continue
        projection = _subtract(centre, (factor * v for v in normal))
        foot = gp_Pnt(*map(float, projection))
        width = CONTACT_GUARD_MM + 64 * max(math.ulp(x) for x in projection)
        if _inside(face, *ElSLib.Parameters_s(plane, foot)) and _trim_clear(face, foot, width):
            gap = separation + rounding
    return gap


def opening_guard(parts, frames, features, anchors):
    """Compare a close pair before rounding the original placements or radii.

    Each item holds three intervals, an optional bar axis and a radius.
    Boxes have no radius. A ball expands in all three directions, a bar
    only transverse to its axis. A wall flag keeps the hollow side of a
    selected cylindrical or spherical support in the distance calculation.
    """
    with _occt_errors("contact_recheck_failed"):

        def rank(part):
            return {"cylinder": 1, "sphere": 2}.get(_kind(part), 0)

        reference = frames[0] if rank(parts[0]) <= rank(parts[1]) else frames[1]
        items = [_primitive(p, f, reference) for p, f in zip(parts, frames, strict=True)]
        walls = [False, False]
        if None not in items and len({x[1] for x in items if x[1] is not None}) < 2:
            gap = _distance(items, walls)
            return {"native_gap_mm": _up(gap) if gap >= 0 else -_up(-gap)}
        witness = 0
        for i in range(2):
            if items[i] is not None:
                continue
            carrier = _carrier(parts[i]._shape, features[i])
            item = _envelope(features[i], frames[i], reference, carrier)
            items[i] = item
            walls[i] = bool(item[2])
            if carrier and carrier[1] != "ball" and item[1] is None:
                witness = max(
                    witness,
                    _witness_distance(
                        carrier, frames[i], frames[1 - i], anchors[i], anchors[1 - i]
                    ),
                )

        if len({item[1] for item in items if item[1] is not None}) > 1:
            # Crossed bars have no common axial direction.
            delta = _subtract(frames[0].local(frames[1].point(anchors[1])), anchors[0])
            return {"witness_gap_mm": _up(_length_upper([abs(d) for d in delta]))}
        gap = _distance(items, [False, False])
        if any(walls):
            witness = max(witness, _distance(items, walls))
        elif gap > 0:
            for i in range(2):
                if frames[i] is reference and _kind(parts[1 - i]) == "sphere":
                    gap = _face_opening(items[1 - i], parts[i], features[i], gap)
        if max(gap, witness) > 0 and any(walls):
            alternative = _circle_to_edge(parts, frames, features, max(gap, witness))
            gap, witness = min(gap, alternative), min(witness, alternative)
        record = {"envelope_gap_mm": _up(gap)} if gap > 0 else {}
        if witness:
            record["witness_gap_mm"] = _up(witness)
        return record
