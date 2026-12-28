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


def _witness_distance(carrier, frame, opposite, point):
    """Check the original opposite anchor against the unrounded curved support."""
    support, kind = carrier
    delta = _subtract(frame.local(opposite.point(point)), _vector(support.Location()))
    norm = _dot(delta, delta)
    axial = 0
    if kind != "ball":
        axis = _vector(support.Axis().Direction())
        axial = _dot(delta, axis) ** 2 / _dot(axis, axis)
    radial, rounding = _root(norm - axial)
    # An anchor inside a bore is separated from its wall as well.
    radial = abs(radial - Fraction(support.Radius())) + rounding
    if kind == "disk":
        distance, rounding = _root(radial**2 + axial)
        return distance + rounding
    return radial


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


def opening_guard(parts, frames, features, anchors):
    """Recompute separation of aligned primitives or their enclosing volumes.

    Keep rational components until *after* subtracting the radii. A corner
    can miss a large roller by more than the limit even when the nearest
    points, their distance and both axial projections all round to the limit.
    """
    with _occt_errors("contact_recheck_failed"):
        # A ball requires no special orientation. Prefer a box's axes to
        # allow an arbitrary spin of the bar about its own central axis.
        def rank(part):
            return {"cylinder": 1, "sphere": 2}.get(_kind(part), 0)

        reference = frames[0] if rank(parts[0]) <= rank(parts[1]) else frames[1]
        items = [_primitive(p, f, reference) for p, f in zip(parts, frames, strict=True)]
        exact = None not in items and len({x[1] for x in items if x[1] is not None}) < 2
        witness = 0
        if not exact:
            curved = False
            for i in range(2):
                carrier = _carrier(parts[i]._shape, features[i])
                if items[i] is None:
                    items[i] = _envelope(features[i], frames[i], reference, carrier)
                if carrier:
                    curved = True
                    distance = _witness_distance(carrier, frames[i], frames[1 - i], anchors[1 - i])
                    witness = max(witness, distance)
            if not curved:
                delta = _subtract(frames[0].local(frames[1].point(anchors[1])), anchors[0])
                witness = _length_upper([abs(d) for d in delta])
        a, b = items
    components = [max(x - v, u - y) for (x, y), (u, v) in zip(a[0], b[0], strict=True)]
    axes = {item[1] for item in (a, b) if item[1] is not None}
    if len(axes) == 2:
        return {"witness_gap_mm": _up(witness)} if witness else {}
    if axes:
        axial = components.pop(axes.pop())
        radial = _length_upper(components) - sum(r for _, i, r in (a, b) if i is not None)
        components = [axial, radial]
    distance = _length_upper(components) if max(components) > 0 else max(components)
    gap = distance - sum(r for _, i, r in (a, b) if i is None)
    if exact:
        return {"native_gap_mm": _up(gap) if gap >= 0 else -_up(-gap)}
    record = {"envelope_gap_mm": _up(gap)} if gap > 0 else {}
    if witness:
        record["witness_gap_mm"] = _up(witness)
    return record
