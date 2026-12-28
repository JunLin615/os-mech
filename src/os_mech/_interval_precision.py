"""Resolve neighbouring crossings without rounding their stations to a shared float."""

from __future__ import annotations

import math
from dataclasses import dataclass
from fractions import Fraction
from itertools import groupby

from ._probe_bounds import stock_for
from ._probe_intervals import MIN_SPAN
from .engine import CONTACT_GUARD_MM
from .errors import KernelError
from .frames import Frame, _cross

# Maximum representation residual at a nominal join, in mm along the ray.
NOMINAL_RESIDUAL_MM = 1e-12


def _subtract(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b, strict=True))


def _point(a, d, t):
    return [float(x + v * t) for x, v in zip(a, d, strict=True)]


def _exact_root(value):
    root = Fraction(math.isqrt(value.numerator), math.isqrt(value.denominator))
    return root if root**2 == value else None


def _root(value):
    """Return a rational midpoint and a certified absolute error for a square root."""
    root = _exact_root(value)
    if root is not None:
        return root, Fraction(0)
    # sqrt(n/d) * 2**bits lies between k and k+1. Keep at least 192
    # significant bits even for a short chord on a very long segment.
    n, d = value.as_integer_ratio()
    bits = max(0, 192 + (d.bit_length() - n.bit_length()) // 2)
    k = math.isqrt((n << (2 * bits)) // d)
    error = Fraction(1, 2 << bits)
    return (2 * k + 1) * error, error


@dataclass
class _ProbeFrame:
    base: Frame
    origin: tuple
    axes: tuple
    inverse: tuple
    standalone: str | None

    def local(self, point):
        delta = _subtract(point, self.origin)
        return tuple(_dot(delta, row) for row in self.inverse)

    def direction(self, vector):
        return _rotate(self.axes, vector)

    def point(self, vector):
        return _add(self.origin, self.direction(vector))

    def relative(self, other, anchor, other_anchor):
        """Map between rebased parts, keeping both local offsets until conversion."""
        origin = _subtract(self.local(other.point(other_anchor)), anchor)
        axes = tuple(tuple(_dot(row, v) for row in self.inverse) for v in other.axes)
        frame = Frame(
            tuple(map(float, origin)), tuple(map(float, axes[0])), tuple(map(float, axes[2]))
        )
        offset = math.hypot(*_subtract(origin, map(Fraction, frame.origin)))
        rotation = math.hypot(
            *(v for a, b in zip(axes, _axes(frame), strict=True) for v in _subtract(a, b))
        )
        return frame, offset, rotation


def _add(a, b):
    return tuple(x + y for x, y in zip(a, b, strict=True))


def _axes(frame):
    return tuple(tuple(map(Fraction, v)) for v in (frame.x, frame.y, frame.z))


def _rotate(axes, vector):
    return tuple(_dot(row, vector) for row in zip(*axes, strict=True))


def _probe_frame(scene, world, pose, name, parent):
    """Compose the declared offsets without losing them in a distant world frame."""
    local = scene._local[name]
    origin, axes = tuple(map(Fraction, local.origin)), _axes(local)
    joint = scene._joints.get(name)
    if joint and joint["type"] == "prismatic":
        shift = (Fraction(d) * Fraction(pose[name]) for d in joint["axis"])
        origin = _add(origin, shift)
    elif joint:
        pivot = tuple(map(Fraction, joint["pivot"]))
        turn = _axes(Frame.axis_angle(joint["axis"], pose[name]))
        origin = _add(pivot, _rotate(turn, _subtract(origin, pivot)))
        axes = tuple(_rotate(turn, v) for v in axes)
    if parent:
        origin = parent.point(origin)
        axes = tuple(parent.direction(v) for v in axes)

    # Even unit vectors stored in binary64 are not perfectly orthogonal.
    # Use the reciprocal basis so a point mapped out and back is unchanged.
    x, y, z = axes
    rows = (_cross(y, z), _cross(z, x), _cross(x, y))
    determinant = _dot(x, rows[0])
    inverse = tuple(tuple(v / determinant for v in row) for row in rows)
    part = scene._nodes[name]["part"] if parent is None and not joint else None
    return _ProbeFrame(world[name], origin, axes, inverse, part)


def probe_frames(scene, world, pose, names):
    """Share each ancestor's transform across all probes in a query."""
    result = {}
    for name in names:
        chain = []
        while name is not None and name not in result:
            chain.append(name)
            name = scene._nodes[name].get("parent")
        parent = result.get(name)
        for key in reversed(chain):
            parent = result[key] = _probe_frame(scene, world, pose, key, parent)
    return result


@dataclass
class _Boundary:
    t: Fraction
    error: Fraction = Fraction(0)
    plane: tuple | None = None
    at_origin: bool = False
    radial: tuple | None = None

    def station(self, length, length_error):
        # Keep the shared length error signed so it cancels in differences.
        # On an oblique diameter the half-chord in mm can be exact even
        # though both the segment length and the root parameter are irrational.
        if self.radial:
            center, error = self.radial
            return self.t * length, (center * length_error, error)
        return self.t * length, (self.t * length_error, self.error * (length + length_error))


def _plane(frame, a, d, support):
    # Intersect the original line with the support of the actual crossed
    # face. Do not reconstruct a point by adding a long ray parameter.
    normal = tuple(map(Fraction, support["normal"]))
    point = tuple(map(Fraction, support["point"]))
    t = _dot(normal, _subtract(point, a)) / _dot(normal, d)
    boundary = _Boundary(t)
    if frame.standalone is not None and normal.count(0) == 2:
        # A repeated rotated part may be placed exactly at the preceding
        # part's end face by Frame.compose(). Recognize that same declared
        # frame origin, without treating nearby coordinates as coincident.
        k = next(i for i, n in enumerate(normal) if n)
        axis = (frame.base.x, frame.base.y, frame.base.z)[k]
        if axis.count(0) < 2:
            anchor = [0.0, 0.0, 0.0]
            anchor[k] = float(point[k])
            placed = frame.base.point(anchor)
            if point[k] == 0 or placed != frame.base.origin:
                boundary.plane = (frame.standalone, frame.base.x, frame.base.z, k, placed)
            boundary.at_origin = point[k] == 0
    return boundary


def _quadratic(aa, ab, bb, estimate, world_length):
    """Solve aa*t² + 2*ab*t + bb = 0 on the branch identified by the trimmed hit."""
    if not aa:
        # A line parallel to a generator of a cone has at most one isolated hit.
        return _Boundary(-bb / (2 * ab))
    discriminant = ab**2 - aa * bb
    if discriminant <= 0:
        raise ArithmeticError
    center = -ab / aa
    if estimate == center:
        raise ArithmeticError
    # The native crossing identifies the trimmed branch, never the root's
    # magnitude. A shallow crossing amplifies even a tiny radial error.
    sign = 1 if estimate > center else -1
    squared = discriminant / aa**2
    exact = _exact_root(squared)
    if exact is not None:
        return _Boundary(center + sign * exact)
    # Use a single midpoint for the station and its parameter. Independently
    # rounded roots could otherwise order two very close crossings differently.
    length_squared, length, length_error = world_length
    distance, error = _root(squared * length_squared)
    offset = distance / length
    t_error = (error + offset * length_error) / (length - length_error)
    return _Boundary(center + sign * offset, t_error, radial=(center, error))


def _cone_slope(angle, axis_squared):
    """Enclose the slope across the neighbouring representable semi-angles."""
    lo, hi = math.nextafter(angle, -math.inf), math.nextafter(angle, math.inf)
    if not -math.pi / 2 < lo < hi < math.pi / 2:
        raise ArithmeticError
    tangent = Fraction(math.tan(angle))
    low = Fraction(math.nextafter(math.tan(lo), -math.inf))
    high = Fraction(math.nextafter(math.tan(hi), math.inf))
    norm, error = _root(axis_squared)
    spread = max(tangent - low, high - tangent)
    return norm * tangent, (norm + error) * spread + error * abs(tangent)


def _round_face(a, d, support, estimate, world_length):
    """Intersect the original line with the native sphere, cylinder or cone."""
    delta = _subtract(a, map(Fraction, support["point"]))
    radius, rate = Fraction(support["radius"]), 0
    if support["type"] != "sphere":
        axis = tuple(map(Fraction, support["axis"]))
        norm2 = _dot(axis, axis)

        def radial(v):
            height = _dot(v, axis) / norm2
            return _subtract(v, (x * height for x in axis)), height

        (delta, height), (d, rise) = radial(delta), radial(d)
        if support["type"] == "cone":
            slope, spread = _cone_slope(support["angle"], norm2)
            radius += height * slope
            rate = rise * slope
            # A transverse section is a circle. Use its native precision for
            # the reported radius and retain the rounding in the enclosure.
            rounding = 0
            if not rise:
                rounded = Fraction(float(radius))
                rounding = abs(rounded - radius)
                radius = rounded
    aa, ab = _dot(d, d) - rate**2, _dot(delta, d) - radius * rate
    bb = _dot(delta, delta) - radius**2
    root = _quadratic(aa, ab, bb, estimate, world_length)
    if support["type"] != "cone":
        return root

    # Near tangency a tiny slope change can move the root by many station
    # ulps. Verify opposite signs for every slope in the enclosure. A first
    # derivative only chooses a trial bracket, never certifies it.
    def residual(t):
        value = (aa * t + 2 * ab) * t + bb
        dr = rounding + abs(height + rise * t) * spread
        return value, dr * (2 * abs(radius + rate * t) + dr)

    value, error = residual(root.t)
    if not error and (not rise or not value):
        return root
    derivative = 2 * (aa * root.t + ab)
    width = 2 * (abs(value) + error) / abs(derivative) + root.error
    for sign in (-1, 1):
        value, error = residual(root.t + sign * width)
        if sign * (1 if derivative > 0 else -1) * value <= error:
            raise ArithmeticError
    return _Boundary(root.t, width)


def _recut(stock, frame, start, end, extend, world_length):
    """Reprobe only the finite stock slab, from its same end in either direction."""
    from ._section import probe, verify_bracket

    a, b = frame.local(start), frame.local(end)
    d = _subtract(b, a)
    k = max(range(3), key=lambda i: abs(d[i]))
    low, high = ((Fraction(x) - a[k]) / d[k] for x in (stock.low[k] - 1, stock.high[k] + 1))
    if not extend:
        low, high = (min(Fraction(1), max(Fraction(0), x)) for x in (low, high))
    p, q = _point(a, d, low), _point(a, d, high)
    length = math.dist(p, q)
    if not length:
        raise ArithmeticError
    supports = []
    spans = probe(stock.part._shape, p, q, length, supports=supports)
    scale = abs(high - low) / Fraction(length)

    def crossing(distance, support, entering):
        if support["type"] == "plane":
            return _plane(frame, a, d, support)
        t = low + (high - low) * Fraction(distance) / Fraction(length)
        if support["type"] in ("sphere", "cylinder", "cone"):
            boundary = _round_face(a, d, support, t, world_length)
            # Compare before clipping: an incorrect root beyond the finite
            # endpoint must not disappear behind a matching clipped limit.
            if abs(boundary.t - t) + boundary.error > scale * Fraction(CONTACT_GUARD_MM):
                raise ArithmeticError
            return boundary
        # For other supports the native parameter alone gives no error
        # bound. Check both sides on the original line, then propagate the
        # entire bracket through clipping, topology and acceptance limits.
        error = scale * Fraction(CONTACT_GUARD_MM) / 2
        step = error if entering == (low < high) else -error
        verify_bracket(
            stock.part._shape, _point(a, d, t - step), _point(a, d, t + step), support["tolerance"]
        )
        return _Boundary(t, error)

    result = []
    for i, span in enumerate(spans):
        left = crossing(span["start_mm"], supports[2 * i], True)
        right = crossing(span["end_mm"], supports[2 * i + 1], False)
        if low > high:
            left, right = right, left
        for boundary in (left, right):
            if boundary.error and min(abs(boundary.t), abs(1 - boundary.t)) <= boundary.error:
                raise ArithmeticError
        if left.t >= 1 or right.t <= 0:
            continue
        if left.t < 0:
            left = _Boundary(Fraction(0))
        if right.t > 1:
            right = _Boundary(Fraction(1))
        if left.t >= right.t:
            raise ArithmeticError
        result.append((left, right))
    if low > high:
        result.reverse()
    return result


def _resolve_neighbours(boundaries, start, d, unresolved, length_upper):
    anchors = {p.plane: p.t for p, _, _ in boundaries if p.at_origin and p.plane is not None}
    for p, _, _ in boundaries:
        if p.plane not in anchors:
            continue
        # A repeated part can be placed by a separately composed frame.
        # Matching rounded anchors alone cannot establish a join, especially
        # when a grazing line amplifies a tiny normal displacement.
        anchor = anchors[p.plane]
        if p.t == anchor or abs(p.t - anchor) * length_upper > NOMINAL_RESIDUAL_MM:
            continue
        # Do not infer a join when even the stored anchor is coarser than
        # the nominal residual. A separate world placement has no local link.
        if max(map(math.ulp, p.plane[-1])) <= NOMINAL_RESIDUAL_MM:
            p.t = anchor
    # Check all neighbours, including two entries competing for the first
    # station of a union. Equal entries with the same enclosure can share it.
    ordered = sorted(boundaries, key=lambda row: row[0].t)
    for sign, rows in ((1, ordered), (-1, reversed(ordered))):
        reach = None
        witnesses = set()
        for t, tied in groupby(rows, key=lambda row: row[0].t):
            group = list(tied)
            distinct = len({(side, p.error, p.radial) for p, _, side in group}) > 1
            station = sign * t
            for boundary, name, side in group:
                error = boundary.error
                if error and (distinct or (reach is not None and station - error <= reach)):
                    unresolved.add(name)
                if boundary.radial:
                    # Keep a nominal join between two independently rounded
                    # curved faces unresolved when their world witnesses coincide.
                    point = tuple(_point(start, d, boundary.t))
                    if (point, 1 - side) in witnesses:
                        unresolved.add(name)
                    witnesses.add((point, side))
            upper = station + max(p.error for p, _, _ in group)
            reach = upper if reach is None else max(reach, upper)


def _refine(scene, frames, path, omissions):
    start = tuple(map(Fraction, path["events"][0]["start_mm"]))
    end = tuple(map(Fraction, path["events"][0]["end_mm"]))
    d = _subtract(end, start)
    length_squared = _dot(d, d)
    length, length_error = _root(length_squared)
    world_length = length_squared, length, length_error
    unresolved, precise, boundaries = set(), {}, []
    for event in path["events"]:
        name = event["instance"]
        if event["status"] != "blocked" or (path["id"], event["segment"], name) in omissions:
            continue
        try:
            stock = stock_for(scene, event["part"])
            spans = _recut(stock, frames[name], start, end, "rechecked" in event, world_length)
            if len(spans) != len(event["intervals"]):
                raise ArithmeticError
            # Apply the same correspondence test used by _section._verify_clip
            # to the two cuts. It never joins neighbours or widens a limit.
            for (left, right), raw in zip(spans, event["intervals"], strict=True):
                width = right.t - left.t - left.error - right.error
                if width * (length - length_error) <= MIN_SPAN:
                    raise ArithmeticError
                for p, key in ((left, "start_mm"), (right, "end_mm")):
                    value, (drift, error) = p.station(length, length_error)
                    # Include any subsequent repeated-part alignment in
                    # the correspondence check against the raw measurement.
                    allowance = NOMINAL_RESIDUAL_MM if p.plane and not p.at_origin else 0
                    if (
                        abs(value - Fraction(raw[key])) + abs(drift) + error
                        > CONTACT_GUARD_MM - allowance
                    ):
                        raise ArithmeticError
            precise[name] = spans
            boundaries.extend(
                (p, name, i) for span in spans for i, p in enumerate(span) if 0 < p.t < 1
            )
        except (ArithmeticError, KernelError):
            unresolved.add(name)
    _resolve_neighbours(boundaries, start, d, unresolved, length + length_error)
    errors = {}

    def station(boundary):
        value, uncertainty = boundary.station(length, length_error)
        if any(uncertainty):
            if value in errors and errors[value] != uncertainty:
                # Different supports at the same station may have different
                # error sources. Retain an enclosure valid for either one.
                uncertainty = (0, max(abs(d) + e for d, e in (errors[value], uncertainty)))
            errors[value] = uncertainty
        return value

    events = []
    for event in path["events"]:
        name = event["instance"]
        if name in unresolved:
            event = {**event, "status": "unknown", "reason": "station_precision"}
        elif name in precise:
            spans = [
                {
                    "start_mm": station(left),
                    "end_mm": station(right),
                    "entry_mm": _point(start, d, left.t),
                    "exit_mm": _point(start, d, right.t),
                }
                for left, right in precise[name]
            ]
            event = {**event, "intervals": spans}
        events.append(event)
    return {**path, "events": events, "length_mm": length, "errors": errors}


def refine_paths(scene, probe, omissions):
    """Refine affirmative evidence separately, without changing a raw probe or filling gaps."""
    pose = probe["positions"]
    world = scene.frames(pose)
    names = {
        e["instance"] for path in probe["paths"] for e in path["events"] if e["status"] == "blocked"
    }
    frames = probe_frames(scene, world, pose, names)
    return {
        path["id"]: _refine(scene, frames, path, omissions)
        for path in probe["paths"]
        if path["status"] == "blocked"
    }


def public_numbers(value):
    """Round only after all topology, differences and acceptance bounds have been evaluated."""
    if isinstance(value, Fraction):
        return float(value)
    if isinstance(value, dict):
        return {k: public_numbers(v) for k, v in value.items()}
    if isinstance(value, list):
        return [public_numbers(v) for v in value]
    return value
