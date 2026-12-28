"""Resolve neighbouring crossings without rounding their stations to a shared float."""

from __future__ import annotations

import math
from dataclasses import dataclass
from fractions import Fraction

from ._probe_bounds import stock_for
from ._probe_intervals import MIN_SPAN
from .engine import CONTACT_GUARD_MM
from .errors import KernelError


def _subtract(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b, strict=True))


def _point(a, d, t):
    return [float(x + v * t) for x, v in zip(a, d, strict=True)]


def _exact_root(value):
    root = Fraction(math.isqrt(value.numerator), math.isqrt(value.denominator))
    return root if root**2 == value else None


def _local(frame, point):
    delta = _subtract(point, map(Fraction, frame.origin))
    return tuple(_dot(delta, map(Fraction, axis)) for axis in (frame.x, frame.y, frame.z))


@dataclass
class _Boundary:
    t: Fraction
    error: float
    plane: tuple | None = None
    at_origin: bool = False


def _plane(frame, a, d, support):
    # Intersect the original line with the support of the actual crossed
    # face. Do not reconstruct a point by adding a long ray parameter.
    normal = tuple(map(Fraction, support["normal"]))
    point = tuple(map(Fraction, support["point"]))
    t = _dot(normal, _subtract(point, a)) / _dot(normal, d)
    boundary = _Boundary(t, 0)
    if normal.count(0) == 2:
        # A repeated rotated part may be placed exactly at the preceding
        # part's end face by Frame.compose(). Recognize that same declared
        # frame origin, without treating nearby coordinates as coincident.
        k = next(i for i, n in enumerate(normal) if n)
        axis = (frame.x, frame.y, frame.z)[k]
        if axis.count(0) < 2:
            anchor = [0.0, 0.0, 0.0]
            anchor[k] = float(point[k])
            placed = frame.point(anchor)
            if point[k] == 0 or placed != frame.origin:
                boundary.plane = (axis, placed)
            boundary.at_origin = point[k] == 0
    return boundary


def _round_face(a, d, support, estimate):
    """Recover an exact transverse sphere or cylinder root when representable."""
    delta = _subtract(a, map(Fraction, support["point"]))
    if support["type"] == "cylinder":
        axis = tuple(map(Fraction, support["axis"]))

        def radial(v):
            height = _dot(v, axis) / _dot(axis, axis)
            return _subtract(v, (x * height for x in axis))

        delta, d = radial(delta), radial(d)
    aa, ab = _dot(d, d), _dot(delta, d)
    bb = _dot(delta, delta) - Fraction(support["radius"]) ** 2
    discriminant = ab**2 - aa * bb
    if discriminant <= 0:
        raise ArithmeticError
    root = _exact_root(discriminant)
    if root is not None:
        # The native crossing still identifies the physical, trimmed branch.
        return _Boundary((-ab + (root if estimate * aa > -ab else -root)) / aa, 0)
    return None


def _recut(stock, frame, start, end, extend):
    """Reprobe only the finite stock slab, from its same end in either direction."""
    from ._section import probe

    a, b = _local(frame, start), _local(frame, end)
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
    error = 64 * math.ulp(max(1.0, *map(abs, (*p, *q, length))))

    def crossing(distance, support):
        if support["type"] == "plane":
            return _plane(frame, a, d, support)
        t = low + (high - low) * Fraction(distance) / Fraction(length)
        if support["type"] in ("sphere", "cylinder"):
            exact = _round_face(a, d, support, t)
            if exact is not None:
                return exact
        return _Boundary(t, error)

    result = []
    for i, span in enumerate(spans):
        left = crossing(span["start_mm"], supports[2 * i])
        right = crossing(span["end_mm"], supports[2 * i + 1])
        if low > high:
            left, right = right, left
        for boundary in (left, right):
            if boundary.error and min(abs(boundary.t), abs(1 - boundary.t)) * length <= (
                abs(high - low) * boundary.error
            ):
                raise ArithmeticError
        if left.t >= 1 or right.t <= 0:
            continue
        if left.t < 0:
            left = _Boundary(Fraction(0), 0)
        if right.t > 1:
            right = _Boundary(Fraction(1), 0)
        if left.t >= right.t:
            raise ArithmeticError
        result.append((left, right))
    if low > high:
        result.reverse()
    return result


def _resolve_neighbours(boundaries, length, unresolved):
    anchors = {p.plane: p.t for p, _, _ in boundaries if p.at_origin and p.plane is not None}
    for p, _, _ in boundaries:
        if p.plane in anchors:
            p.t = anchors[p.plane]
    # Each uncertain boundary must be separable from every opposite boundary,
    # including ties hidden by other layers at the same entry or exit.
    ordered = sorted(boundaries, key=lambda row: row[0].t)
    for sign, rows in ((1, ordered), (-1, reversed(ordered))):
        reach = {}
        for boundary, name, side in rows:
            station = sign * boundary.t * length
            error = Fraction(boundary.error)
            if error and 1 - side in reach and station - error <= reach[1 - side]:
                unresolved.add(name)
            reach[side] = max(reach.get(side, station), station + error)


def _refine(scene, frames, path, omissions):
    start = tuple(map(Fraction, path["events"][0]["start_mm"]))
    end = tuple(map(Fraction, path["events"][0]["end_mm"]))
    d = _subtract(end, start)
    length = _exact_root(_dot(d, d)) or Fraction(math.dist(start, end))
    unresolved, precise, boundaries = set(), {}, []
    for event in path["events"]:
        name = event["instance"]
        if event["status"] != "blocked" or (path["id"], event["segment"], name) in omissions:
            continue
        try:
            stock = stock_for(scene, event["part"])
            spans = _recut(stock, frames[name], start, end, "rechecked" in event)
            if len(spans) != len(event["intervals"]):
                raise ArithmeticError
            # Apply the same correspondence test used by _section._verify_clip
            # to the two cuts. It never joins neighbours or widens a limit.
            for (left, right), raw in zip(spans, event["intervals"], strict=True):
                if (right.t - left.t) * length <= MIN_SPAN:
                    raise ArithmeticError
                shifts = (
                    left.t * length - Fraction(raw["start_mm"]),
                    right.t * length - Fraction(raw["end_mm"]),
                )
                if max(map(abs, shifts)) > CONTACT_GUARD_MM:
                    raise ArithmeticError
            precise[name] = spans
            boundaries.extend(
                (p, name, i) for span in spans for i, p in enumerate(span) if 0 < p.t < 1
            )
        except (ArithmeticError, KernelError):
            unresolved.add(name)
    _resolve_neighbours(boundaries, length, unresolved)
    events = []
    for event in path["events"]:
        name = event["instance"]
        if name in unresolved:
            event = {**event, "status": "unknown", "reason": "station_precision"}
        elif name in precise:
            spans = [
                {
                    "start_mm": left.t * length,
                    "end_mm": right.t * length,
                    "entry_mm": _point(start, d, left.t),
                    "exit_mm": _point(start, d, right.t),
                }
                for left, right in precise[name]
            ]
            event = {**event, "intervals": spans}
        events.append(event)
    return {**path, "events": events, "length_mm": length}


def refine_paths(scene, probe, omissions):
    """Refine affirmative evidence separately, without changing a raw probe or filling gaps."""
    frames = scene.frames(probe["positions"])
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
