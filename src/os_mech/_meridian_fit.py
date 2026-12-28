"""Verify a nominal common sphere directly on two placed circular profiles."""

import math
from fractions import Fraction

from ._interval_precision import NOMINAL_RESIDUAL_MM
from .engine import CONTACT_GUARD_MM


def _sub(p, q):
    return p[0] - q[0], p[1] - q[1]


def _dot(p, q):
    return p[0] * q[0] + p[1] * q[1]


def _circle(p, mid, q):
    """Return the circle centre and the intersection of the endpoint tangents."""
    u, v = _sub(mid, p), _sub(q, p)
    if _dot(u, _sub(mid, q)) >= 0:
        return None  # The arc must be shorter than a semicircle.
    cross = 2 * (u[0] * v[1] - u[1] * v[0])
    if not cross:
        return None
    a, b = _dot(u, u), _dot(v, v)
    centre = (p[0] + (a * v[1] - b * u[1]) / cross, p[1] + (b * u[0] - a * v[0]) / cross)
    start, end = _sub(p, centre), _sub(q, centre)
    r2 = _dot(start, start)
    factor = r2 / (r2 + _dot(start, end))
    tangent = tuple(c + factor * (x + y) for c, x, y in zip(centre, start, end, strict=True))
    return centre, tangent


def _meridian(design, witness, dz):
    """Identify a unique minor arc at this occurrence's contact."""
    features = design.get("features", ())
    if len(features) != 1:
        return None
    feature = features[0]
    profile = feature.get("profile")
    if feature["op"] != "revolve" or "frame" in feature or not isinstance(profile, dict):
        return None
    r, z = math.hypot(*witness[:2]), float(witness[2])

    def point(p):
        return Fraction(p[0]), Fraction(p[1]) + dz

    matches = []
    start = profile["start"]
    for segment in profile["segments"]:
        arc = segment.get("arc")
        if arc:
            end = arc["to"]
            mid = arc["through"]
            # Retain only monotone meridians. A bound on the contour,
            # not this witness selection tolerance, establishes the fit.
            if all(
                min(x, y) <= m <= max(x, y)
                and min(x, y) - CONTACT_GUARD_MM <= value <= max(x, y) + CONTACT_GUARD_MM
                for x, m, y, value in zip(start, mid, end, (r, z), strict=True)
            ):
                matches.append(tuple(map(point, (start, mid, end))))
            start = end
        else:
            start = segment["line"]
    return matches[0] if len(matches) == 1 else None


def _fits(arc, z0, radius2, budget):
    circle = _circle(*arc)
    if circle is None:
        return False
    centre, tangent = circle
    # On a circle, squared distance to another centre minus a constant
    # is affine in (r,z). A minor arc lies in its endpoint tangent triangle.
    # Bound this affine function at all three vertices using exact rationals.
    origin = (0, z0)
    normal = _sub(centre, origin)
    first = _sub(arc[0], origin)
    base = _dot(first, first) - radius2
    for point in (arc[0], tangent, arc[-1]):
        residual = base + 2 * _dot(_sub(point, arc[0]), normal)
        if residual**2 > budget**2 * radius2:
            return False
    return True


def shared_meridian(scene, local, pair, witnesses):
    """Certify a common intended sphere despite independent short-arc reconstruction."""
    a, b = (local[k] for k in pair)
    dx, dy, dz = a.local(b.origin)
    if a.axes != b.axes or dx or dy:
        return False
    arcs = []
    for key, shift in zip(pair, (0, dz), strict=True):
        part = scene._parts[scene._nodes[key]["part"]]
        point = local[key].local(tuple(map(Fraction, witnesses[key])))
        arc = _meridian(part._design, point, shift)
        if arc is None:
            return False
        arcs.append(arc)
    if min(max(p[0] for p in arc) for arc in arcs) <= max(min(p[0] for p in arc) for arc in arcs):
        return False
    points = arcs[0] + arcs[1]
    lo, hi = (fn(points, key=lambda p: p[1]) for fn in (min, max))
    if hi[1] == lo[1]:
        return False
    z0 = (_dot(hi, hi) - _dot(lo, lo)) / (2 * (hi[1] - lo[1]))
    radius2 = lo[0] ** 2 + (lo[1] - z0) ** 2
    budget = Fraction(NOMINAL_RESIDUAL_MM) / 4
    return radius2 > 0 and all(_fits(arc, z0, radius2, budget) for arc in arcs)
