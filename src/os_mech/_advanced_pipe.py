"""Conservative normal-disk clearance checks on positive-weight Bézier spans."""

import math
from itertools import pairwise

from OCP.GeomConvert import GeomConvert_BSplineCurveToBezierCurve
from OCP.gp import gp_Vec

from .errors import KernelError


def _bounds(points, weights):
    # Let C=X/W in homogeneous coordinates, D=X'W-XW'. Normalize so W<=1.
    # Compute Bernstein coefficients of D by the Bernstein product rule.
    n = len(points) - 1
    chord = gp_Vec(points[0], points[-1])
    if chord.Magnitude() <= 1e-12:
        return math.inf, math.inf
    direction = chord.Normalized()
    largest = max(weights)
    w = [x / largest for x in weights]
    x = [gp_Vec(points[0], p).Multiplied(v) for p, v in zip(points, w, strict=True)]
    d = [gp_Vec() for _ in range(2 * n)]
    for i, (a, b) in enumerate(pairwise(x)):
        dx = b.Subtracted(a)
        dw = w[i + 1] - w[i]
        for j, v in enumerate(x):
            coefficient = n * math.comb(n - 1, i) * math.comb(n, j) / math.comb(2 * n - 1, i + j)
            term = dx.Multiplied(w[j]).Subtracted(v.Multiplied(dw))
            d[i + j].Add(term.Multiplied(coefficient))
    # Convex hull bounds for |D|, |D x D'|. Curvature is
    # W² |D x D'| / |D|³, total turning integrates |D x D'| / |D|².
    speed = min(v.Dot(direction) for v in d)
    if speed <= 1e-15:
        return math.inf, math.inf
    derivative = [b.Subtracted(a).Multiplied(2 * n - 1) for a, b in pairwise(d)]
    norm = max(a.Crossed(b).Magnitude() for a in d for b in derivative)
    return norm / speed**3, norm / speed**2


def _pieces(arc, radius, depth=0):
    points = [arc.Pole(i) for i in range(1, arc.NbPoles() + 1)]
    weights = [arc.Weight(i) for i in range(1, arc.NbPoles() + 1)]
    curvature, turn = _bounds(points, weights)
    if curvature * radius < 1 and turn <= math.pi / 5:
        box = [(min(row), max(row)) for row in zip(*(p.Coord() for p in points), strict=True)]
        yield box, turn
        return
    if depth >= 16:
        raise KernelError("invalid_path", "Could not establish local pipe curvature clearance")
    for start, end in ((0.0, 0.5), (0.5, 1.0)):
        segment = arc.Copy()
        segment.Segment(start, end)
        yield from _pieces(segment, radius, depth + 1)


def _distance(a, b):
    gaps = [max(0.0, c - y, x - d) for (x, y), (c, d) in zip(a, b, strict=True)]
    return math.hypot(*gaps)


def check_path(curve, radius):
    """Reject tubes that might fold locally or meet a distant part of the path."""
    arcs = GeomConvert_BSplineCurveToBezierCurve(curve)
    prior = []
    total = 0.0
    for i in range(1, arcs.NbArcs() + 1):
        for box, turn in _pieces(arcs.Arc(i), radius):
            # For total turning <= pi, project onto the tangent halfway
            # through that turn. On each side the centerline projection
            # exceeds r*sin(turn/2) by the strict curvature bound, whereas
            # an end disk projects at most that far. For larger turns use
            # the distance between convex-hull boxes instead.
            total += turn
            for other, start in prior:
                if total - start < math.pi:
                    break
                if _distance(box, other) <= 2 * radius:
                    raise KernelError("invalid_path", "Unable to separate returning tube sections")
            prior.append((box, total - turn))
