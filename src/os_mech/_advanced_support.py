"""Bound local regularity of a signed normal offset on each Bézier patch."""

import math
from itertools import pairwise

from OCP.GeomConvert import GeomConvert_BSplineSurfaceToBezierSurface

from .errors import KernelError


# Component ranges computed from Bernstein control hulls. Keep explicit
# slack in the positivity test and subdivide when intervals are too wide.
def _ranges(net):
    points = (p for row in net for p in row)
    return [(min(items), max(items)) for items in zip(*points, strict=True)]


def _mul(a, b):
    values = [x * y for x in a for y in b]
    return min(values), max(values)


def _sub(a, b):
    return a[0] - b[1], a[1] - b[0]


def _dot(a, b):
    products = [_mul(x, y) for x, y in zip(a, b, strict=True)]
    return tuple(map(sum, zip(*products, strict=True)))


def _cross(a, b):
    return [_sub(_mul(a[i], b[j]), _mul(a[j], b[i])) for i, j in ((1, 2), (2, 0), (0, 1))]


def _norm(v):
    return (
        math.hypot(*(max(0.0, a, -b) for a, b in v)),
        math.hypot(*(max(abs(a), abs(b)) for a, b in v)),
    )


def _diff(net):
    n = len(net) - 1
    if not n:
        return [[(0.0, 0.0, 0.0, 0.0)]]
    return [
        [tuple(n * (b - a) for a, b in zip(x, y, strict=True)) for x, y in zip(lo, hi, strict=True)]
        for lo, hi in pairwise(net)
    ]


def _transpose(net):
    return list(zip(*net, strict=True))


def _regular(patch, distance):
    # S=X/W with X translated to keep ranges independent of model origin.
    points = []
    homogeneous = []
    origin = patch.Pole(1, 1)
    for i in range(1, patch.NbUPoles() + 1):
        row, weighted = [], []
        for j in range(1, patch.NbVPoles() + 1):
            p = patch.Pole(i, j)
            delta = p.X() - origin.X(), p.Y() - origin.Y(), p.Z() - origin.Z()
            w = patch.Weight(i, j)
            row.append(delta)
            weighted.append((*(w * x for x in delta), w))
        points.append(row)
        homogeneous.append(weighted)
    s = _ranges(points)

    def derivative(net):
        x, y, z, w = _ranges(net)
        return [_sub(a, _mul(b, w)) for a, b in zip((x, y, z), s, strict=True)]

    u, v = _diff(homogeneous), _diff(_transpose(homogeneous))
    a, b = derivative(u), derivative(v)
    n = _cross(a, b)
    jac = _norm(n)
    if not jac[0] > 0:
        return False
    if distance == 0:
        return True

    # A=Xu-S Wu=W Su and likewise B. For N=A x B, tangential
    # terms drop from N·Sij, leaving N·(Xij-S Wij)/W. Require
    # I - distance*II positive definite, scaled by |N| W².
    factor = _mul((distance, distance), _ranges(homogeneous)[3])

    def curvature(net):
        return _mul(factor, _dot(n, derivative(net)))

    x = jac[0] * _norm(a)[0] ** 2 - curvature(_diff(u))[1]
    y = jac[0] * _norm(b)[0] ** 2 - curvature(_diff(v))[1]
    xy = _sub(_mul(jac, _dot(a, b)), curvature(_diff(_transpose(u))))
    return x > 0 and y > 0 and x * y > (1 + 1e-9) * max(map(abs, xy)) ** 2


def _check(patch, distance, depth):
    if _regular(patch, distance):
        return
    if depth >= 16:
        raise KernelError("invalid_offset", "Singular surface or insufficient focal clearance")
    for start, end in ((0.0, 0.5), (0.5, 1.0)):
        child = patch.Copy()
        if depth % 2:
            child.Segment(0.0, 1.0, start, end)
        else:
            child.Segment(start, end, 0.0, 1.0)
        _check(child, distance, depth + 1)


def check_support(surface, distance=0.0):
    """Reject unresolved chart singularities and local folds before native offset."""
    grid = GeomConvert_BSplineSurfaceToBezierSurface(surface)
    for i in range(1, grid.NbUPatches() + 1):
        for j in range(1, grid.NbVPatches() + 1):
            _check(grid.Patch(i, j), distance, 0)
