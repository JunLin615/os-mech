"""Clamped B-spline data, with full knot sequences and optional NURBS weights."""

import math
from bisect import bisect_right
from itertools import groupby, pairwise

from . import model


def _basis(obj: dict, path: str, params: dict, count: int, prefix: str = "") -> dict:
    dk, kk = f"{prefix}degree", f"{prefix}knots"
    degree = model._number(obj[dk], f"{path}.{dk}", params, True)
    if not degree.is_integer() or degree > 25 or degree >= count:
        raise model.ModelError(
            "invalid_degree", f"{path}.{dk}", "Expected an integer 1..25 below the pole count"
        )
    d = int(degree)
    spans = count - d
    if kk not in obj:
        knots = [0.0] * d + [i / spans for i in range(spans + 1)] + [1.0] * d
    else:
        loc = f"{path}.{kk}"
        knots = model._vector(obj[kk], loc, params, count + d + 1)
        groups = [(k, len(list(g))) for k, g in groupby(knots)]
        if (
            len(groups) < 2
            or groups[0][1] != d + 1
            or groups[-1][1] != d + 1
            or any(n > d for _, n in groups[1:-1])
        ):
            raise model.ModelError(
                "invalid_knots",
                loc,
                "Clamp both ends d+1 times, repeat interior knots at most d times",
            )
        span = knots[-1] - knots[0]
        if not math.isfinite(span) or any(
            b - a <= max(1e-12 * span, math.ulp(max(abs(a), abs(b))))
            for (a, _), (b, _) in pairwise(groups)
        ):
            raise model.ModelError(
                "invalid_knots", loc, "Expected increasing, separated knot values"
            )
    return {dk: d, kk: knots}


def _points(value, path, params, dim):
    return [
        model._vector(row, f"{path}[{i}]", params, dim)
        for i, row in enumerate(model._array(value, path))
    ]


def _weights(value, path, params, count):
    values = model._vector(value, path, params, count, True)
    for i, w in enumerate(values):
        if not 1e-9 <= w <= 1e9:
            raise model.ModelError(
                "invalid_weight", f"{path}[{i}]", "Rescale weights into 1e-9..1e9"
            )
    return values


def resolve_curve(value: object, path: str, params: dict, dim: int | None = None) -> dict:
    """Resolve a 2D profile segment or a 3D rail."""
    obj = model._object(value, path)
    model._fields(obj, path, ("degree", "poles"), ("knots", "weights"))
    if dim is None:
        first = model._array(obj["poles"], f"{path}.poles")[0]
        dim = len(model._array(first, f"{path}.poles[0]"))
        if dim not in (2, 3):
            raise model.ModelError("invalid_type", f"{path}.poles[0]", "Expected a 2D or 3D pole")
    pts = _points(obj["poles"], f"{path}.poles", params, dim)
    basis = _basis(obj, path, params, len(pts))
    weights = _weights(obj.get("weights", [1.0] * len(pts)), f"{path}.weights", params, len(pts))
    return {**basis, "poles": pts, "weights": weights}


def resolve_surface(value: object, path: str, params: dict) -> dict:
    """Resolve a tensor-product net indexed by [u][v]."""
    obj = model._object(value, path)
    model._fields(obj, path, ("u_degree", "v_degree", "poles"), ("u_knots", "v_knots", "weights"))
    poles = []
    for i, row in enumerate(model._array(obj["poles"], f"{path}.poles")):
        loc = f"{path}.poles[{i}]"
        points = _points(row, loc, params, 3)
        if poles and len(points) != len(poles[0]):
            raise model.ModelError("invalid_net", loc, "Expected a rectangular pole net")
        poles.append(points)
    nu, nv = len(poles), len(poles[0])
    u = _basis(obj, path, params, nu, "u_")
    v = _basis(obj, path, params, nv, "v_")
    if "weights" in obj:
        rows = model._array(obj["weights"], f"{path}.weights")
        if len(rows) != nu:
            raise model.ModelError("invalid_net", f"{path}.weights", "Expected a weight per pole")
        weights = [_weights(row, f"{path}.weights[{i}]", params, nv) for i, row in enumerate(rows)]
    else:
        weights = [[1.0] * nv for _ in range(nu)]
    return {**u, **v, "poles": poles, "weights": weights}


def _parameter(value, path, params, knots):
    x = model._number(value, path, params)
    if not knots[0] <= x <= knots[-1]:
        raise model.ModelError("outside_domain", path, "Parameter outside the knot interval")
    return x


def _loop(value, path, params, surface):
    if type(value) is dict:
        obj = model._object(value, path)
        model._fields(obj, path, ("center", "radius"))
        center = model._vector(obj["center"], f"{path}.center", params, 2)
        radius = model._number(obj["radius"], f"{path}.radius", params, True)
        for c, key in zip(center, ("u_knots", "v_knots"), strict=True):
            knots = surface[key]
            if c - radius < knots[0] or c + radius > knots[-1]:
                raise model.ModelError("outside_domain", path, "Circle leaves the knot domain")
        return {"center": center, "radius": radius}
    points = model._profile(value, path, params, False)
    for i, point in enumerate(points):
        for j, key in enumerate(("u_knots", "v_knots")):
            _parameter(point[j], f"{path}[{i}][{j}]", {}, surface[key])
    return points


def resolve_trim(value, path, params, surface):
    """Circular or polygonal loops in the original UV domain."""
    if type(value) is not dict or "outer" not in value:
        return _loop(value, path, params, surface)
    obj = model._object(value, path)
    model._fields(obj, path, ("outer", "holes"))
    return {
        "outer": _loop(obj["outer"], f"{path}.outer", params, surface),
        "holes": [
            _loop(h, f"{path}.holes[{i}]", params, surface)
            for i, h in enumerate(model._array(obj["holes"], f"{path}.holes"))
        ],
    }


def _de_boor(poles, degree, knots, t):
    # Only the d+1 active poles enter the recursion. Work in homogeneous
    # coordinates until the very last evaluation, including for a surface.
    last = min(len(poles) - 1, bisect_right(knots, t) - 1)
    work = poles[last - degree : last + 1]
    for r in range(1, degree + 1):
        for j in range(degree, r - 1, -1):
            i = last - degree + j
            a = (t - knots[i]) / (knots[i + degree - r + 1] - knots[i])
            work[j] = [(1 - a) * x + a * y for x, y in zip(work[j - 1], work[j], strict=True)]
    return work[-1]


def _homogeneous(poles, weights):
    return [[*(w * x for x in p), w] for p, w in zip(poles, weights, strict=True)]


def _point(h):
    return [model._literal(x / h[-1], "point") for x in h[:-1]]


def curve_point(curve: dict, t: float, params: dict | None = None) -> list[float]:
    """Evaluate a 2D or 3D curve in its knot domain without loading the kernel."""
    params = model._object({} if params is None else params, "params")
    c = resolve_curve(curve, "curve", params)
    value = _parameter(t, "t", params, c["knots"])
    return _point(_de_boor(_homogeneous(c["poles"], c["weights"]), c["degree"], c["knots"], value))


def surface_point(surface: dict, u: float, v: float, params: dict | None = None) -> list[float]:
    """Evaluate an untrimmed 3D surface at the original (u, v) parameters."""
    params = model._object({} if params is None else params, "params")
    s = resolve_surface(surface, "surface", params)
    u = _parameter(u, "u", params, s["u_knots"])
    v = _parameter(v, "v", params, s["v_knots"])
    rows = [
        _de_boor(_homogeneous(row, weights), s["v_degree"], s["v_knots"], v)
        for row, weights in zip(s["poles"], s["weights"], strict=True)
    ]
    return _point(_de_boor(rows, s["u_degree"], s["u_knots"], u))
