"""Planar constraint signatures and residuals on points, lines and circles."""

import math
from dataclasses import dataclass

from . import _solve, model
from . import _solve_diff as diff
from .constraints import Constraint

_Point = tuple[float, float]


def _delta(a: _Point, b: _Point) -> _Point:
    return b[0] - a[0], b[1] - a[1]


def _midpoint(a: _Point, b: _Point) -> _Point:
    return a[0] / 2 + b[0] / 2, a[1] / 2 + b[1] / 2


def _cross(a: _Point, b: _Point) -> float:
    return a[0] * b[1] - a[1] * b[0]


def _dot(a: _Point, b: _Point) -> float:
    return a[0] * b[0] + a[1] * b[1]


@dataclass(slots=True)
class Geometry:
    points: dict[str, _Point]
    lines: dict[str, tuple[str, str]]
    centers: dict[str, str]
    radii: dict[str, float]

    def center(self, name: str) -> _Point:
        return self.points[self.centers[name]]

    def endpoints(self, name: str) -> tuple[_Point, _Point]:
        a, b = self.lines[name]
        return self.points[a], self.points[b]

    def direction(self, name: str) -> _Point:
        x, y = _delta(*self.endpoints(name))
        length = diff.hypot(x, y)
        if diff.real(length) <= 1e-12 or not math.isfinite(diff.real(length)):
            raise _solve.Undefined("degenerate_line")
        return x / length, y / length

    def offset(self, point: _Point, line: str) -> float:
        return _cross(self.direction(line), _delta(self.endpoints(line)[0], point))


# Each letter identifies one reference type in the declared order.
_SIGNATURES = {
    "fixed": ("p",),
    "x": ("p",),
    "y": ("p",),
    "coincident": ("pp",),
    "horizontal": ("l", "pp"),
    "vertical": ("l", "pp"),
    "distance": ("pp", "pl"),
    "distance_x": ("pp",),
    "distance_y": ("pp",),
    "length": ("l",),
    "midpoint": ("pl",),
    "point_on_line": ("pl",),
    "point_on_circle": ("pc",),
    "distance_to_line": ("pl",),
    "parallel": ("ll",),
    "perpendicular": ("ll",),
    "angle": ("l", "ll"),
    "collinear": ("ll",),
    "equal": ("ll", "cc"),
    "concentric": ("cc",),
    "radius": ("c",),
    "diameter": ("c",),
    "tangent": ("lc", "cl", "cc"),
    "symmetric": ("ppl",),
}
_DIMENSIONS = {
    "x",
    "y",
    "distance",
    "distance_x",
    "distance_y",
    "length",
    "distance_to_line",
    "angle",
    "radius",
    "diameter",
}
_MM = ("mm",)
_PAIR = ("mm", "mm")


def _signature(obj: dict, path: str, initial: Geometry) -> str:
    kind, refs = obj["kind"], obj["refs"]
    if kind not in _SIGNATURES:
        raise model.ModelError(
            "unsupported_constraint", f"{path}.kind", "Unknown sketch constraint"
        )
    allowed = _SIGNATURES[kind]
    if all(len(refs) != len(sig) for sig in allowed):
        raise model.ModelError("invalid_arity", f"{path}.refs", f"Wrong reference count for {kind}")
    signature = ""
    for i, raw in enumerate(refs):
        location = f"{path}.refs[{i}]"
        name = model._name(raw, location)
        if name in initial.points:
            signature += "p"
        elif name in initial.lines:
            signature += "l"
        elif name in initial.centers:
            signature += "c"
        else:
            raise model.ModelError("unknown_entity", location, f"No sketch entity named {name!r}")
        if not any(s.startswith(signature) and len(refs) == len(s) for s in allowed):
            raise model.ModelError("invalid_reference", location, f"Wrong entity type for {kind}")
    return signature


def compile_constraint(obj: dict, path: str, params: dict, initial: Geometry) -> Constraint:
    signature = _signature(obj, path, initial)
    kind, refs = obj["kind"], list(obj["refs"])
    data = {"id": obj["id"], "kind": kind, "refs": refs}
    required, optional = ("id", "kind", "refs"), ()
    if kind in _DIMENSIONS:
        required += ("value",)
    elif kind == "fixed":
        optional = ("value",)
    elif kind == "tangent":
        optional = ("mode",) if signature == "cc" else ("side",)
    model._fields(obj, path, required, optional)
    value = 0.0
    if kind in _DIMENSIONS:
        value = model._number(
            obj["value"], f"{path}.value", params, positive=kind in ("length", "radius", "diameter")
        )
        if kind == "distance" and value < 0:
            raise model.ModelError(
                "invalid_number", f"{path}.value", "Expected a nonnegative distance"
            )
        data["value"] = value

    a = refs[0]
    if len(refs) >= 2:
        b = refs[1]
    if kind == "fixed":
        target = model._vector(obj.get("value", initial.points[a]), f"{path}.value", params, 2)
        data["value"] = target
        return Constraint(data, _PAIR, lambda g: _delta(target, g.points[a]))
    if kind in ("x", "y"):
        axis = 0 if kind == "x" else 1
        return Constraint(data, _MM, lambda g: (g.points[a][axis] - value,))
    if kind == "coincident" or (kind == "distance" and signature == "pp" and value == 0):
        return Constraint(data, _PAIR, lambda g: _delta(g.points[a], g.points[b]))
    if kind in ("horizontal", "vertical", "distance_x", "distance_y"):
        if signature == "l":
            a, b = initial.lines[a]
        axis = 0 if kind in ("vertical", "distance_x") else 1
        return Constraint(data, _MM, lambda g: (g.points[b][axis] - g.points[a][axis] - value,))
    if kind == "length":
        return Constraint(data, _MM, lambda g: (diff.dist(*g.endpoints(a)) - value,))
    if kind == "distance" and signature == "pp":
        return Constraint(data, _MM, lambda g: (diff.dist(g.points[a], g.points[b]) - value,))
    if kind == "distance" and value:
        return Constraint(data, _MM, lambda g: (abs(g.offset(g.points[a], b)) - value,))
    if kind in ("distance", "point_on_line", "distance_to_line"):
        return Constraint(data, _MM, lambda g: (g.offset(g.points[a], b) - value,))
    if kind == "midpoint":
        return Constraint(data, _PAIR, lambda g: _delta(_midpoint(*g.endpoints(b)), g.points[a]))
    if kind == "point_on_circle":
        return Constraint(data, _MM, lambda g: (diff.dist(g.points[a], g.center(b)) - g.radii[b],))
    if kind in ("parallel", "perpendicular", "angle"):
        target = 90.0 if kind == "perpendicular" else math.remainder(value, 360)
        period = 360.0 if kind == "angle" else 180.0

        def angle(g):
            u, v = (
                ((1, 0), g.direction(a)) if signature == "l" else (g.direction(a), g.direction(b))
            )
            degrees = diff.degrees(_cross(u, v), _dot(u, v))
            return (diff.remainder(degrees - target, period),)

        return Constraint(data, ("deg",), angle, period)
    if kind == "collinear":
        return Constraint(data, _PAIR, lambda g: tuple(g.offset(p, a) for p in g.endpoints(b)))
    if kind == "equal" and signature == "ll":
        return Constraint(
            data, _MM, lambda g: (diff.dist(*g.endpoints(a)) - diff.dist(*g.endpoints(b)),)
        )
    if kind == "equal":
        return Constraint(data, _MM, lambda g: (g.radii[a] - g.radii[b],))
    if kind == "concentric":
        return Constraint(data, _PAIR, lambda g: _delta(g.center(a), g.center(b)))
    if kind in ("radius", "diameter"):
        factor = 2 if kind == "diameter" else 1
        return Constraint(data, _MM, lambda g: (factor * g.radii[a] - value,))
    if kind == "tangent" and signature == "cc":
        mode = obj.get("mode", "external")
        if type(mode) is not str or mode not in ("internal", "external"):
            raise model.ModelError("invalid_mode", f"{path}.mode", "Expected internal or external")
        data["mode"] = mode
        sign = 1 if mode == "internal" else -1

        def circles(g):
            return (diff.dist(g.center(a), g.center(b)) + sign * g.radii[a] - g.radii[b],)

        return Constraint(data, _MM, circles)
    if kind == "tangent":
        line, circle = (a, b) if signature == "lc" else (b, a)
        side = obj.get("side", "either")
        if type(side) is not str or side not in ("left", "right", "either"):
            raise model.ModelError("invalid_side", f"{path}.side", "Expected left, right or either")
        data["side"] = side

        def tangent(g):
            d = g.offset(g.center(circle), line)
            offset = abs(d) if side == "either" else d if side == "left" else -d
            return (offset - g.radii[circle],)

        return Constraint(data, _MM, tangent)
    if kind == "symmetric":
        axis = refs[2]

        def symmetric(g):
            p, q = g.points[a], g.points[b]
            return g.offset(_midpoint(p, q), axis), _dot(_delta(p, q), g.direction(axis))

        return Constraint(data, _PAIR, symmetric)
    raise AssertionError(f"Missing constraint implementation for {kind}")
