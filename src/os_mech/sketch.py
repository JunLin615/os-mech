"""Solve a planar sketch and optionally export its native design profile."""

import math
from collections.abc import Callable

from . import constraints, model
from ._solve import Variable
from .parameters import resolve_parameters
from .sketch_constraints import Geometry, compile_constraint
from .sketch_profile import profile


def _initial(doc: dict, params: dict) -> Geometry:
    names, points, lines, centers, radii = set(), {}, {}, {}, {}

    def entities(key):
        entries = model._object(doc.get(key, {}), key)
        for name in sorted(entries):
            location = f"{key}.{name}"
            model._name(name, location)
            if name in names:
                raise model.ModelError("duplicate_id", location, f"Duplicate sketch ID {name!r}")
            names.add(name)
            yield name, entries[name], location

    def point(value, location):
        name = model._name(value, location)
        if name not in points:
            raise model.ModelError("unknown_point", location, f"No point named {name!r}")
        return name

    for name, raw, path in entities("points"):
        points[name] = tuple(model._vector(raw, path, params, 2))
    if not points:
        raise model.ModelError("invalid_type", "points", "Expected at least one point")
    for name, raw, path in entities("lines"):
        ends = model._array(raw, path)
        if len(ends) != 2:
            raise model.ModelError("invalid_type", path, "Expected two point IDs")
        a, b = (point(value, f"{path}[{i}]") for i, value in enumerate(ends))
        if a == b:
            raise model.ModelError("degenerate_line", path, "A line needs two distinct point IDs")
        lines[name] = a, b
    for name, raw, path in entities("circles"):
        obj = model._object(raw, path)
        model._fields(obj, path, ("center", "radius"))
        centers[name] = point(obj["center"], f"{path}.center")
        radii[name] = model._number(obj["radius"], f"{path}.radius", params, positive=True)
    return Geometry(points, lines, centers, radii)


def _variables(g: Geometry) -> list[Variable]:
    variables = []
    for name, (x, y) in g.points.items():
        variables.extend((Variable(f"{name}.x", x), Variable(f"{name}.y", y)))
    for name, radius in g.radii.items():
        variables.append(Variable(f"{name}.radius", radius, lower=0))
    return variables


def _coordinates(points, radii) -> list[float]:
    return [value for pair in points.values() for value in pair] + list(radii.values())


def _seeds(doc: dict, g: Geometry, params: dict) -> list[list[float]]:
    starts = []
    for seed, path in constraints.seeds(doc):
        model._fields(seed, path, (), ("points", "radii"))
        points, radii = g.points.copy(), g.radii.copy()
        for name, pair in model._object(seed.get("points", {}), f"{path}.points").items():
            location = f"{path}.points.{name}"
            if name not in points:
                raise model.ModelError("unknown_point", location, f"No point named {name!r}")
            points[name] = tuple(model._vector(pair, location, params, 2))
        for name, raw in model._object(seed.get("radii", {}), f"{path}.radii").items():
            location = f"{path}.radii.{name}"
            if name not in radii:
                raise model.ModelError("unknown_circle", location, f"No circle named {name!r}")
            radii[name] = model._number(raw, location, params, positive=True)
        starts.append(_coordinates(points, radii))
    return starts


def _nonlinear(rules: list[constraints.Constraint]) -> bool:
    linear = {
        "fixed",
        "x",
        "y",
        "coincident",
        "horizontal",
        "vertical",
        "distance_x",
        "distance_y",
        "midpoint",
        "concentric",
        "radius",
        "diameter",
    }
    return any(rule.data["kind"] not in linear for rule in rules)


def _alternatives(g: Geometry, rules: list[constraints.Constraint]) -> list[list[float]]:
    fixed = {r.data["refs"][0]: r.data["value"] for r in rules if r.data["kind"] == "fixed"}
    if len(fixed) == len(g.points):
        return []

    anchors = list(fixed.values()) or list(g.points.values())
    xs, ys = zip(*anchors, strict=True)
    cx, cy = min(xs) / 2 + max(xs) / 2, min(ys) / 2 + max(ys) / 2
    starts = []

    def transform(fn):
        points = {}
        for i, (name, (x, y)) in enumerate(g.points.items()):
            points[name] = fixed[name] if name in fixed else fn(x, y, i)
        starts.append(_coordinates(points, g.radii))

    # Reflect about anchored axes, then about an arbitrary two-pin baseline.
    transform(lambda x, y, i: (x, cy + (cy - y)))
    transform(lambda x, y, i: (cx + (cx - x), y))
    if len(fixed) >= 2:
        (x0, y0), (x1, y1) = anchors[:2]
        theta = 2 * math.atan2(y1 - y0, x1 - x0)
        c, s = math.cos(theta), math.sin(theta)
        transform(
            lambda x, y, i: (
                x0 + c * (x - x0) + s * (y - y0),
                y0 + s * (x - x0) - c * (y - y0),
            )
        )

    # A distance has zero central difference at a coincident start. Small
    # opposite perturbations also separate initially collapsed construction lines.
    dimensions = [
        r.data["value"] for r in rules if r.data["kind"] in ("distance", "length", "radius")
    ]
    span = max([1.0, *dimensions, *g.radii.values()])
    for sign in (-1, 1):
        transform(
            lambda x, y, i, scale=sign * span / 4: (
                x + scale * math.cos(2.4 * (i + 1)),
                y + scale * math.sin(2.4 * (i + 1)),
            )
        )
    return starts


def _output(g: Geometry, boundary: Callable | None, rules: list[constraints.Constraint]) -> dict:
    for name in g.lines:
        length = math.dist(*g.endpoints(name))
        if not math.isfinite(length) or length <= 1e-9:
            raise model.ModelError(
                "degenerate_line", f"lines.{name}", "Collapsed or nonfinite line"
            )
    for name, radius in g.radii.items():
        if radius <= 1e-9:
            raise model.ModelError("degenerate_circle", f"circles.{name}", "Collapsed circle")
    for i, rule in enumerate(rules):
        if rule.data.get("mode") == "internal":
            a, b = rule.data["refs"]
            if math.dist(g.center(a), g.center(b)) <= 1e-9:
                raise model.ModelError(
                    "degenerate_tangency",
                    f"constraints[{i}]",
                    "Coincident circles have no unique tangent",
                )
    return {
        "points": {name: list(point) for name, point in g.points.items()},
        "lines": {name: list(ends) for name, ends in g.lines.items()},
        "circles": {
            name: {"center": center, "radius": g.radii[name]} for name, center in g.centers.items()
        },
        **({"profile": boundary(g)} if boundary else {}),
    }


def solve_sketch(document: dict, *, overrides: dict | None = None) -> dict:
    """Return solved geometry, alternative roots and local constraint diagnostics."""
    doc = model._document(
        document,
        "",
        "os-mech/sketch/1",
        ("points", "constraints"),
        ("lines", "circles", "profile", *constraints.OPTIONS),
    )
    params = resolve_parameters(doc.get("parameters", {}), overrides)
    initial = _initial(doc, params)
    rules = [
        compile_constraint(obj, path, params, initial)
        for obj, path in constraints.items(doc["constraints"])
    ]
    boundary = profile(doc["profile"], initial) if "profile" in doc else None

    def geometry(values):
        points = {name: (values[i * 2], values[i * 2 + 1]) for i, name in enumerate(initial.points)}
        radii = dict(zip(initial.radii, values[2 * len(points) :], strict=True))
        return Geometry(points, initial.lines, initial.centers, radii)

    problem = constraints.Problem(
        _variables(initial),
        rules,
        geometry,
        lambda g: _output(g, boundary, rules),
        tangent=geometry,
        nonlinear=_nonlinear(rules),
    )
    return {
        "schema": "os-mech/sketch-report/1",
        "units": "mm",
        "parameters": params,
        **problem.solve(
            doc,
            _seeds(doc, initial, params),
            _alternatives(initial, rules) if problem.nonlinear else [],
        ),
    }
