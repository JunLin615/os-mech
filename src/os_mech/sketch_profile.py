"""Bind sketch entity IDs to a native polygon or line/arc profile."""

import math
from collections.abc import Callable

from . import model, profiles
from .sketch_constraints import Geometry, _cross, _delta


def _check_polygon(points: list) -> None:
    def turn(p, q, r):
        cross = _cross(_delta(p, q), _delta(p, r))
        if not math.isfinite(cross):
            raise model.ModelError("invalid_profile", "profile", "Unrepresentable polygon")
        return (cross > 0) - (cross < 0)

    def separated(a, b, c, d):
        return max(a, b) < min(c, d) or max(c, d) < min(a, b)

    # The native polygon validator checks repeated vertices and signed area.
    # Also catch crossings where the two lobes happen to have different areas.
    edges = list(zip(points, points[1:] + points[:1], strict=True))
    for i, (a, b) in enumerate(edges):
        for j in range(i + 2, len(edges)):
            if i == 0 and j == len(edges) - 1:
                continue
            c, d = edges[j]
            if any(separated(a[k], b[k], c[k], d[k]) for k in (0, 1)):
                continue
            if turn(a, b, c) * turn(a, b, d) <= 0 and turn(c, d, a) * turn(c, d, b) <= 0:
                raise model.ModelError("invalid_profile", "profile", "Self-intersecting polygon")


def _circle(g: Geometry, name: str) -> dict:
    x, y = g.center(name)
    radius = g.radii[name]
    return {
        "start": [x + radius, y],
        "segments": [
            {"arc": {"through": [x, y + radius], "to": [x - radius, y]}},
            {"arc": {"through": [x, y - radius], "to": [x + radius, y]}},
        ],
    }


def _chain(raw: dict, point: Callable) -> Callable[[Geometry], dict]:
    model._fields(raw, "profile", ("start", "segments"))
    start = point(raw["start"], "profile.start")
    segments = []
    for i, item in enumerate(model._array(raw["segments"], "profile.segments")):
        path = f"profile.segments[{i}]"
        segment = model._object(item, path)
        if "line" in segment:
            model._fields(segment, path, ("line",))
            segments.append((None, point(segment["line"], f"{path}.line")))
        else:
            model._fields(segment, path, ("arc",))
            arc = model._object(segment["arc"], f"{path}.arc")
            model._fields(arc, f"{path}.arc", ("through", "to"))
            through = point(arc["through"], f"{path}.arc.through")
            end = point(arc["to"], f"{path}.arc.to")
            segments.append((through, end))

    def render(g):
        return {
            "start": g.points[start],
            "segments": [
                {"line": g.points[end]}
                if through is None
                else {"arc": {"through": g.points[through], "to": g.points[end]}}
                for through, end in segments
            ],
        }

    return render


def profile(raw: object, initial: Geometry) -> Callable[[Geometry], dict | list]:
    def point(value, path):
        name = model._name(value, path)
        if name not in initial.points:
            raise model.ModelError("unknown_point", path, f"No point named {name!r}")
        return name

    if type(raw) is dict:
        obj = model._object(raw, "profile")
        if "circle" in obj:
            model._fields(obj, "profile", ("circle",))
            circle = model._name(obj["circle"], "profile.circle")
            if circle not in initial.centers:
                raise model.ModelError(
                    "unknown_circle", "profile.circle", f"No circle named {circle!r}"
                )

            def render(g):
                return _circle(g, circle)
        else:
            render = _chain(obj, point)
    else:
        points = [point(p, f"profile[{i}]") for i, p in enumerate(model._array(raw, "profile"))]
        if len(points) < 3 or len(set(points)) != len(points):
            raise model.ModelError(
                "invalid_profile", "profile", "Expected at least three distinct point IDs"
            )

        def render(g):
            return [g.points[name] for name in points]

    def resolved(g):
        output = profiles.resolve_profile(render(g), "profile", {})
        if isinstance(output, list):
            _check_polygon(output)
        elif all("line" in segment for segment in output["segments"]):
            polygon = [output["start"], *(s["line"] for s in output["segments"])]
            _check_polygon(polygon[:-1] if polygon[-1] == polygon[0] else polygon)
        return output

    return resolved
