"""Independent assembly interface contracts measured on bound, trimmed faces."""

from __future__ import annotations

import math
from copy import deepcopy

from . import engine, model
from .errors import KernelError
from .frames import _cross, _dot, _triple, _unit
from .interfaces import Query, _at_most
from .planning import _nonnegative


def _move(p, v, t):
    return tuple(a + b * t for a, b in zip(p, v, strict=True))


def _delta(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def _limits(value, path):
    items = model._array(value, path)
    if len(items) != 2:
        raise model.ModelError("invalid_limits", path, "Expected [minimum, maximum]")
    a, b = (model._literal(x, f"{path}[{i}]") for i, x in enumerate(items))
    if a > b:
        raise model.ModelError("invalid_limits", path, "Expected increasing limits")
    return a, b


def _within(x, bounds):
    return _at_most(
        max(bounds[0] - x, x - bounds[1], 0.0),
        min(1e-9, 1e-12 * max(abs(x), abs(bounds[0]), abs(bounds[1]))),
    )


def _bind(scene, frames, endpoint, path, queries):
    obj = model._object(endpoint, path)
    model._fields(obj, path, ("instance", "datum"))
    name = model._name(obj["instance"], path + ".instance")
    datum = model._name(obj["datum"], path + ".datum")
    if name not in scene._nodes:
        raise model.ModelError("unknown_instance", path + ".instance", "Missing occurrence")
    key = scene._nodes[name]["part"]
    if key not in queries:
        part = scene._parts[key]
        queries[key] = Query(part._shape, part._design.get("datums", {}))
    status, faces = queries[key]._binding(datum)
    if status != "resolved":
        return status, None
    face = faces[0]
    frame = frames[name]
    info = face.info
    direction = info["normal" if info["type"] == "plane" else "axis"]
    return status, (frame.point(info["point"]), frame.direction(direction), face, frame.inverse())


def _ring(p, axis, radius):
    seed = [0.0] * 3
    seed[min(range(3), key=lambda i: abs(axis[i]))] = 1.0
    u = _unit(_cross(axis, seed))
    v = _unit(_cross(axis, u))
    return [_move(p, d, radius * s) for d in (u, v) for s in (-1, 1)]


def _witness(end, station, cylinder):
    origin, direction, face, inverse = end
    t = _dot(_delta(station, origin), direction)
    if cylinder:
        anchor = _move(origin, direction, t)
        points = _ring(anchor, direction, face.info["radius"])
    else:
        anchor = _move(station, direction, -t)
        points = [anchor]
    distances = face.point_distances([inverse.point(p) for p in points])
    return anchor, max(distances)


def check_mate(scene, pose, frames, raw, path, queries):
    """Check analytic directions plus explicit world-space engagement stations."""
    relation = model._required(raw, "relation", path)
    cylinder = relation == "axes"
    if relation not in ("axes", "seats", "parallel", "perpendicular"):
        raise model.ModelError(
            "unknown_relation",
            path + ".relation",
            "Expected axes, seats, parallel or perpendicular",
        )
    required = ("id", "relation", "left", "right", "tolerance_deg")
    if relation in ("axes", "seats"):
        required += ("stations_mm", "trim_mm", "maximum_mm" if cylinder else "gap_mm")
    model._fields(raw, path, required, ("diametral_mm",) if cylinder else ())
    limit = _nonnegative(raw["tolerance_deg"], path + ".tolerance_deg")
    if limit > 90:
        raise model.ModelError(
            "invalid_limits", path + ".tolerance_deg", "Expected at most 90 degrees"
        )
    stations = []
    if "stations_mm" in raw:
        stations = [
            _triple(p, f"{path}.stations_mm[{i}]")
            for i, p in enumerate(model._array(raw["stations_mm"], path + ".stations_mm"))
        ]
        trim = _nonnegative(raw["trim_mm"], path + ".trim_mm")
        if cylinder:
            maximum = _nonnegative(raw["maximum_mm"], path + ".maximum_mm")
        else:
            gap = _limits(raw["gap_mm"], path + ".gap_mm")
    if "diametral_mm" in raw:
        diameter = _limits(raw["diametral_mm"], path + ".diametral_mm")
    result = {"kind": "mate", **deepcopy(raw)}
    bound = [_bind(scene, frames, raw[k], path + "." + k, queries) for k in ("left", "right")]
    pair = [raw[key]["instance"] for key in ("left", "right")]
    if pair[0] == pair[1]:
        raise model.ModelError("invalid_pair", path, "Assembly mates need distinct instances")
    statuses = [s for s, _ in bound]
    result["binding"] = statuses
    if any(s != "resolved" for s in statuses):
        return {
            **result,
            "status": "unknown" if "ambiguous" in statuses else "fail",
            "reason": "unresolved_mate",
        }
    if sum(scene._pose_noise(n, pose) for n in pair) > engine.CONTACT_GUARD_MM:
        return {**result, "status": "unknown", "reason": "placement_precision"}
    left, right = (body for status, body in bound)
    a, b = left[1], right[1]
    types = [body[2].info["type"] for body in (left, right)]
    if stations and types != ["cylinder" if cylinder else "plane"] * 2:
        return {**result, "status": "fail", "reason": "incompatible_supports"}
    angle = math.degrees(math.atan2(math.hypot(*_cross(a, b)), _dot(a, b)))
    dev = (
        abs(90 - angle)
        if relation == "perpendicular"
        else 180 - angle
        if relation == "seats"
        else min(angle, 180 - angle)
    )
    result.update(angle_deg=angle, deviation_deg=dev)
    problems = []
    if not _at_most(dev, limit):
        problems.append("orientation")
    if "diametral_mm" in raw:
        hole, shaft = (body[2].info for body in (left, right))
        if (hole["side"], shaft["side"]) != ("inner", "outer"):
            return {**result, "status": "fail", "reason": "expected_hole_then_shaft"}
        value = 2 * (hole["radius"] - shaft["radius"])
        result["diametral_clearance_mm"] = value
        if not _within(value, diameter):
            problems.append("diametral_clearance")
    measures = []
    for index, p in enumerate(stations):
        u, du = _witness(left, p, cylinder)
        v, dv = _witness(right, p, cylinder)
        x = math.dist(u, v) if cylinder else _dot(_delta(v, u), a)
        if not math.isfinite(x):
            raise KernelError("mate_precision", "Non-finite separation")
        ok = _at_most(x, maximum) if cylinder else _within(x, gap)
        if not ok:
            problems.append(f"separation[{index}]")
        if not _at_most(max(du, dv), trim):
            problems.append(f"trim[{index}]")
        measures.append(
            {
                "station_mm": list(p),
                "left_mm": list(u),
                "right_mm": list(v),
                "axis_offset_mm" if cylinder else "signed_gap_mm": x,
                "trim_distances_mm": [du, dv],
            }
        )
    return {
        **result,
        "status": "fail" if problems else "pass",
        "violations": problems,
        "measurements": measures,
        "scope": "support_and_sampled_trim" if stations else "direction",
    }
