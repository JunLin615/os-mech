"""Independent assembly interface contracts measured on bound, trimmed faces."""

from __future__ import annotations

import math
from copy import deepcopy

from . import engine, model
from .errors import KernelError
from .frames import _cross, _dot, _triple, _unit
from .interfaces import Query, _at_most, _error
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


def _bind(scene, frames, endpoint, path, queries, *, selected=None):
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
    # A straight seat narrows a shared part's catalog for this occurrence only.
    if status == "ambiguous" and selected:
        choice = selected.get((name, datum))
        if choice in faces:
            status, faces = "resolved", [choice]
    if status != "resolved":
        return status, None
    face = faces[0]
    frame = frames[name]
    info = face.info
    direction = info["normal" if info["type"] == "plane" else "axis"]
    return status, (frame.point(info["point"]), frame.direction(direction), face, frame.inverse())


def seat_endpoint(endpoint, path, count):
    """Resolve a single datum or an explicit land name for every world station."""
    obj = model._object(endpoint, path)
    key = "station_datums" if "station_datums" in obj else "datum"
    model._fields(obj, path, ("instance", key))
    name = model._name(obj["instance"], path + ".instance")
    location = path + "." + key
    if key == "datum":
        return {"instance": name, key: model._name(obj[key], location)}
    names = [
        model._name(value, f"{location}[{i}]")
        for i, value in enumerate(model._array(obj[key], location))
    ]
    if len(names) != count or len(set(names)) < 2:
        raise model.ModelError(
            "invalid_stations",
            location,
            "Use one label per station and at least two distinct lands",
        )
    return {"instance": name, key: names}


def land_names(end, count):
    if "datum" in end:
        return [end["datum"]] * count
    return end["station_datums"]


def _coplanar(a, b):
    # A coordinate-aligned step is a measured discontinuity even if a
    # generous user gap tolerance would accept both lands independently.
    normal = a["normal"]
    if normal == b["normal"] and normal.count(0) == 2:
        axis = next(i for i, component in enumerate(normal) if component)
        return a["point"][axis] == b["point"][axis]
    # Permit roundoff from representing the same tilted plane in two local
    # origins. The datum search tolerance would also admit a real step.
    if math.dist(normal, b["normal"]) > 4 * math.ulp(1.0):
        return False
    delta = _delta(a["point"], b["point"])
    scale = max(1.0, *map(abs, a["point"]), *map(abs, b["point"]))
    limit = min(1e-10, 4 * math.ulp(scale))
    return all(
        abs(math.fsum(d * n for d, n in zip(delta, face["normal"], strict=True))) <= limit
        for face in (a, b)
    )


def _land_mate(scene, pose, frames, raw, path, queries, stations):
    """Measure every assigned station with the ordinary single-face seat contract."""
    from ._swept_faces import interior

    roles = ("left", "right")
    ends = [seat_endpoint(raw[k], f"{path}.{k}", len(stations)) for k in roles]
    names = [land_names(end, len(stations)) for end in ends]
    faces = {role: {} for role in roles}
    checks = []
    for index, point in enumerate(stations):
        single = {**raw, "stations_mm": [list(point)]}
        for role, end, labels in zip(roles, ends, names, strict=True):
            single[role] = {"instance": end["instance"], "datum": labels[index]}
        try:
            row = check_mate(scene, pose, frames, single, path, queries)
        except KernelError as exc:
            # Preserve any observed failures on other lands.
            row = {**deepcopy(single), "status": "unknown", "error": _error(exc)}
        checks.append(row)
        if row["status"] != "pass":
            continue
        row["interior"] = {}
        for role in roles:
            label = single[role]["datum"]
            _, (_, _, face, inverse) = _bind(scene, frames, single[role], role, queries)
            (inside,) = interior(face, inverse, [point])
            row["interior"][role] = inside
            if not inside and row["status"] == "pass":
                row.update(status="unknown", reason="seat_trim_boundary")
            previous = faces[role]
            if label not in previous:
                if face in previous.values():
                    row.update(status="fail", reason="duplicate_land")
                elif any(not _coplanar(face.support, other.support) for other in previous.values()):
                    row.update(status="fail", reason="noncoplanar_lands")
                previous[label] = face
    status = next((s for s in ("fail", "unknown") if any(c["status"] == s for c in checks)), "pass")
    return {
        "kind": "mate",
        **deepcopy(raw),
        "status": status,
        "land_checks": checks,
        "scope": "support_and_sampled_trim",
    }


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


def check_mate(scene, pose, frames, raw, path, queries, *, selected=None):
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
    if relation == "seats" and any(
        "station_datums" in model._object(raw[k], path + "." + k) for k in ("left", "right")
    ):
        return _land_mate(scene, pose, frames, raw, path, queries, stations)
    result = {"kind": "mate", **deepcopy(raw)}
    bound = [
        _bind(scene, frames, raw[k], path + "." + k, queries, selected=selected)
        for k in ("left", "right")
    ]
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
