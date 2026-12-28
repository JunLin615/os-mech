"""Bounded support measurements on uniquely resolved, final BRep faces."""

import math
from copy import deepcopy

from . import engine, model, project
from ._variation import entries
from .errors import KernelError
from .frames import Frame, _cross, _dot, _triple, _unit
from .interfaces import _at_most


def controls(study, assembly):
    """Validate fixed controls independently of each candidate's geometry."""
    seen, result = set(), []
    for path, obj in entries(study, "controls"):
        name = model._new_id(obj, path, seen)
        seen.add(name)
        kind = model._required(obj, "kind", path)
        if kind not in ("coaxial", "position", "perpendicular"):
            raise model.ModelError("unsupported_check", path + ".kind", "Unknown datum control")
        axis = kind != "perpendicular"
        expected = "target" if kind == "position" else "reference"
        key = "tolerance_mm" if axis else "tolerance_deg"
        fields = ("id", "kind", "feature", expected, key)
        model._fields(obj, path, fields + (("stations_mm",) if axis else ()))
        limit = model._literal(obj[key], path + "." + key)
        if limit < 0 or (not axis and limit > 90):
            raise model.ModelError("invalid_limits", path + "." + key, "Invalid tolerance")
        item = deepcopy(obj)
        for role in ("feature", "reference") if expected == "reference" else ("feature",):
            loc = path + "." + role
            end = model._object(obj[role], loc)
            model._fields(end, loc, ("datum", "instance") if assembly else ("datum",))
            for k, value in end.items():
                model._name(value, loc + "." + k)
        if expected == "target":
            loc = path + ".target"
            target = model._object(obj["target"], loc)
            model._fields(target, loc, ("point", "axis"))
            point = _triple(target["point"], loc + ".point")
            unit = _triple(target["axis"], loc + ".axis")
            if abs(math.hypot(*unit) - 1) > 1e-9:
                raise model.ModelError("invalid_direction", loc + ".axis", "Expected a unit axis")
            item["target"] = {"point": list(point), "axis": list(_unit(unit))}
        elif obj["feature"] == obj["reference"]:
            raise model.ModelError("invalid_pair", path, "Expected distinct datums")
        if axis:
            loc = path + ".stations_mm"
            stations = [
                list(_triple(p, f"{loc}[{i}]"))
                for i, p in enumerate(model._array(obj["stations_mm"], loc))
            ]
            if len(stations) != 2 or stations[0] == stations[1]:
                raise model.ModelError("invalid_stations", loc, "Supply two distinct world points")
            item["stations_mm"] = stations
        result.append(item)
    return result


def _zone(feature, target, stations):
    """Intersect the axis with the two station planes normal to the target axis."""
    a, b = feature["axis"], target["axis"]
    cosine = _dot(a, b)
    if abs(cosine) < 1e-10:
        return {"status": "unknown", "reason": "axis_parallel_to_station_plane"}
    points = [feature["point"], target["point"], *stations]
    precision = 64 * math.ulp(max(1.0, *(abs(x) for p in points for x in p))) / abs(cosine)
    if precision > engine.CONTACT_GUARD_MM:
        return {"status": "unknown", "reason": "coordinate_precision"}

    def subtract(u, v):
        return [x - y for x, y in zip(u, v, strict=True)]

    def point(origin, direction, t):
        return [x + y * t for x, y in zip(origin, direction, strict=True)]

    origin = target["point"]
    delta = subtract(feature["point"], origin)
    h = [_dot(subtract(s, origin), b) for s in stations]
    if abs(h[0] - h[1]) <= precision:
        return {"status": "unknown", "reason": "coincident_station_planes"}
    measures = []
    for height in h:
        t = (height - _dot(delta, b)) / cosine
        radius = math.hypot(*_cross(point(delta, a, t), b))
        measures.append(
            {
                "axis_mm": point(feature["point"], a, t),
                "reference_mm": point(origin, b, height),
                "radial_offset_mm": radius,
            }
        )
    # The axis offset vector is affine along the reference. Its norm is
    # convex, hence the maximum on this interval is attained at an endpoint.
    return {
        "diameter_mm": 2 * max(m["radial_offset_mm"] for m in measures),
        "measurements": measures,
        "angle_deg": math.degrees(math.atan2(math.hypot(*_cross(a, b)), abs(cosine))),
    }


def _measure(control, bind):
    result = {**deepcopy(control), "bindings": {}, "scope": "analytic_support_only"}
    for role in ("feature", "reference"):
        if role in control:
            result["bindings"][role] = bind(control[role])
    if any(v["status"] != "resolved" for v in result["bindings"].values()):
        return {**result, "status": "unknown", "reason": "unresolved_datum"}
    if (
        "reference" in control
        and control["feature"].get("instance") == control["reference"].get("instance")
        and result["bindings"]["feature"]["measurement_id"]
        == result["bindings"]["reference"]["measurement_id"]
    ):
        return {**result, "status": "unknown", "reason": "indistinguishable_datums"}
    feature = result["bindings"]["feature"]["support"]
    other = control["target"] if "target" in control else result["bindings"]["reference"]["support"]
    if control["kind"] == "perpendicular":
        a = feature.get("axis", feature.get("normal"))
        b = other.get("axis", other.get("normal"))
        sine, cosine = math.hypot(*_cross(a, b)), abs(_dot(a, b))
        if feature["type"] == other["type"]:
            sine, cosine = cosine, sine
        result["deviation_deg"] = math.degrees(math.atan2(sine, cosine))
        ok = _at_most(result["deviation_deg"], control["tolerance_deg"])
    else:
        if "axis" not in feature or "axis" not in other:
            return {**result, "status": "fail", "reason": "expected_cylinder"}
        result.update(_zone(feature, other, control["stations_mm"]))
        if "diameter_mm" not in result:
            return result
        ok = _at_most(result["diameter_mm"], control["tolerance_mm"])
    return {**result, "status": "pass" if ok else "fail"}


def measure(document, report, checks, overrides, positions, assembly):
    """Reuse part evidence. Assembly and audit reports need an independent support query."""
    if not checks:
        return []
    datums = {None: report.get("datums", {})}
    if assembly or report["schema"] == "os-mech/audit-report/1":
        subject = project.instantiate(document, overrides=overrides)
        if assembly:
            pose = subject.positions(positions)
            frames = subject.frames(pose)
        else:
            datums[None] = subject.report().get("datums", {})

    def bind(endpoint):
        key, frame = None, Frame.identity()
        if assembly:
            name = endpoint["instance"]
            if name not in frames:
                return {"status": "unknown_instance"}
            if subject._pose_noise(name, pose) > engine.CONTACT_GUARD_MM:
                return {"status": "placement_precision"}
            frame = frames[name]
            key = subject._nodes[name]["part"]
            if key not in datums:
                datums[key] = subject.parts[key].report().get("datums", {})
        datum = datums[key].get(endpoint["datum"], {"status": "missing"})
        if datum["status"] != "resolved":
            return {
                "status": datum["status"],
                **({"error": datum["error"]} if "error" in datum else {}),
            }
        (candidate,) = datum["candidates"]
        direction = "normal" if candidate["type"] == "plane" else "axis"
        support = {
            "type": candidate["type"],
            "point": list(frame.point(candidate["point"])),
            direction: list(_unit(frame.direction(candidate[direction]))),
        }
        if direction == "axis":
            support.update(radius=candidate["radius"], side=candidate["side"])
        return {
            "status": "resolved",
            "support": support,
            "measurement_id": engine._identity(candidate),
        }

    rows = []
    for check in checks:
        try:
            rows.append(_measure(check, bind))
        except KernelError as exc:
            rows.append(
                {
                    "id": check["id"],
                    "status": "unknown",
                    "error": {"code": exc.code, "message": str(exc), "feature": exc.feature},
                }
            )
    return rows
