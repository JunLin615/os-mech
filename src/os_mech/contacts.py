"""Positive contact obligations for exact pairs and directed local material samples."""

from __future__ import annotations

import math
from fractions import Fraction

from . import engine, model, motion, probes
from ._interval_precision import NOMINAL_RESIDUAL_MM, _refine, probe_frames, public_numbers
from ._pairs import _one
from .assembly import Assembly
from .errors import KernelError
from .frames import Frame, _triple
from .planning import _nonnegative

SCHEMA = "os-mech/contact-report/1"
MAX_PAIRS = 4096
MAX_STATIONS = 8192

# Uncertainty in a long probe or a distant origin cannot relax a requirement.
# Only representation-scale residuals at nominal zero may be treated as zero.
_PRECISION_MM = 1e-9


def _patch(raw, scene, path, maximum):
    row = model._object(raw, path)
    model._fields(
        row, path, ("stations_mm", "normal", "depth_mm"), ("relative_to", "location_tolerance_mm")
    )
    axis = _triple(row["normal"], path + ".normal")
    length = math.hypot(*axis)
    if abs(length - 1) > 1e-9:
        raise model.ModelError(
            "invalid_normal", path + ".normal", "Expected a unit normal from left to right"
        )
    depth = model.finite_number(row["depth_mm"], path + ".depth_mm")
    location = _nonnegative(row.get("location_tolerance_mm", 0), path + ".location_tolerance_mm")
    if depth <= maximum + location + 4 * engine.CONTACT_GUARD_MM:
        raise model.ModelError(
            "invalid_depth",
            path + ".depth_mm",
            "Probe beyond both contact limits and their boundary guards",
        )
    owner = None
    if "relative_to" in row:
        owner = model._name(row["relative_to"], path + ".relative_to")
        if owner not in scene._nodes:
            raise model.ModelError(
                "unknown_instance", path + ".relative_to", "Unknown station frame"
            )
    points = model._array(row["stations_mm"], path + ".stations_mm")
    if len(points) > MAX_STATIONS:
        raise model.ModelError("resource_limit", path + ".stations_mm", "Too many stations")
    return dict(
        depth_mm=depth,
        location_tolerance_mm=location,
        relative_to=owner,
        normal=[v / length for v in axis],
        stations_mm=[
            list(_triple(point, f"{path}.stations_mm[{i}]")) for i, point in enumerate(points)
        ],
    )


def parse_contacts(scene, rows, *, audit=False):
    """Resolve contact permission separately from static obligations."""
    allowed, required = {}, []
    points = 0
    for i, raw in enumerate(model._array(rows, "contacts")):
        path = f"contacts[{i}]"
        obj = model._object(raw, path)
        model._fields(
            obj, path, ("left", "right", "reason"), ("required", "maximum_gap_mm", "patches")
        )
        a, b = (model._name(obj[k], f"{path}.{k}") for k in ("left", "right"))
        if a == b or a not in scene._nodes or b not in scene._nodes:
            raise model.ModelError("invalid_pair", path, "Expected two distinct instances")
        pair = tuple(sorted((a, b)))
        if pair in allowed:
            raise model.ModelError("duplicate_pair", path, "Contact was already specified")
        reason = allowed[pair] = model._name(obj["reason"], path + ".reason")
        must = obj.get("required", not audit)
        if type(must) is not bool or (not audit and not must):
            raise model.ModelError(
                "invalid_option", path + ".required", "Use true for a contact obligation"
            )
        if not must:
            if "patches" in obj or "maximum_gap_mm" in obj:
                raise model.ModelError(
                    "invalid_option", path + ".required", "A limit or patch needs required=true"
                )
            continue
        limit = _nonnegative(obj.get("maximum_gap_mm", 0), path + ".maximum_gap_mm")
        patches = []
        if "patches" in obj:
            for j, item in enumerate(model._array(obj["patches"], path + ".patches")):
                patch = _patch(item, scene, f"{path}.patches[{j}]", limit)
                points += len(patch["stations_mm"])
                if points > MAX_STATIONS:
                    raise model.ModelError("resource_limit", path, "Too many contact stations")
                patches.append(patch)
        required.append(
            dict(index=i, left=a, right=b, reason=reason, maximum_gap_mm=limit, patches=patches)
        )
        if len(required) > MAX_PAIRS:
            raise model.ModelError("resource_limit", path, "Too many required pairs")
    return allowed, required


def _signal(gap, limit, uncertainty):
    if uncertainty > engine.CONTACT_GUARD_MM:
        return "unknown", "insufficient_precision"
    if uncertainty > _PRECISION_MM and min(abs(gap), abs(gap - limit)) <= uncertainty:
        return "unknown", "insufficient_precision"
    zero = min(NOMINAL_RESIDUAL_MM, uncertainty)
    if gap < -zero:
        if gap < -engine.CONTACT_GUARD_MM:
            return "fail", "common_material"
        return "unknown", "unresolved_overlap"
    if gap > (limit if limit else zero):
        if gap - limit <= engine.CONTACT_GUARD_MM:
            return "unknown", "uncertain_opening"
        return "fail", "missing_contact"
    return "pass", "within_gap_limit"


def _projection(start, end, axis):
    return math.fsum((b - a) * n for a, b, n in zip(start, end, axis, strict=True))


def _station(path, rule, patch, target, axis, noise):
    events = path["events"]
    left, right = rule["left"], rule["right"]
    tol = patch["location_tolerance_mm"]
    maximum = rule["maximum_gap_mm"]
    result = {"station_mm": list(target), "normal": list(axis)}

    def end(status, reason):
        return {**result, "status": status, "reason": reason}

    if noise > engine.CONTACT_GUARD_MM or any(e["status"] == "unknown" for e in events):
        result["unresolved"] = [
            {k: e[k] for k in ("instance", "reason", "recheck_reason") if k in e}
            for e in events
            if e["status"] == "unknown"
        ]
        return end("unknown", "unresolved_probe")
    material = {e["instance"]: e["intervals"] for e in events}
    if not material.get(left) or not material.get(right):
        result["absent"] = [k for k in (left, right) if not material.get(k)]
        return end("fail", "missing_material")
    # Preserve the measured boundaries as rational stations until the
    # differences have been checked. The requested station is the exact
    # midpoint of this line, including for an oblique normal.
    depth = path["length_mm"] / 2
    errors = path["errors"]

    def error(value):
        drift, residual = errors.get(value, (0, 0))
        return abs(drift) + residual

    # Select the exit of left at the named station, never the shortest gap anywhere
    # on the part. A candidate clipped at the positive probe end is not an exit.
    match = tol if tol else min(NOMINAL_RESIDUAL_MM, noise)
    exits = [x for x in material[left] if abs(x["end_mm"] - depth) <= match]
    if not exits:
        distance = min(abs(x["end_mm"] - depth) for x in material[left])
        result["offset_mm"] = distance
        if distance <= tol + engine.CONTACT_GUARD_MM:
            return end("unknown", "uncertain_station")
        return end("fail", "off_station")
    if len(exits) != 1:
        return end("unknown", "ambiguous_station")
    support = exits[0]
    position = support["end_mm"]
    offset = position - depth
    result.update(left_mm=support["exit_mm"], offset_mm=offset)
    projected = _projection(target, support["exit_mm"], axis)
    if abs(offset) + error(position) + path["center_error"] > match or abs(projected) > match:
        return end("unknown", "uncertain_station")
    if noise > _PRECISION_MM and tol - abs(offset) <= noise:
        return end("unknown", "insufficient_precision")
    after = next((s for s in material[right] if s["end_mm"] > position), None)
    if after is None:
        return end("fail", "wrong_material_order")
    gap = after["start_mm"] - position
    projected = _projection(support["exit_mm"], after["entry_mm"], axis)
    spread = error(position) + error(after["start_mm"])
    result.update(
        right_mm=after["entry_mm"],
        signed_gap_mm=gap,
        margin_mm=Fraction(maximum) - gap,
        common_mm=max(0.0, position - max(after["start_mm"], support["start_mm"])),
    )
    if result["common_mm"] > engine.CONTACT_GUARD_MM:
        return end("fail", "common_material")
    verdict = _signal(gap, maximum, noise)
    if spread and any(
        _signal(value, maximum, noise)[0] != verdict[0] for value in (gap - spread, gap + spread)
    ):
        return end("unknown", "insufficient_precision")
    if verdict[0] != _signal(projected, maximum, noise)[0]:
        return end("unknown", "inconsistent_gap")
    return end(*verdict)


def _bearing_line(station, patch, frame):
    """Take a local sample into world coordinates before rounding to display precision."""
    center = tuple(map(Fraction, station))
    reach = tuple(Fraction(patch["depth_mm"]) * Fraction(d) for d in patch["normal"])
    if frame:
        return frame.point(center), frame.direction(reach)
    return center, reach


def _bearing_path(scene, frames, path, station, patch, omissions):
    """Recheck the original centre line against the supports of the actual cuts."""
    events = [
        {**e, "status": "unknown", "reason": "unresolved_thin_span"}
        if omissions.get((path["id"], e["segment"], e["instance"]))
        else e
        for e in path["events"]
    ]
    if len(events) != 2 or any(e["status"] != "blocked" for e in events):
        return {**path, "events": events}

    # Rounding the world endpoints before intersecting a grazing face can
    # change the result even for a short probe extended to the stock bounds.
    origin, reach = _bearing_line(station, patch, frames.get(patch["relative_to"]))
    start = [p - v for p, v in zip(origin, reach, strict=True)]
    end = [p + v for p, v in zip(origin, reach, strict=True)]
    exact = [{**e, "start_mm": start, "end_mm": end} for e in events]
    refined = _refine(scene, frames, {**path, "events": exact}, omissions)
    center = refined["length_mm"] / 2
    # |sqrt(q) - c| = |q - c²| / (sqrt(q) + c).
    refined["center_error"] = abs(sum(v * v for v in reach) - center**2) / center
    return refined


def _sample_patch(scene, frames, pose, rule, patch):
    owner = patch["relative_to"]
    frame = frames.get(owner)
    axis = patch["normal"]
    depth = patch["depth_mm"]
    ids = [rule["left"], rule["right"]]
    normal = frame.direction(axis) if frame else axis
    stations = patch["stations_mm"]
    targets = [frame.point(s) if frame else s for s in stations]
    lines = []
    for i, target in enumerate(targets):

        def endpoint(sign, target=target):
            return [x + sign * depth * d for x, d in zip(target, normal, strict=True)]

        lines.append(dict(id=f"land{i}", start_mm=endpoint(-1), end_mm=endpoint(1)))
    if any(
        not math.isfinite(x) or math.ulp(abs(x)) * 128 > engine.CONTACT_GUARD_MM
        for row in lines
        for x in (*row["start_mm"], *row["end_mm"])
    ):
        return {"status": "unknown", "reason": "insufficient_precision", "stations": []}
    omissions = {}
    paths = probes._segment_paths(lines, "stations")
    report = probes._segment_report(scene, lines, paths, ids, pose, True, omissions=omissions)
    local = probe_frames(scene, frames, report["positions"], (*ids, owner))
    frame_noise = scene._pose_noise(owner, pose) if owner else 0
    noise = frame_noise + sum(scene._pose_noise(k, pose) for k in ids)
    measurements = []
    for station, target, path in zip(stations, targets, report["paths"], strict=True):
        rounding = noise + 128 * math.ulp(max(1.0, depth, *map(abs, target)))
        refined = _bearing_path(scene, local, path, station, patch, omissions)
        result = _station(refined, rule, patch, target, normal, rounding)
        measurements.append(public_numbers(result))
    worst = min(
        (i for i, x in enumerate(measurements) if "margin_mm" in x),
        key=lambda i: measurements[i]["margin_mm"],
        default=None,
    )
    return dict(
        query_id=report["query_id"],
        status=motion._status(measurements),
        complete=all(x["status"] != "unknown" for x in measurements),
        stations=measurements,
        first_problem=next((i for i, r in enumerate(measurements) if r["status"] != "pass"), None),
        minimum_margin_mm=None if worst is None else measurements[worst]["margin_mm"],
        worst_gap_station=worst,
    )


def _opening(measurement):
    # OCCT can return zero near a corner even with distinct witness points.
    # A separating projection alone supplies no upper bound on the opening.
    gap = max(measurement["gap_mm"], math.dist(*measurement["nearest_mm"]))
    evidence = measurement.get("contact_evidence", {})
    if evidence.get("method") == "separating_axis":
        high, low = evidence["limits_mm"]
        gap = max(gap, low - high)
    return gap


def _relative_opening(scene, frames, pose, pair, limit):
    """Check both solids near the limit without adding a shared, distant origin."""
    from . import _kernel
    from ._placement import place

    first, second = pair
    local = probe_frames(scene, frames, pose, pair)
    frame, offset, rotation = local[first].relative(local[second])
    a, b = (scene._nodes[name]["part"] for name in pair)
    center, radius = scene._ball(b)
    error = offset + rotation * (math.hypot(*center) + radius)
    info = {"relative_to": first, "placement_error_mm": error, "status": "unknown"}
    # Place independent copies, as for the original narrow-phase check.
    left = place(scene._parts[a]._shape, Frame.identity().to_dict())
    right = place(scene._parts[b]._shape, frame.to_dict())
    measured = _kernel.measure(left, right)
    record = engine._clearance_result({"minimum_mm": 0.0}, measured, noise=error)
    if record["status"] != "pass" and not engine.can_allow_contact(record):
        return {**info, "reason": record["reason"]}
    gap = _opening(measured)
    resolution = max(math.ulp(x) for point in measured["nearest_mm"] for x in point)
    info.update(gap_mm=gap, resolution_mm=resolution)
    if resolution > NOMINAL_RESIDUAL_MM or Fraction(gap) + Fraction(error) > (
        limit or NOMINAL_RESIDUAL_MM
    ):
        return {**info, "reason": "insufficient_precision"}
    return {**info, "status": "pass", "reason": "within_gap_limit"}


def _check(scene, frames, pose, allowed, rule, already):
    pair = tuple(sorted((rule["left"], rule["right"])))
    measurement = already.get(pair) or _one(scene, pair, 0.0, allowed, pose, None)
    whole = dict(status=measurement["status"], reason=measurement["reason"])
    if measurement["status"] == "pass":
        gap = _opening(measurement)
        limit = rule["maximum_gap_mm"]
        noise = sum(scene._pose_noise(k, pose) for k in pair)
        verdict, reason = _signal(gap, limit, noise)
        if verdict == "pass" and noise > (limit or NOMINAL_RESIDUAL_MM) - gap:
            try:
                confirm = _relative_opening(scene, frames, pose, pair, limit)
            except (ArithmeticError, KernelError, model.ModelError):
                confirm = {"status": "unknown", "reason": "measurement_failed"}
            whole["relative_check"] = confirm
            if confirm["status"] != "pass":
                verdict, reason = "unknown", "insufficient_precision"
        whole.update(status=verdict, reason=reason, gap_mm=gap, margin_mm=limit - gap)
    patches = [_sample_patch(scene, frames, pose, rule, p) for p in rule["patches"]]
    checks = [whole, *patches]
    status = motion._status(checks)
    index = next(i for i, record in enumerate(checks) if record["status"] == status)
    reason = whole["reason"] if not index else "patch_" + status
    return dict(
        index=rule["index"],
        left=rule["left"],
        right=rule["right"],
        obligation=rule["reason"],
        maximum_gap_mm=rule["maximum_gap_mm"],
        status=status,
        reason=reason,
        measurement=measurement,
        proximity=whole,
        patches=patches,
    )


def obligations(scene, pose, allowed, rules, measured=()):
    frames = scene.frames(pose)
    cached = {tuple(sorted((r["left"], r["right"]))): r for r in measured if "reason" in r}
    pairs = []
    for rule in rules:
        try:
            pairs.append(_check(scene, frames, pose, allowed, rule, cached))
        except (KernelError, ArithmeticError) as exc:
            pairs.append(
                dict(
                    index=rule["index"],
                    left=rule["left"],
                    right=rule["right"],
                    status="unknown",
                    reason="measurement_failed",
                    message=str(exc),
                )
            )
    samples = sum(len(p["stations_mm"]) for rule in rules for p in rule["patches"])
    return dict(
        kind="contacts",
        status=motion._status(pairs),
        pairs=pairs,
        pair_count=len(rules),
        station_count=samples,
        scope="pairs_and_sampled_patches" if samples else "pairs",
        complete=not any(
            p["status"] == "unknown"
            or p.get("proximity", {}).get("status") == "unknown"
            or any(not s.get("complete", False) for s in p.get("patches", ()))
            for p in pairs
        ),
    )


def check_contacts(
    assembly: Assembly | dict, contacts: list, *, positions: dict | None = None
) -> dict:
    """Require named pairs to touch or remain within a specified gap at one pose."""
    scene = assembly if isinstance(assembly, Assembly) else Assembly(assembly)
    raw = model.normalize_numbers(contacts, "contacts")
    allowed, required = parse_contacts(scene, raw)
    pose = scene.positions(positions)
    assembly_id = scene.summary(pose)["assembly_id"]
    pose_id = engine._identity({"assembly_id": assembly_id, "positions": pose})
    return dict(
        schema=SCHEMA,
        units="mm",
        versions=engine._versions(),
        assembly_id=assembly_id,
        pose_id=pose_id,
        positions=pose,
        request_id=engine._identity(raw),
        query_id=engine._identity([pose_id, raw]),
        **obligations(scene, pose, allowed, required),
    )
