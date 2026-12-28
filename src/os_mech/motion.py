"""Static clearance and bounded, joint-linear paths for explicit instance pairs."""

from __future__ import annotations

import math
from collections import deque
from copy import deepcopy
from itertools import pairwise
from typing import TYPE_CHECKING

from . import engine, model
from .errors import KernelError

if TYPE_CHECKING:
    from .kinematics import Mechanism

MAX_SAMPLES = 4097
MAX_REFINE = 24


def _count(value: object, path: str, minimum: int, maximum: int) -> int:
    value = model._scalar(value, path)
    if type(value) is not int or value < minimum:
        raise model.ModelError("invalid_number", path, f"Expected an integer >= {minimum}")
    if value > maximum:
        raise model.ModelError("resource_limit", path, f"Maximum is {maximum}")
    return value


def _path_fields(mechanism: Mechanism, check: dict, path: str) -> dict:
    result = {
        "segments": _count(check["segments"], f"{path}.segments", 1, MAX_SAMPLES - 1),
        "refine": _count(check.get("refine", 0), f"{path}.refine", 0, MAX_REFINE),
    }
    for key in ("start", "end"):
        location = f"{path}.{key}"
        explicit = model._object(check[key], location)
        if not explicit:
            raise model.ModelError("path_joints", location, "Specify at least one joint")
        pose = mechanism.positions(explicit, path=location)
        # Only explicitly specified coordinates belong to the fixed requirements.
        result[key] = {name: pose[name] for name in explicit}
    if result["start"].keys() != result["end"].keys():
        raise model.ModelError("path_joints", f"{path}.end", "Use the same joints as start")
    return result


def resolve_requirements(mechanism: Mechanism, requirements: dict) -> dict:
    """Validate the complete document before any geometry checks."""
    doc = model._document(requirements, "", "os-mech/assembly-requirements/1", ("checks",))
    instances = mechanism.instances
    seen = set()
    checks = []
    for i, raw in enumerate(model._array(doc["checks"], "checks")):
        path = f"checks[{i}]"
        obj = model._object(raw, path)
        name = model._new_id(obj, path, seen)
        seen.add(name)
        kind = model._required(obj, "kind", path)
        if type(kind) is not str or kind not in ("clearance", "path"):
            raise model.ModelError(
                "unsupported_check", f"{path}.kind", "Expected clearance or path"
            )
        common = ("id", "kind", "left", "right", "minimum_mm")
        if kind == "path":
            model._fields(obj, path, (*common, "start", "end", "segments"), ("refine",))
        else:
            model._fields(obj, path, common)
        for key in ("left", "right"):
            instance = model._name(obj[key], f"{path}.{key}")
            if instance not in instances:
                raise model.ModelError(
                    "unknown_instance", f"{path}.{key}", f"No instance named {instance!r}"
                )
        if obj["left"] == obj["right"]:
            raise model.ModelError("invalid_pair", f"{path}.right", "Expected distinct instances")
        minimum = model._literal(obj["minimum_mm"], f"{path}.minimum_mm")
        if minimum < 0:
            raise model.ModelError(
                "invalid_number", f"{path}.minimum_mm", "Minimum must be nonnegative"
            )
        check = {**obj, "minimum_mm": minimum}
        if kind == "path":
            check.update(_path_fields(mechanism, obj, path))
        checks.append(check)
    return {**doc, "checks": checks}


def _status(records: list[dict]) -> str:
    statuses = {record["status"] for record in records}
    return next((s for s in ("fail", "unknown", "pass") if s in statuses), "not_run")


def _error(exc: KernelError) -> dict:
    return {"code": exc.code, "message": str(exc), "feature": exc.feature}


def _measure(mechanism: Mechanism, check: dict, pose: dict) -> dict:
    from . import _kernel

    try:
        left = mechanism._shape_at(check["left"], pose)
        right = mechanism._shape_at(check["right"], pose)
        measurement = _kernel.measure(left, right)
        noise = sum(mechanism._pose_noise(check[key], pose) for key in ("left", "right"))
    except KernelError as exc:
        return {"status": "unknown", "reason": "measurement_failed", "error": _error(exc)}
    reason = engine._verdict(measurement, check["minimum_mm"])
    if reason == "common_interior":
        proof = measurement["contact_evidence"]
        margin = min(proof["boundary_distances_mm"]) - proof["guard_mm"]
        if not 0 <= noise < margin:
            return {**measurement, "status": "unknown", "reason": "placement_precision"}
    if reason == "unresolved_contact" and engine._valid_contact(measurement):
        proof = measurement["contact_evidence"]
        # The sum covers two pose chains, each contributing one support.
        if proof["method"] == "sphere_plane" and not 0 <= noise <= 2 * proof["limit_mm"]:
            return {**measurement, "status": "unknown", "reason": "placement_precision"}
    if (
        reason == "clear"
        and noise > engine.CONTACT_GUARD_MM
        and measurement["gap_mm"] - check["minimum_mm"] <= noise
    ):
        return {**measurement, "status": "unknown", "reason": "placement_precision"}
    status = {"clear": "pass", "unresolved_contact": "unknown"}.get(reason, "fail")
    return {**measurement, "status": status, "reason": reason}


def _coordinate(start: float, end: float, t: float) -> float:
    # Keep the endpoints exact and avoid overflow for large, opposite coordinates.
    if t == 0 or start == end:
        return start
    if t == 1:
        return end
    if start < 0 < end or end < 0 < start:
        return (1 - t) * start + t * end
    return min(max(start, end), max(min(start, end), start + t * (end - start)))


def _motion(mechanism: Mechanism, check: dict, a: dict, b: dict) -> float:
    left = mechanism.motion_bound(check["left"], a, b)
    right = mechanism.motion_bound(check["right"], a, b)
    if left < 0 or right < 0 or not math.isfinite(left + right):
        raise KernelError("motion_bound_failed", "Expected finite nonnegative motion bounds")
    return left + right


def _interval(mechanism: Mechanism, check: dict, a: dict, b: dict, mid: dict) -> dict:
    """Bound each half from its adjacent measured endpoint, without sampling mid."""
    status = _status([a, b])
    if status != "pass":
        endpoint = next(s for s in (a, b) if s["status"] == status)
        return {
            "status": "failed" if status == "fail" else "unresolved",
            "reason": endpoint["reason"],
        }
    try:
        first = _motion(mechanism, check, a["positions"], mid)
        second = _motion(mechanism, check, mid, b["positions"])
    except KernelError as exc:
        return {"status": "unresolved", "reason": "bound_failed", "error": _error(exc)}

    lower = max(0.0, min(a["gap_mm"] - first, b["gap_mm"] - second))
    # A lower bound of zero alone cannot rule out contact or penetration.
    clear = lower >= check["minimum_mm"] and lower > engine.CONTACT_GUARD_MM
    return {
        "status": "bounded" if clear else "unresolved",
        "reason": "motion_bound" if clear else "insufficient_bound",
        "half_motion_mm": [first, second],
        "lower_bound_mm": lower,
    }


def _path(mechanism: Mechanism, check: dict, current: dict) -> dict:
    start, end = {**current, **check["start"]}, {**current, **check["end"]}

    def pose(t: float) -> dict:
        return {key: _coordinate(value, end[key], t) for key, value in start.items()}

    def sample(t: float, positions: dict) -> dict:
        return {"t": t, "positions": positions, **_measure(mechanism, check, positions)}

    n = check["segments"]
    samples = [sample(i / n, pose(i / n)) for i in range(n + 1)]
    failed = _status(samples) == "fail"
    pending = deque((a, b, 0) for a, b in pairwise(samples))
    intervals = []
    while pending:
        a, b, depth = pending.popleft()
        t = (a["t"] + b["t"]) / 2
        mid = pose(t)
        evidence = _interval(mechanism, check, a, b, mid)
        if evidence["status"] == "unresolved" and depth < check["refine"]:
            if failed:
                evidence["stop"] = "witness_found"
            elif len(samples) >= MAX_SAMPLES:
                evidence["stop"] = "sample_limit"
            else:
                middle = sample(t, mid)
                samples.append(middle)
                failed = middle["status"] == "fail"
                pending.extend(((a, middle, depth + 1), (middle, b, depth + 1)))
                continue
        intervals.append({"t0": a["t"], "t1": b["t"], "depth": depth, **evidence})

    samples.sort(key=lambda s: s["t"])
    intervals.sort(key=lambda i: i["t0"])
    complete = all(i["status"] == "bounded" for i in intervals)
    result = {
        "samples": samples,
        "sampled_status": _status(samples),
        "intervals": intervals,
        "coverage": "complete" if complete else "partial",
    }
    if failed:
        witness = next(s for s in samples if s["status"] == "fail")
        return {
            **result,
            "status": "fail",
            "reason": witness["reason"],
            "witness": deepcopy(witness),
        }
    if complete:
        return {**result, "status": "pass", "reason": "path_clear"}
    if any(i.get("stop") == "sample_limit" for i in intervals):
        return {
            **result,
            "status": "unknown",
            "reason": "sample_limit",
            "sample_limit": MAX_SAMPLES,
        }
    reason = next(
        (s["reason"] for s in samples if s["status"] == "unknown"), "unresolved_intervals"
    )
    return {**result, "status": "unknown", "reason": reason}


def evaluate(
    mechanism: Mechanism, requirements: dict | None, positions: dict | None = None
) -> dict:
    """Evaluate only the specified pairs, preserving both samples and interval coverage."""
    current = mechanism.positions(positions)
    if requirements is None:
        return {"status": "not_run", "checks": [], "requirements_id": None}
    criteria = resolve_requirements(mechanism, requirements)
    checks = []
    for check in criteria["checks"]:
        method = _path if check["kind"] == "path" else _measure
        checks.append({**check, **method(mechanism, check, current)})
    return {
        "status": _status(checks),
        "checks": checks,
        "requirements_id": engine._identity(criteria),
    }
