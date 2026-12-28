"""Explicit material section criteria supplied independently of the design."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

from . import model

if TYPE_CHECKING:
    from .engine import Part


def resolve_pack(value: dict) -> dict:
    """Validate pack identity and assumptions. The caller resolves the standard check list."""
    doc = model._document(value, "", "os-mech/rules/1", ("id", "revision", "assumptions", "checks"))
    for key in ("id", "revision"):
        model._name(doc[key], key)
    assumptions = [
        model._name(text, f"assumptions[{i}]")
        for i, text in enumerate(model._array(doc["assumptions"], "assumptions"))
    ]
    return {**doc, "assumptions": assumptions}


def resolve_wall(value: dict, path: str) -> dict:
    model._fields(
        value,
        path,
        ("id", "kind", "start", "end", "interval_count", "minimum_mm"),
        ("maximum_mm",),
    )
    result = dict(value)
    for key in ("start", "end"):
        result[key] = model._vector(value[key], f"{path}.{key}", {}, 3)
    length = math.dist(result["start"], result["end"])
    if length == 0 or not math.isfinite(length):
        raise model.ModelError("invalid_probe", path, "Expected a positive finite segment length")
    count = model._scalar(value["interval_count"], f"{path}.interval_count")
    if type(count) is not int or count < 1:
        raise model.ModelError(
            "invalid_count", f"{path}.interval_count", "Expected a positive integer"
        )
    result["interval_count"] = count
    low = model._literal(value["minimum_mm"], f"{path}.minimum_mm")
    if low < 0:
        raise model.ModelError(
            "invalid_number", f"{path}.minimum_mm", "Expected a nonnegative minimum"
        )
    result["minimum_mm"] = low
    if "maximum_mm" in result:
        high = model._literal(value["maximum_mm"], f"{path}.maximum_mm")
        if high < low:
            raise model.ModelError(
                "invalid_range", f"{path}.maximum_mm", "Maximum is below minimum"
            )
        result["maximum_mm"] = high
    return result


def wall_check(part: Part, check: dict) -> dict:
    """Measure every traversed material interval. Empty space cannot pass a wall requirement."""
    from .sections import material_intervals

    probe = material_intervals(part, check["start"], check["end"])
    return _wall_result(check, probe)


def _wall_result(check: dict, probe: dict) -> dict:
    record = {**check, "measurement": probe}
    if probe["status"] == "unknown":
        return {**record, "status": "unknown", "reason": probe["reason"]}
    intervals = probe["intervals"]
    if len(intervals) != check["interval_count"]:
        return {**record, "status": "fail", "reason": "material_count_mismatch"}
    measured = [i["thickness_mm"] for i in intervals]
    record.update(minimum_observed_mm=min(measured), maximum_observed_mm=max(measured))
    low = check["minimum_mm"]
    limits = [(low, min(measured) - low, "wall_too_thin")]
    if "maximum_mm" in check:
        high = check["maximum_mm"]
        limits.append((high, high - max(measured), "wall_too_thick"))
    # Thickness is a difference of parameters measured from the start.
    # Remote endpoints can round a sub-limit interval up to the exact limit.
    scales = (*probe["start"], *probe["end"], probe["length_mm"])
    resolution = 16 * max(map(math.ulp, scales))
    uncertain = False
    for limit, margin, code in limits:
        slack = min(1e-9, limit * 1e-11)
        if margin < -max(slack, resolution):
            return {**record, "status": "fail", "reason": code}
        if resolution > slack and abs(margin) <= resolution:
            uncertain = True
    if uncertain:
        return {
            **record,
            "status": "unknown",
            "reason": "probe_precision",
            "resolution_mm": resolution,
        }
    return {**record, "status": "pass", "reason": "wall_within_limits"}
