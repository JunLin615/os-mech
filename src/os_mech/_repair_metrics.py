"""Stable metric names for numeric observations, independent of check order."""

from __future__ import annotations

import math
from typing import NamedTuple

from . import model

# Never read requested limits (e.g. a seat's gap_mm interval) as measurements.
_FIELDS = {
    "clearance": ("gap_mm", "interference_mm3"),
    "keep_empty": ("gap_mm", "interference_mm3"),
    "keep_material": ("outside_mm3",),
    "inside": ("outside_mm3",),
    "interface": ("offset_mm", "angle_deg", "radius_error_mm"),
    "wall": ("minimum_observed_mm", "maximum_observed_mm"),
    "mate": (
        "angle_deg",
        "deviation_deg",
        "diametral_clearance_mm",
        "axis_offset_mm",
        "signed_gap_mm",
    ),
    "path": ("sample_min_gap_mm", "path_lower_bound_mm"),
    "small_edges": ("shortest_edge_mm",),
    "sampled_walls": ("thinnest_sample_mm",),
}
COSTS = ("changed_inputs", "material_change_mm3", "normalized_input_change", "bounds_change_mm")
SELECTORS = ("check", "kind", "part", "instance")


class Metric(NamedTuple):
    metric: str
    check: str | None = None
    kind: str | None = None
    part: str | None = None
    instance: str | None = None

    def describe(self):
        return {k: v for k, v in self._asdict().items() if v is not None}


def _reading(row, field):
    if (
        row.get("status") in ("error", "unknown")
        or row.get("measurement_status") in ("error", "unknown")
        or row.get("truncated")
        or row.get("unresolved")
        or row.get("unused_definition")
    ):
        return None
    if field in ("axis_offset_mm", "signed_gap_mm"):
        values = [point[field] for point in row.get("measurements", []) if field in point]
        return (max if field == "axis_offset_mm" else min)(values, default=None)
    if field == "sample_min_gap_mm":
        samples = row.get("samples", [])
        if all(s["status"] != "unknown" and "gap_mm" in s for s in samples):
            return min((s["gap_mm"] for s in samples), default=None)
        return None
    if field == "path_lower_bound_mm":
        if row.get("coverage") == "complete":
            return min((i["lower_bound_mm"] for i in row["intervals"]), default=None)
        return None
    if field == "shortest_edge_mm":
        return (row.get("shortest") or {}).get("length_mm")
    if field == "thinnest_sample_mm":
        return (row.get("thinnest") or {}).get("thickness_mm")
    number = row.get(field)
    return number if type(number) in (int, float) and math.isfinite(number) else None


def readings(report, volume, cost):
    """A missing observation is never zero, including after a failed rebuild."""
    values = {Metric("volume_mm3"): volume, **{Metric(k): cost.get(k) for k in COSTS}}
    for row in report.get("checks", []):
        kind = row["kind"]
        for field in _FIELDS.get(kind, ()):
            key = Metric(field, row.get("id"), kind, row.get("part"))
            if "instances" in row and kind in ("keep_empty", "keep_material", "inside"):
                measured = []
                for instance in row["instances"]:
                    value = _reading(instance, field)
                    values[key._replace(instance=instance["instance"])] = value
                    measured.append(value)
                reduce = min if field == "gap_mm" else max
                values[key] = reduce(measured) if measured and None not in measured else None
            else:
                values[key] = _reading(row, field)
    return values


def select(raw, baseline, path):
    """Reject selectors that would silently choose among repeated check IDs."""
    field = model._name(raw["metric"], path + ".metric")
    where = {k: model._name(raw[k], path + "." + k) for k in SELECTORS if k in raw}
    where.setdefault("instance", None)  # Default to a region's worst instance.
    if field not in ("volume_mm3", *COSTS) and not ("check" in where or "kind" in where):
        raise model.ModelError("missing_field", path, "Name a measured check or kind")
    matches = [
        key
        for key in baseline
        if key.metric == field and all(getattr(key, k) == v for k, v in where.items())
    ]
    if len(matches) != 1:
        code = "ambiguous_metric" if matches else "unknown_metric"
        raise model.ModelError(
            code, path, "Expected a unique measured metric. Inspect baseline metrics"
        )
    return matches[0]


def numbers(values):
    return [{**key.describe(), "value": value} for key, value in values.items()]


class Target(NamedTuple):
    key: Metric
    direction: str
    limit: float | None
    tolerance: float

    def evaluate(self, values):
        value = values.get(self.key)
        status = "unknown"
        margin = None
        if value is not None and self.limit is not None:
            margin = (value - self.limit) * (1 if self.direction == "minimum" else -1)
            if math.isfinite(margin):
                status = "pass" if margin >= -self.tolerance else "fail"
            else:
                margin = None
        return {
            **self.key.describe(),
            self.direction: self.limit,
            "value": value,
            "margin": margin,
            "tolerance": self.tolerance,
            "status": status,
        }


def target(raw, baseline):
    path = "study.target"
    item = model._object(raw, path)
    modes = ("minimum", "maximum", "increase_by", "decrease_by")
    model._fields(item, path, ("metric",), SELECTORS + modes)
    requested = [k for k in modes if k in item]
    if len(requested) != 1:
        raise model.ModelError("invalid_target", path, "Supply exactly one bound or change")
    key = select(item, baseline, path)
    mode = requested[0]
    limit = model._literal(item[mode], path + "." + mode)
    # Rounding allowance must never swallow the entire requested improvement.
    tolerance = min(1e-9, abs(limit) * 1e-12)
    if mode.endswith("_by"):
        if limit <= 0:
            raise model.ModelError(
                "invalid_number", path + "." + mode, "Expected a positive change"
            )
        sign = 1 if mode == "increase_by" else -1
        mode = "minimum" if sign == 1 else "maximum"
        start = baseline[key]
        if start is None:
            limit = None
        else:
            limit = model._literal(start + sign * limit, path)
            if limit == start:
                raise model.ModelError("precision", path, "Change too small at this scale")
            tolerance = min(tolerance, abs(limit) * 1e-12)
    return Target(key, mode, limit, tolerance)


def objectives(raw, baseline):
    result = {}
    for i, value in enumerate(model._array(raw, "study.objectives")):
        path = f"study.objectives[{i}]"
        item = model._object(value, path)
        model._fields(item, path, ("metric", "sense"), SELECTORS)
        key = select(item, baseline, path)
        if item["sense"] not in ("min", "max"):
            raise model.ModelError("invalid_sense", path + ".sense", "Expected min or max")
        if key in result:
            raise model.ModelError("duplicate_metric", path, "Duplicate objective")
        result[key] = item["sense"]
    return result
