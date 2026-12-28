"""Closed search inputs. Limits are absolute and discrete steps use decimal arithmetic."""

from __future__ import annotations

import math
from dataclasses import dataclass
from fractions import Fraction

from . import model
from .motion import _count

SCHEMA = "os-mech/repair/1"
MAX_VALUES = 4096
MAX_VARIABLES = 12


@dataclass(frozen=True)
class Variable:
    name: str
    start: float
    low: float
    high: float
    values: tuple[float, ...] | None
    probe: float

    @property
    def scale(self):
        return max(self.high, self.start) - min(self.low, self.start) or 1.0

    def contains(self, value):
        if self.values is None:
            return self.low <= value <= self.high
        return value in self.values

    def snap(self, value):
        if self.values is None:
            return min(self.high, max(self.low, value))
        return min(self.values, key=lambda x: (abs(x - value), x))

    def probes(self):
        if self.values is None:
            nearby = [self.snap(self.start + sign * self.probe) for sign in (1, -1)]
        else:
            above = next((v for v in self.values if v > self.start), self.high)
            below = next((v for v in reversed(self.values) if v < self.start), self.low)
            nearby = [above, below]
        return list(dict.fromkeys(x for x in [*nearby, self.high, self.low] if x != self.start))


def _grid(lo, hi, step, path):
    a, b, stride = (Fraction(str(x)) for x in (lo, hi, step))
    count, remainder = divmod(b - a, stride)
    if remainder:
        raise model.ModelError("invalid_step", path, "Step must divide the full declared range")
    _count(count + 1, path, 2, MAX_VALUES)
    return tuple(float(a + i * stride) for i in range(count + 1))


def _variable(name, value, start):
    path = "study.variables." + name
    obj = model._object(value, path)
    values = None
    if "values" in obj:
        model._fields(obj, path, ("values",))
        raw = model._array(obj["values"], path + ".values")
        _count(len(raw), path + ".values", 1, MAX_VALUES)
        values = tuple(sorted(model._literal(x, f"{path}.values[{i}]") for i, x in enumerate(raw)))
        lo, hi = values[0], values[-1]
    else:
        model._fields(obj, path, ("min", "max"), ("step", "probe"))
        lo, hi = (model._literal(obj[k], path + "." + k) for k in ("min", "max"))
        if lo >= hi:
            raise model.ModelError("invalid_range", path, "Expected min < max")
        if "step" in obj:
            if "probe" in obj:
                raise model.ModelError("invalid_step", path, "Use probe for continuous ranges")
            step = model._number(obj["step"], path + ".step", {}, True)
            values = _grid(lo, hi, step, path + ".step")
    if values is not None and len(values) != len(set(values)):
        raise model.ModelError("duplicate_value", path, "Values must be distinct at this scale")
    if not math.isfinite(max(hi, start) - min(lo, start)):
        raise model.ModelError("invalid_range", path, "Unrepresentable parameter range")
    probe = 0.0
    if values is None:
        probe = model._number(obj.get("probe", (hi - lo) / 16), path + ".probe", {}, True)
    return Variable(name, start, lo, hi, values, probe)


def parse(study, graph, parameters):
    item = model._document(
        study,
        "study",
        SCHEMA,
        ("variables",),
        ("budget", "target", "objectives", "preserve_bounds_mm", "robustness"),
    )
    raw = model._object(item["variables"], "study.variables")
    _count(len(raw), "study.variables", 1, MAX_VARIABLES)
    variables = {}
    for name in sorted(raw):
        if name not in graph["adjustable"]:
            code = "derived_parameter" if name in parameters else "unknown_parameter"
            raise model.ModelError(code, "study.variables." + name, "Expected an independent input")
        variables[name] = _variable(name, raw[name], parameters[name])
    budget = _count(item.get("budget", 32), "study.budget", 1, 256)
    if "preserve_bounds_mm" in item:
        path = "study.preserve_bounds_mm"
        if model._literal(item["preserve_bounds_mm"], path) < 0:
            raise model.ModelError("invalid_number", path, "Expected a nonnegative tolerance")
    if "robustness" in item:
        model._object(item["robustness"], "study.robustness")
    return variables, budget
