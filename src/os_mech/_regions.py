"""Explicit occupied, protected and design-volume checks using regularized solids."""

import math

from . import engine, model
from ._changes import _pieces
from ._kernel import _boolean, _occt_errors, _solids, measure, volume
from .errors import KernelError


def _inside(subject, container):
    with _occt_errors("containment_failed"):
        outside = _pieces(subject, container)
        common = math.fsum(volume(s) for s in _solids(_boolean("common", subject, container)))
        total = volume(subject)
        missing = math.fsum(p["volume_mm3"] for p in outside)
        if abs(missing + common - total) > 1e-8 * total:
            raise KernelError("inconsistent_volume", "Could not account for protected stock")
        return {
            "status": "fail" if outside else "pass",
            "outside_mm3": missing,
            "pieces": outside,
            "tested_mm3": total,
        }


def check_region(shapes, rule, path, noise):
    from .planning import _nonnegative

    name = model._name(model._required(rule, "id", path), path + ".id")
    kind = model._required(rule, "kind", path)
    if kind not in ("keep_material", "keep_empty", "inside"):
        raise model.ModelError(
            "unsupported_check", path + ".kind", "Expected keep_material, keep_empty or inside"
        )
    optional = ("instance", "minimum_mm") if kind == "keep_empty" else ("instance",)
    model._fields(rule, path, ("id", "kind", "region"), optional)
    target = rule.get("instance")
    if "instance" in rule:
        if model._name(target, path + ".instance") not in shapes:
            raise model.ModelError("unknown_instance", path + ".instance", "No such instance")
    elif len(shapes) > 1 and kind == "keep_material":
        raise model.ModelError(
            "missing_field", path + ".instance", "Name the body that must retain the material"
        )
    minimum = _nonnegative(rule.get("minimum_mm", 0), path + ".minimum_mm")
    selected = shapes if target is None else {target: shapes[target]}
    region = engine.build(rule["region"])
    checks = []
    for key, shape in selected.items():
        if kind == "keep_empty":
            row = engine._clearance_result({"minimum_mm": minimum}, measure(shape, region._shape))
            if (
                row["status"] == "pass"
                and noise > engine.CONTACT_GUARD_MM
                and row["gap_mm"] - minimum <= noise
            ):
                row.update(status="unknown", reason="placement_precision")
        elif noise > engine.CONTACT_GUARD_MM:
            row = {"status": "unknown", "reason": "placement_precision"}
        elif kind == "keep_material":
            row = _inside(region._shape, shape)
        else:
            row = _inside(shape, region._shape)
        checks.append({"instance": key, **row})
    from .motion import _status

    return {
        "id": name,
        "kind": kind,
        "region_id": region.design_id,
        "status": _status(checks),
        "instances": checks,
    }
