"""Check temporary, world-fixed solids against selected instances at one assembly pose."""

import math
from copy import copy
from dataclasses import dataclass
from functools import cache

from . import engine, model, motion
from .assembly import Assembly
from .errors import KernelError
from .frames import resolve_frame
from .planning import _corners, _nonnegative


def _resolve(scene, gauges):
    """Validate the complete request and keep geometry out of the result packet."""
    checks, designs, seen = [], {}, set()
    for i, raw in enumerate(model._array(gauges, "gauges")):
        path = f"gauges[{i}]"
        row = model._object(raw, path)
        model._fields(row, path, ("id", "design", "frame", "minimum_mm"), ("instances",))
        name = model._new_id(row, path, seen)
        seen.add(name)
        design = model._resolve(row["design"], None, path + ".design")
        design_id = engine._identity(design)
        designs[design_id] = design
        check = {
            "id": name,
            "design_id": design_id,
            "frame": resolve_frame(row["frame"], path + ".frame", {}),
            "minimum_mm": _nonnegative(row["minimum_mm"], path + ".minimum_mm"),
        }
        if "instances" in row:
            targets = {}
            key = path + ".instances"
            for j, value in enumerate(model._array(row["instances"], key)):
                loc = f"{key}[{j}]"
                target = model._name(value, loc)
                if target not in scene._nodes:
                    raise model.ModelError("unknown_instance", loc, f"No instance named {target!r}")
                if target in targets:
                    raise model.ModelError("duplicate_id", loc, "Duplicate gauge target")
                targets[target] = None
            check["instances"] = list(targets)
        checks.append(check)
    return checks, designs


@dataclass(frozen=True, slots=True)
class _Body:
    shape: object
    noise: float
    box: list | None


def _body(shape, noise, accelerate):
    if not math.isfinite(noise):
        raise KernelError("placement_failed", "Unrepresentable placement precision")
    box = None
    if accelerate:
        from ._gauge_bounds import padded_box

        try:
            box = padded_box(shape, noise)
        except KernelError:
            pass  # A failed broad phase still permits a direct measurement.
    return _Body(shape, noise, box)


def _separation(a, b):
    """Separation on any one axis is a lower bound on Euclidean distance."""
    if a is None or b is None:
        return 0.0
    gap = max(max(x - hi, lo - y) for (lo, hi), (x, y) in zip(a, b, strict=True))
    return math.nextafter(gap, -math.inf) if math.isfinite(gap) else 0.0


def _one(gauge, target, minimum):
    from . import _kernel

    lower = _separation(gauge.box, target.box)
    if lower > minimum + engine.CONTACT_GUARD_MM:
        return {
            "status": "pass",
            "method": "aabb",
            "minimum_mm": minimum,
            "reason": "separated_bounds",
            "lower_bound_mm": lower,
        }
    measurement = _kernel.measure(gauge.shape, target.shape)
    row = engine._clearance_result({"method": "exact", "minimum_mm": minimum}, measurement)
    noise = gauge.noise + target.noise
    if (
        row["status"] == "pass"
        and noise > engine.CONTACT_GUARD_MM
        and row["gap_mm"] - minimum <= noise
    ):
        row.update(status="unknown", reason="placement_precision")
    return row


def _unknown(exc, minimum):
    return {
        "method": "exact",
        "minimum_mm": minimum,
        "status": "unknown",
        "reason": "measurement_failed",
        "error": motion._error(exc),
    }


def _evaluate(scene, pose, checks, designs, accelerate):
    from . import _kernel
    from ._placement import place
    from ._surfaces import bounds

    @cache
    def target(name):
        return _body(scene._shape_at(name, pose), scene._pose_noise(name, pose), accelerate)

    @cache
    def local(design_id):
        shape = _kernel.build(designs[design_id])
        extent = max(math.hypot(*point) for point in _corners(bounds(shape)))
        return shape, extent

    results = []
    for check in checks:
        names = check.get("instances", scene._nodes)
        frame = check["frame"]
        minimum = check["minimum_mm"]
        try:
            shape, extent = local(check["design_id"])
            # Keep local size and translation separate even when the two cancel.
            noise = 64 * math.ulp(max(1.0, extent + math.hypot(*frame["origin"])))
            gauge = _body(place(shape, frame), noise, accelerate)
        except KernelError as exc:
            rows = [{"instance": name, **_unknown(exc, minimum)} for name in names]
        else:
            rows = []
            for name in names:
                try:
                    evidence = _one(gauge, target(name), minimum)
                except KernelError as exc:
                    evidence = _unknown(exc, minimum)
                rows.append({"instance": name, **evidence})
        results.append({**check, "status": motion._status(rows), "instances": rows})
    return results


def check_gauges(
    assembly: Assembly | dict,
    gauges: list[dict],
    *,
    positions: dict | None = None,
    accelerate: bool = True,
) -> dict:
    """Test each temporary design in world coordinates. Omit instances to check all."""
    if type(accelerate) is not bool:
        raise model.ModelError("invalid_option", "accelerate", "Expected a boolean")
    if type(assembly) is dict:
        scene = Assembly(assembly)
    elif isinstance(assembly, Assembly):
        # Pose precision uses a lazy part-radius cache. Keep even that cache query-local.
        scene = copy(assembly)
        scene._balls = assembly._balls.copy()
    else:
        raise model.ModelError("invalid_type", "assembly", "Expected an Assembly or its document")
    pose = scene.positions(positions)
    checks, designs = _resolve(scene, gauges)
    source = {"assembly_id": scene._assembly_id, "positions": pose}
    query = {
        "schema": "os-mech/gauge-report/1",
        "units": "mm",
        "versions": engine._versions(),
        "pose_id": engine._identity(source),
        "requirements_id": engine._identity(checks),
        "accelerate": accelerate,
    }
    results = _evaluate(scene, pose, checks, designs, accelerate)
    counts = {"aabb": 0, "exact": 0}
    unknown = 0
    for check in results:
        for row in check["instances"]:
            counts[row["method"]] += 1
            unknown += row["status"] == "unknown"
    return {
        **source,
        **query,
        "query_id": engine._identity(query),
        "status": motion._status(results),
        "complete": not unknown,
        "pair_count": sum(counts.values()),
        "narrow_count": counts["exact"],
        "culled_count": counts["aabb"],
        "unresolved_count": unknown,
        "checks": results,
    }
