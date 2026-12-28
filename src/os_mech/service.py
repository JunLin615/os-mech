"""A service procedure checked against the current inventory at every step."""

from __future__ import annotations

from . import engine, model
from .assembly import Assembly
from .planning import check_group_motion
from .project import instantiate

SCHEMA = "os-mech/service/1"
REPORT = "os-mech/service-report/1"
MAX_STEPS = 256
MAX_PAIRS = 100_000
_MOTION = ("approach", "direction", "minimum_mm", "segments", "refine", "seats", "proof")


def _names(raw, path, available, *, empty=True):
    names = set()
    for index, value in enumerate(model._array(raw, path, allow_empty=empty)):
        field = f"{path}[{index}]"
        name = model._name(value, field)
        if name in names:
            raise model.ModelError("duplicate_id", field, "Repeated inventory entry")
        if name not in available:
            raise model.ModelError("unknown_id", field, "Expected an occurrence or a prior step")
        names.add(name)
    return names


def _step(scene, step, index, known):
    path = f"steps[{index}]"
    obj = model._object(step, path)
    model._fields(
        obj,
        path,
        ("id", "moving", "direction", "approach"),
        ("requires", "descendants", *_MOTION[2:]),
    )
    name = model._new_id(obj, path, known)
    if type(obj["direction"]) is not str or obj["direction"] not in ("removal", "assembly"):
        raise model.ModelError(
            "invalid_direction", path + ".direction", "Expected assembly or removal"
        )
    descendants = obj.get("descendants", False)
    if type(descendants) is not bool:
        raise model.ModelError("invalid_type", path + ".descendants", "Expected a boolean")
    moving = _names(obj["moving"], path + ".moving", scene._nodes, empty=False)
    if descendants:
        for key in scene._order:
            if scene._nodes[key].get("parent") in moving:
                moving.add(key)
    required = model._object(obj.get("requires", {}), path + ".requires")
    model._fields(required, path + ".requires", (), ("present", "removed", "completed"))
    dependencies = {
        k: _names(
            required.get(k, ()),
            path + ".requires." + k,
            known if k == "completed" else scene._nodes,
        )
        for k in ("present", "removed", "completed")
    }
    if dependencies["present"] & dependencies["removed"]:
        raise model.ModelError(
            "conflicting_conditions", path + ".requires", "Conflicting inventory requirements"
        )
    known.add(name)
    return name, moving, dependencies, {k: obj[k] for k in _MOTION if k in obj}


def _run(scene, pose, step, removed, completed, budget):
    name, moving, dependencies, options = step
    removing = options["direction"] == "removal"
    missing = {
        "present": sorted((dependencies["present"] | (moving if removing else set())) & removed),
        "removed": sorted((dependencies["removed"] | (set() if removing else moving)) - removed),
        "completed": sorted(dependencies["completed"] - completed),
    }
    if any(missing.values()):
        return dict(status="fail", reason="unmet_preconditions", missing=missing)
    fixed = sorted(scene._nodes.keys() - removed - moving)
    absent = sorted(removed - moving)
    cost = len(moving) * len(fixed)
    if cost > budget:
        return dict(status="unknown", reason="pair_budget", needed_pairs=cost)
    request = {**options, "moving": sorted(moving), "fixed": fixed, "removed": absent}
    report = check_group_motion(scene, request, positions=pose)
    return dict(
        status="unknown" if report["status"] == "not_run" else report["status"],
        reason=report["reason"],
        motion=report,
    )


def check_service(subject: Assembly | dict, plan: dict, *, positions: dict | None = None) -> dict:
    """Replay rigid installation and removal steps with explicit inventory preconditions."""
    scene = instantiate(subject) if type(subject) is dict else subject
    if not isinstance(scene, Assembly):
        raise model.ModelError("unsupported_schema", "subject", "Service requires an assembly")
    pose = scene.positions(positions)
    raw = model.normalize_numbers(plan, "plan")
    spec = model._document(raw, "plan", SCHEMA, ("steps",), ("removed", "target_removed"))
    removed = _names(spec.get("removed", ()), "removed", scene._nodes)
    target = (
        _names(spec["target_removed"], "target_removed", scene._nodes)
        if "target_removed" in spec
        else None
    )
    initial = sorted(removed)
    items = model._array(spec["steps"], "steps")
    if len(items) > MAX_STEPS:
        raise model.ModelError("resource_limit", "steps", "Too many service operations")
    known = set()
    steps = [_step(scene, row, i, known) for i, row in enumerate(items)]
    records = []
    completed = set()
    blocked = None
    budget = MAX_PAIRS
    status, reason = "pass", "steps_completed"
    for step in steps:
        name, moving, _, options = step
        before = sorted(removed)
        if blocked:
            result = dict(status="not_run", reason="blocked", blocked_by=blocked["id"])
        else:
            result = _run(scene, pose, step, removed, completed, budget)
            budget -= result.get("motion", {}).get("pair_count", 0)
            if result["status"] == "pass":
                completed.add(name)
                if options["direction"] == "removal":
                    removed.update(moving)
                else:
                    removed.difference_update(moving)
            else:
                status, reason = result["status"], result["reason"]
                blocked = dict(
                    id=name,
                    reason=reason,
                    obstruction=result.get("motion", {}).get("first_obstruction"),
                )
        records.append(
            dict(
                id=name,
                direction=options["direction"],
                moving=sorted(moving),
                removed_before=before,
                removed_after=sorted(removed),
                **result,
            )
        )
    if not blocked and target is not None and removed != target:
        status, reason = "fail", "target_inventory_mismatch"
    base = scene.report(positions=pose)
    return dict(
        schema=REPORT,
        units="mm",
        versions=engine._versions(),
        assembly_id=base["assembly_id"],
        pose_id=base["pose_id"],
        positions=pose,
        plan_id=engine._identity(raw),
        query_id=engine._identity([base["pose_id"], raw]),
        status=status,
        reason=reason,
        scope="listed_moves_external_pairs",
        initial_removed=initial,
        final_removed=sorted(removed),
        target_removed=None if target is None else sorted(target),
        steps=records,
        completed_steps=len(completed),
        first_problem=blocked,
        pair_count=MAX_PAIRS - budget,
    )
