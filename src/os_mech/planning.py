"""Rigid tool access, group motion and reversible assembly orders."""

from __future__ import annotations

import math
from functools import cached_property

from . import engine, model, motion
from .assembly import Assembly
from .errors import KernelError
from .frames import Frame, _triple


def _nonnegative(value, path):
    x = model._literal(value, path)
    if x < 0:
        raise model.ModelError("invalid_number", path, "Expected a nonnegative length")
    return x


def _approach(raw, path):
    raw = model._scalar(raw, path)
    if type(raw) in (list, tuple):
        raw = {"offset": raw}
    item = model._object(raw, path)
    model._fields(item, path, ("offset",), ("pivot", "axis", "angle_deg"))
    offset = _triple(item["offset"], path + ".offset")
    angle = model._literal(item.get("angle_deg", 0), path + ".angle_deg")
    axis = _triple(item.get("axis", [0, 0, 1]), path + ".axis")
    pivot = _triple(item.get("pivot", [0, 0, 0]), path + ".pivot")
    if not any(offset) and not angle:
        raise model.ModelError("zero_path", path, "Supply a nonzero displacement or rotation")
    if abs(math.hypot(*axis) - 1) > 1e-9:
        raise model.ModelError("invalid_axis", path + ".axis", "Expected a unit axis")
    return {"offset": list(offset), "pivot": list(pivot), "axis": list(axis), "angle_deg": angle}


def _controls(settings):
    return {
        "minimum_mm": _nonnegative(settings.get("minimum_mm", 0), "minimum_mm"),
        "segments": motion._count(
            settings.get("segments", 4), "segments", 1, motion.MAX_SAMPLES - 1
        ),
        "refine": motion._count(settings.get("refine", 6), "refine", 0, motion.MAX_REFINE),
    }


def _corners(box):
    from itertools import product

    return product(*zip(box["min"], box["max"], strict=True))


def _displacement(path, fraction):
    """World transform from the installed pose, shared by all members."""
    if not path["angle_deg"]:
        return Frame(tuple(d * fraction for d in path["offset"]))
    turn = Frame.axis_angle(path["axis"], path["angle_deg"] * fraction)
    pivot = path["pivot"]
    delta = [
        math.fsum((d * fraction, p, -q))
        for d, p, q in zip(path["offset"], pivot, turn.direction(pivot), strict=True)
    ]
    return Frame(tuple(delta), turn.x, turn.z)


class _Travel:
    """Parameter u=1 gives the installed pose. All other geometry stays fixed."""

    def __init__(self, shape, path, noise):
        self.body = shape
        self.path = path
        self.noise = noise
        self.obstacle = None

    @cached_property
    def radius(self):
        from ._surfaces import bounds

        return max(math.dist(self.path["pivot"], p) for p in _corners(bounds(self.body)))

    def motion_bound(self, name, start, end):
        if name == "stationary":
            return 0.0
        fraction = abs(end["u"] - start["u"])
        distance = fraction * math.hypot(*self.path["offset"])
        rotation = min(2.0, math.radians(abs(self.path["angle_deg"])) * fraction)
        return distance + rotation * self.radius + self._pose_noise(name, start)

    def _pose_noise(self, name, pose):
        path = self.path
        extent = max(self.radius, math.hypot(*path["pivot"]), math.hypot(*path["offset"]), 1.0)
        margin = self.noise + 64 * (
            math.ulp(extent) + self.radius * math.radians(math.ulp(abs(path["angle_deg"])))
        )
        if not math.isfinite(margin):
            raise KernelError("travel_precision", "Unrepresentable tool coordinates")
        return margin

    def _frame_at(self, pose):
        return _displacement(self.path, 1.0 - pose["u"])

    def _shape_at(self, name, pose):
        from ._placement import place

        if name == "stationary":
            return self.obstacle
        if pose["u"] == 1.0:
            return self.body
        return place(self.body, self._frame_at(pose).to_dict())


def _route(travel, obstacle, controls, *, removal=False, prior_samples=None, pose_key=None):
    travel.obstacle = obstacle
    check = {
        **controls,
        "left": "moving",
        "right": "stationary",
        "start": {"u": 1.0 if removal else 0.0},
        "end": {"u": 0.0 if removal else 1.0},
    }
    return motion._path(
        travel, check, check["start"], prior_samples=prior_samples, pose_key=pose_key
    )


def _route_summary(result):
    record = {k: result[k] for k in ("status", "coverage", "reason", "witness") if k in result}
    record.update(sample_count=len(result["samples"]), interval_count=len(result["intervals"]))
    if result["status"] == "pass":
        record["lower_bound_mm"] = min(item["lower_bound_mm"] for item in result["intervals"])
    if result["status"] == "unknown":
        record["unresolved"] = [i for i in result["intervals"] if i["status"] != "bounded"][:8]
    return record


def _check_route(travel, obstacle, controls):
    return _route_summary(_route(travel, obstacle, controls))


def check_group_motion(subject, request, *, positions=None):
    """Check one specified rigid insertion or its reverse at a frozen assembly pose.

    Partition all instances into moving, fixed and already removed. Optional named
    seats apply only at the installed endpoint. See the group-motion guide.
    """
    from ._group_motion import evaluate
    from .project import instantiate

    if type(subject) is dict:
        subject = instantiate(subject)
    if not isinstance(subject, Assembly):
        raise model.ModelError("unsupported_schema", "subject", "Group motion needs an assembly")
    return evaluate(subject, request, positions)


def _world(subject, positions):
    if isinstance(subject, engine.Part):
        if positions is not None and model._object(positions, "positions"):
            raise model.ModelError("unknown_joint", "positions", "A part has no joints")
        return {"part": subject._shape}, 0.0, subject.design_id
    if not isinstance(subject, Assembly):
        raise model.ModelError("unsupported_schema", "subject", "Expected Part or Assembly")
    pose = subject.positions(positions)
    frames = subject.frames(pose)
    from ._placement import place

    parts = {
        key: place(subject._parts[subject._nodes[key]["part"]]._shape, frame.to_dict())
        for key, frame in frames.items()
    }
    return (
        parts,
        max(subject._pose_noise(key, pose) for key in frames),
        subject.report(positions=pose)["pose_id"],
    )


def check_tool(subject, request, *, positions=None):
    """Sweep a separately supplied tool or holder against every installed solid."""
    from .project import instantiate

    obj = model._object(request, "tool")
    model._fields(obj, "tool", ("id", "design", "approach"), ("minimum_mm", "segments", "refine"))
    name = model._name(obj["id"], "tool.id")
    path = _approach(obj["approach"], "tool.approach")
    controls = _controls(obj)
    if type(subject) is dict:
        subject = instantiate(subject)
    tool = engine.build(obj["design"])
    shapes, noise, target = _world(subject, positions)
    travel = _Travel(tool._shape, path, noise)
    checks = [
        {"instance": key, **_check_route(travel, shape, controls)} for key, shape in shapes.items()
    ]
    return {
        "schema": "os-mech/tool-report/1",
        "id": name,
        "kind": "tool_access",
        "units": "mm",
        "subject_id": target,
        "tool_id": tool.design_id,
        "approach": path,
        **controls,
        "status": motion._status(checks),
        "pairs": checks,
    }


def _automatic(shapes, minimum):
    from ._surfaces import bounds

    boxes = [bounds(shape) for shape in shapes.values()]
    span = [
        max(b["max"][i] for b in boxes) - min(b["min"][i] for b in boxes) + minimum + 1
        for i in range(3)
    ]
    return [
        [sign * d if k == i else 0.0 for k, d in enumerate(span)]
        for i in (2, 0, 1)
        for sign in (1, -1)
    ]


def plan_assembly(subject, request=None, *, positions=None):
    """Search reversible single-body approaches by removing accessible instances."""
    from .project import instantiate

    obj = model._object({} if request is None else request, "sequence")
    model._fields(
        obj, "sequence", (), ("approaches", "minimum_mm", "segments", "refine", "max_checks")
    )
    controls = _controls(obj)
    budget = motion._count(obj.get("max_checks", 2000), "max_checks", 1, 100000)
    if type(subject) is dict:
        subject = instantiate(subject)
    if not isinstance(subject, Assembly):
        raise model.ModelError("unsupported_schema", "subject", "Sequence requires an assembly")
    shapes, noise, target = _world(subject, positions)
    automatic = "approaches" not in obj
    options = {}
    if automatic:
        default = _automatic(shapes, controls["minimum_mm"])
        raw = dict.fromkeys(shapes, default)
    else:
        raw = model._object(obj["approaches"], "approaches")
        if not raw:
            raise model.ModelError("missing_field", "approaches", "Supply a movable instance")
    for name, choices in raw.items():
        if name not in shapes:
            raise model.ModelError("unknown_instance", "approaches." + name, "No such instance")
        options[name] = [
            _approach(v, f"approaches.{name}[{i}]")
            for i, v in enumerate(model._array(choices, "approaches." + name))
        ]
    fixed = sorted(shapes.keys() - options.keys())
    remaining = set(shapes)
    removed = []
    cache = {}
    # In a fresh pass, a removed body can no longer block another route.
    # Translating one rigid part at a time makes the feasibility test monotone.
    status = "pass"
    stop = None
    while remaining.difference(fixed):
        blockers = []
        unresolved = False
        chosen = None
        for name in sorted(remaining.intersection(options)):
            for i, approach in enumerate(options[name]):
                proof = {}
                travel = _Travel(shapes[name], approach, noise)
                for other in sorted(remaining - {name}):
                    key = (name, i, other)
                    if key not in cache:
                        if len(cache) >= budget:
                            stop = "path_budget"
                            break
                        cache[key] = _check_route(travel, shapes[other], controls)
                    evidence = cache[key]
                    proof[other] = evidence
                    if evidence["status"] == "fail":
                        break
                if stop:
                    break
                states = {p["status"] for p in proof.values()}
                if "fail" not in states and "unknown" not in states:
                    chosen = {"instance": name, "approach": approach, "checked": proof}
                    break
                if "fail" not in states:
                    unresolved = True
                blockers.append(
                    {
                        "instance": name,
                        "choice": i,
                        "blocked_by": {k: v for k, v in proof.items() if v["status"] != "pass"},
                    }
                )
            if chosen or stop:
                break
        if not chosen:
            status = "unknown" if unresolved or stop or automatic else "fail"
            stop = stop or ("unresolved" if unresolved else "no_listed_order")
            break
        remaining.remove(chosen["instance"])
        removed.append(chosen)
    return {
        "schema": "os-mech/sequence/1",
        "kind": "assembly_sequence",
        "units": "mm",
        "status": status,
        "subject_id": target,
        "automatic": automatic,
        "fixed": fixed,
        "order": list(reversed(removed)) if status == "pass" else [],
        "planned_removals": removed,
        "remaining": sorted(remaining.difference(fixed)),
        "path_checks": len(cache),
        "reason": stop or "clear",
        "blockers": blockers if stop else [],
        "approaches": options,
        **controls,
    }
