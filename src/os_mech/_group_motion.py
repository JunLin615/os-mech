"""One explicitly staged rigid group against the complete fixed inventory."""

from __future__ import annotations

import math
from collections import Counter

from . import engine, model, motion
from ._seating import resolve_seats, verify_seat
from ._straight_motion import straight_route, swept_gap
from .errors import KernelError
from .planning import _approach, _controls, _displacement, _route, _route_summary, _Travel


def _inventory(scene, obj):
    descendants = obj.get("descendants", False)
    if type(descendants) is not bool:
        raise model.ModelError("invalid_type", "descendants", "Expected a boolean")
    occupied = set()
    groups = {}
    for role in ("moving", "fixed", "removed"):
        raw = obj.get(role, [])
        members = groups[role] = set()
        if role != "moving" and type(raw) in (list, tuple) and not raw:
            continue
        for i, item in enumerate(model._array(raw, role)):
            path = f"{role}[{i}]"
            name = model._name(item, path)
            if name not in scene._nodes:
                raise model.ModelError("unknown_instance", path, f"No instance named {name!r}")
            if name in occupied:
                raise model.ModelError("duplicate_id", path, f"Repeated instance {name!r}")
            occupied.add(name)
            members.add(name)
    moving = groups["moving"]
    roots = sorted(moving)
    if descendants:
        # Parents precede children. A removed member cuts the link to its children.
        for name in scene._order:
            if scene._nodes[name].get("parent") in moving and name not in groups["removed"]:
                if name in groups["fixed"]:
                    raise model.ModelError(
                        "invalid_group", "fixed", f"{name!r} moves with a parent"
                    )
                moving.add(name)
    missing = sorted(scene._nodes.keys() - occupied - moving)
    if missing:
        raise model.ModelError("incomplete_inventory", "group", f"Unassigned instances: {missing}")
    return {
        "roots": roots,
        "descendants": descendants,
        **{role: sorted(names) for role, names in groups.items()},
    }


def _resolve(scene, request):
    obj = model._object(request, "group")
    model._fields(
        obj,
        "group",
        ("moving", "fixed", "approach"),
        (
            "removed",
            "descendants",
            "direction",
            "minimum_mm",
            "segments",
            "refine",
            "seats",
            "proof",
        ),
    )
    direction = obj.get("direction", "assembly")
    if type(direction) is not str or direction not in ("assembly", "removal"):
        raise model.ModelError("invalid_direction", "direction", "Expected assembly or removal")
    inventory = _inventory(scene, obj)
    approach = _approach(obj["approach"], "approach")
    if not math.isfinite(math.hypot(*approach["offset"])):
        raise model.ModelError("invalid_number", "approach", "Unrepresentable travel length")
    controls = _controls(obj)
    if "proof" in obj:
        if type(obj["proof"]) is not str or obj["proof"] != "straight":
            raise model.ModelError("invalid_proof", "proof", "Expected straight")
        if approach["angle_deg"]:
            raise model.ModelError("invalid_proof", "approach.angle_deg", "Expected a translation")
        controls["proof"] = "straight"
    seats = resolve_seats(obj, inventory)
    if seats and controls["minimum_mm"] > 0:
        raise model.ModelError("invalid_limits", "minimum_mm", "Seating requires zero minimum")
    return {
        **inventory,
        **controls,
        "direction": direction,
        "approach": approach,
        "seats": list(seats.values()),
    }, seats


def _path_evidence(result, straight):
    record = {"method": result.get("method", "motion_bound"), **_route_summary(result)}
    if straight:
        record["intervals"] = result["intervals"]
        if "sweep" in result:
            record["sweep"] = result["sweep"]
    if result["status"] != "pass":
        record["first_unbounded_t"] = min(
            i["t0"] for i in result["intervals"] if i["status"] != "bounded"
        )
        if result["status"] == "fail":
            record["first_failed_interval"] = next(
                i for i in result["intervals"] if i["status"] == "failed"
            )
        bounded = [i["lower_bound_mm"] for i in result["intervals"] if i["status"] == "bounded"]
        record["bounded_intervals"] = len(bounded)
        if bounded:
            record["bounded_lower_mm"] = min(bounded)
        record["unresolved_reasons"] = dict(
            Counter(i["reason"] for i in result["intervals"] if i["status"] == "unresolved")
        )
        if result["status"] == "unknown":
            for sample in result["samples"]:
                if sample["status"] == "unknown":
                    record["witness"] = sample
                    break
    return record


class _Stage:
    """Share one pose and one geometry cache across the complete pair product."""

    def __init__(self, scene, criteria, positions):
        from ._placement import place
        from ._surfaces import bounds

        self.scene = scene
        self.pose = scene.positions(positions)
        self.frames = scene.frames(self.pose)
        self.approach = criteria["approach"]
        self.straight = criteria.get("proof") == "straight"
        self.removal = criteria["direction"] == "removal"
        self.controls = {k: criteria[k] for k in ("segments", "refine", "minimum_mm")}
        self.queries = {}
        self.shapes, self.boxes, self.noises, self.errors = {}, {}, {}, {}
        for name in criteria["moving"] + criteria["fixed"]:
            part = scene._parts[scene._nodes[name]["part"]]
            try:
                self.shapes[name] = place(part._shape, self.frames[name].to_dict())
                self.boxes[name] = bounds(self.shapes[name])
                self.noises[name] = scene._pose_noise(name, self.pose)
            except KernelError as exc:
                self.errors[name] = motion._error(exc)

    def pair(self, moving, fixed, seat):
        errors = {k: self.errors[k] for k in (moving, fixed) if k in self.errors}
        if errors:
            return {
                "status": "unknown",
                "reason": "unresolved_geometry",
                "coverage": "partial",
                "errors": errors,
            }
        noise = self.noises[moving] + self.noises[fixed]
        lower = swept_gap(self.boxes[moving], self.boxes[fixed], self.approach, noise)
        if not seat and lower > engine.CONTACT_GUARD_MM and lower >= self.controls["minimum_mm"]:
            path = {
                "method": "swept_bounds",
                "status": "pass",
                "reason": "path_clear",
                "coverage": "complete",
                "sample_count": 0,
                "interval_count": 1,
                "lower_bound_mm": lower,
            }
            if self.straight:
                path["intervals"] = [
                    dict(
                        t0=0.0,
                        t1=1.0,
                        status="bounded",
                        reason="swept_bounds",
                        lower_bound_mm=lower,
                    )
                ]
        else:
            travel = _Travel(self.shapes[moving], self.approach, noise)
            if self.straight:
                result = straight_route(self, travel, fixed, seat)
            else:
                result = _route(travel, self.shapes[fixed], self.controls, removal=self.removal)
            path = _path_evidence(result, self.straight)
            if seat and path["status"] != "fail":
                try:
                    proof = verify_seat(self, seat, result)
                except KernelError as exc:
                    proof = {
                        "id": seat["id"],
                        "status": "unknown",
                        "reason": "seat_measurement_failed",
                        "error": motion._error(exc),
                    }
                return {
                    "path": path,
                    "seat": proof,
                    "status": proof["status"],
                    "reason": proof["reason"],
                    "coverage": "complete" if proof["status"] == "pass" else "partial",
                }
        return {"path": path, **{k: path[k] for k in ("status", "reason", "coverage")}}


def _first_obstruction(pairs):
    """Bracket the first possible violation without treating a sample as a time of impact."""
    hits = [row for row in pairs if row.get("path", {}).get("status") == "fail"]
    if not hits:
        return None
    first = min(hits, key=lambda row: row["path"]["witness"]["t"])
    # An earlier unresolved pair may obstruct the whole group first. A
    # missing endpoint seat alone says nothing about an obstruction.
    start = min(
        row.get("path", {}).get("first_unbounded_t", 0)
        for row in pairs
        if row["status"] != "pass" and row.get("path", {}).get("status") != "pass"
    )
    hit = first["path"]["witness"]
    return {
        "possible_from_t": start,
        "witness_t": hit["t"],
        "moving": first["moving"],
        "fixed": first["fixed"],
        "reason": hit["reason"],
    }


def evaluate(scene, request, positions):
    criteria, seats = _resolve(scene, request)
    stage = _Stage(scene, criteria, positions)
    moving, fixed = criteria["moving"], criteria["fixed"]
    installed = {name: stage.frames[name].to_dict() for name in moving}
    try:
        shift = _displacement(stage.approach, 1.0)
        staged = {name: shift.compose(stage.frames[name]).to_dict() for name in moving}
    except (ArithmeticError, model.ModelError) as exc:
        raise model.ModelError("invalid_number", "approach", "Unrepresentable staged pose") from exc

    pairs = []
    for member in moving:
        for obstacle in fixed:
            try:
                record = stage.pair(member, obstacle, seats.get((member, obstacle)))
            except (KernelError, ArithmeticError) as exc:
                record = {
                    "status": "unknown",
                    "reason": "unresolved_geometry",
                    "coverage": "partial",
                    "message": str(exc),
                }
            if stage.straight and "path" not in record:
                reason = record["reason"]
                record["path"] = {
                    "method": "unavailable",
                    "status": "unknown",
                    "reason": reason,
                    "coverage": "partial",
                    "interval_count": 1,
                    "sample_count": 0,
                    "first_unbounded_t": 0.0,
                    "intervals": [dict(t0=0.0, t1=1.0, status="unresolved", reason=reason)],
                }
            pairs.append({"moving": member, "fixed": obstacle, **record})
    status = motion._status(pairs)
    reason = "nominal_seating_only" if seats else "clear"
    if not pairs:
        reason = "no_external_pairs"
    elif status != "pass":
        reason = next(row["reason"] for row in pairs if row["status"] == status)
    subject = scene.report(positions=stage.pose)
    report = {
        "schema": "os-mech/group-motion-report/1",
        "kind": "group_motion",
        "units": "mm",
        "versions": subject["versions"],
        "assembly_id": subject["assembly_id"],
        "subject_id": subject["pose_id"],
        "positions": stage.pose,
        "request_id": engine._identity(criteria),
        **criteria,
        "start_frames": installed if stage.removal else staged,
        "end_frames": staged if stage.removal else installed,
        "pair_count": len(pairs),
        "first_obstruction": _first_obstruction(pairs),
        "pairs": pairs,
        "status": status,
        "reason": reason,
    }
    if stage.straight:
        length = report["travel_mm"] = math.hypot(*stage.approach["offset"])
        first = report["first_obstruction"]
        if first:
            first["possible_from_mm"] = first["possible_from_t"] * length
            first["witness_mm"] = first["witness_t"] * length
    return report
