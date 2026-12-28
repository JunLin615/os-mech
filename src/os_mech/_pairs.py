"""Conservative broad phase followed by exact part-pair or joint-path checks."""

import math
from copy import deepcopy
from itertools import product

from . import engine, model, motion
from .errors import KernelError


def _boxes(scene, pose, trajectory):
    """Enclose a full path by expanding every starting box by its own displacement bound."""
    from ._surfaces import bounds

    start, end = pose, pose
    if trajectory is not None:
        start = {**pose, **trajectory["start"]}
        end = {**pose, **trajectory["end"]}
    local, boxes, dynamic = {}, {}, set()
    for key, frame in scene.frames(start).items():
        name = scene._nodes[key]["part"]
        if name not in local:
            box = bounds(scene._parts[name]._shape)
            local[name] = list(product(*zip(box["min"], box["max"], strict=True)))
        world = [frame.point(corner) for corner in local[name]]
        moving = scene.motion_bound(key, start, end) if trajectory else 0.0
        if moving:
            dynamic.add(key)
        extent = max(abs(c) for point in world for c in point)
        pad = (
            2 * engine.CONTACT_GUARD_MM
            + 64 * math.ulp(max(1.0, extent))
            + scene._pose_noise(key, start)
            + moving
        )
        if not math.isfinite(pad):
            raise KernelError("extent_uncertain", "Unbounded placement")
        boxes[key] = [(min(xs) - pad, max(xs) + pad) for xs in zip(*world, strict=True)]
    return boxes, dynamic


def _close_pairs(boxes, minimum):
    """Yield candidates in stable order without constructing an all-pairs list."""
    if not boxes:
        return

    def span(i):
        return max(b[i][1] for b in boxes.values()) - min(b[i][0] for b in boxes.values())

    axis = max(range(3), key=span)
    active = []
    for key in sorted(boxes, key=lambda k: (boxes[k][axis][0], k)):
        b = boxes[key]
        active = [i for i in active if boxes[i][axis][1] + minimum >= b[axis][0]]
        for other in active:
            a = boxes[other]
            if all(
                hi + minimum >= x and y + minimum >= lo
                for (lo, hi), (x, y) in zip(a, b, strict=True)
            ):
                yield tuple(sorted((other, key)))
        active.append(key)


def _allowed(scene, pair, result, pose, allowance):
    if not engine.can_allow_contact(result):
        return result
    noise = sum(scene._pose_noise(key, pose) for key in pair)
    if not 0 <= noise <= engine.CONTACT_GUARD_MM:
        return result
    return {**result, "status": "pass", "reason": "nominal_contact_allowed", "allowance": allowance}


def _one(scene, pair, minimum, allowed, pose, path):
    left, right = pair
    contact = allowed.get(pair)
    threshold = 0.0 if contact else minimum
    check = {"left": left, "right": right, "minimum_mm": threshold}
    if path:
        evidence = motion._path(scene, {**path, **check}, pose)
        info = {
            k: evidence[k] for k in ("coverage", "status", "reason", "witness") if k in evidence
        }
        info["sample_count"] = len(evidence["samples"])
        if evidence["status"] == "unknown":
            info["unresolved"] = [i for i in evidence["intervals"] if i["status"] != "bounded"][:8]
    else:
        info = motion._measure(scene, check, pose)
        if contact:
            info = _allowed(scene, pair, {**check, **info}, pose, contact)
        if info.get("reason") == "common_interior":
            info["positions"] = dict(pose)
    return {**check, **info, **({"allows_contact": contact} if contact else {})}


def all_pairs(scene, pose, minimum, allowed, budget, trajectory=None):
    count = len(scene._nodes)
    total = count * (count - 1) // 2
    report = {
        "kind": "path_pairs" if trajectory else "static_pairs",
        "pair_count": total,
        "minimum_mm": minimum,
        "narrow_count": 0,
        "witnesses": [],
    }
    if trajectory:
        report["trajectory"] = deepcopy(trajectory)
    try:
        boxes, dynamic = _boxes(scene, pose, trajectory)
    except (KernelError, model.ModelError, ArithmeticError) as exc:
        return {
            **report,
            "status": "unknown",
            "reason": "no_broad_phase_bound",
            "unresolved_count": total,
            "message": str(exc),
        }
    truncated = False
    if trajectory:
        report["moving_instances"] = len(dynamic)
        report["stationary_pairs"] = 0
        start = {**pose, **trajectory["start"]}
    for pair in _close_pairs(boxes, minimum):
        if report["narrow_count"] >= budget:
            truncated = True
            break
        report["narrow_count"] += 1
        try:
            if trajectory and dynamic.isdisjoint(pair):
                # Both world motions have a zero displacement bound. Check the
                # actual initial pose, including explicitly held joint values.
                report["stationary_pairs"] += 1
                result = _one(scene, pair, minimum, allowed, start, None)
                result.update(sample_count=1, coverage="stationary")
                if result["status"] == "fail":
                    result["witness"] = {
                        "t": 0.0,
                        "positions": start,
                        **{
                            k: result[k]
                            for k in (
                                "gap_mm",
                                "interference_mm3",
                                "reason",
                                "status",
                                "contact_evidence",
                                "nearest_mm",
                            )
                            if k in result
                        },
                    }
            else:
                result = _one(scene, pair, minimum, allowed, pose, trajectory)
        except (KernelError, ArithmeticError) as exc:
            result = {
                "left": pair[0],
                "right": pair[1],
                "status": "unknown",
                "reason": "unresolved_geometry",
                "message": str(exc),
            }
        if result["status"] != "pass" or result.get("reason") == "nominal_contact_allowed":
            report["witnesses"].append(result)
    states = {r["status"] for r in report["witnesses"]}
    if truncated:
        report["reason"] = "pair_budget"
        states.add("unknown")
    else:
        report["culled_count"] = total - report["narrow_count"]
    report["status"] = (
        "fail" if "fail" in states else ("unknown" if "unknown" in states else "pass")
    )
    report["complete"] = not truncated and "unknown" not in states
    return report
