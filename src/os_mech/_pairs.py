"""Conservative broad phase followed by exact part-pair or joint-path checks."""

import math
from copy import deepcopy
from fractions import Fraction
from itertools import product

from . import engine, model, motion
from ._interval_precision import NOMINAL_RESIDUAL_MM, probe_frames
from .errors import KernelError
from .frames import Frame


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


def _opening(measurement):
    # OCCT can return zero near a corner even with distinct witness points.
    # A separating projection alone supplies no upper bound on the opening.
    gap = max(measurement["gap_mm"], math.dist(*measurement["nearest_mm"]))
    evidence = measurement.get("contact_evidence", {})
    if evidence.get("method") == "separating_axis":
        high, low = evidence["limits_mm"]
        gap = max(gap, low - high)
    return gap


def _support_error(measurement):
    evidence = measurement.get("contact_evidence", {})
    return max(evidence.get("support_error_mm", 0.0), -evidence.get("signed_gap_mm", 0.0))


def _anchor(shape, local, point):
    """Choose a translation near a witness, without moving either contact surface."""
    from ._contact import support_feature

    # The rounded world witness only selects an origin on the original
    # shell. A shoulder or the floor of a bore need not be a box extremum.
    here = local.local(tuple(map(Fraction, point)))
    anchor, feature = support_feature(shape, tuple(map(float, here)))
    return tuple(map(Fraction, anchor)), feature


def _relative_pair(scene, pose, pair, measurement):
    """Verify support before rounding both bodies into the world frame."""
    from . import _kernel
    from ._contact import support_anchor
    from ._native_pair import opening_guard, support_error
    from ._placement import place

    local = probe_frames(scene, scene.frames(pose), pose, pair)

    def rank(key):
        # Prefer a frame near its own solid. A rebased part may be tens of
        # metres from its local origin even when the assembly is compact.
        part = scene._nodes[key]["part"]
        center, radius = scene._ball(part)
        ref = local[key]
        return (
            math.hypot(*center) + radius,
            len(scene._chain(key)),
            ref.origin,
            ref.axes,
            scene._parts[part].design_id,
        )

    first, second = sorted(pair, key=rank)
    witnesses = dict(zip(pair, measurement["nearest_mm"], strict=True))
    a, b = (scene._nodes[name]["part"] for name in (first, second))
    shapes = scene._parts[a]._shape, scene._parts[b]._shape
    (anchor, left_feature), (other, right_feature) = (
        _anchor(shape, local[key], witnesses[key])
        for shape, key in zip(shapes, (first, second), strict=True)
    )
    frame, offset, rotation = local[first].relative(local[second], anchor, other)
    center, radius = scene._ball(b)
    reach = math.dist(center, other) + radius
    error = offset + rotation * reach
    info = {"relative_to": first, "placement_error_mm": error, "status": "unknown"}

    history = [], []

    def translate(shape, point, trace):
        return place(shape, Frame(tuple(-float(x) for x in point)).to_dict(), history=trace)

    # Apply the relative travel only after both solids are close to the
    # measured interface. Adding it directly to large native coordinates
    # can otherwise swallow a displacement even in a relative frame.
    left = translate(shapes[0], anchor, history[0])
    right = place(translate(shapes[1], other, history[1]), frame.to_dict(), history=history[1])
    supports = []
    measured = _kernel.measure(left, right, supports)
    record = engine._clearance_result({"minimum_mm": 0.0}, measured, noise=error)
    if record["status"] != "pass" and not engine._contact_candidate(record):
        return {**info, "reason": record["reason"]}
    gap = _opening(measured)
    # A large radius can still absorb travel when OCCT moves a centre.
    # Each original anchor should lie on its own final shell. The two
    # anchors need not be the closest pair, particularly at an edge.
    left_drift = math.hypot(*support_anchor(left, (0.0, 0.0, 0.0)))
    right_drift = math.dist(frame.origin, support_anchor(right, frame.origin))
    drift = left_drift + right_drift
    resolution = max(math.ulp(x) for point in measured["nearest_mm"] for x in point)
    info.update(
        gap_mm=gap,
        resolution_mm=resolution,
        anchor_drift_mm=drift,
        anchor_distance_mm=math.hypot(*frame.origin),
    )
    residual = _support_error(measured)
    faces = measured.get("contact_evidence", {}).get("faces")
    info.update(
        opening_guard(
            (scene._parts[a], scene._parts[b]),
            (local[first], local[second]),
            (left_feature, right_feature),
            (anchor, other),
        )
    )
    residual = max(residual, -info.get("native_gap_mm", 0.0))
    if faces:
        if len(supports) != sum(faces.values()):
            return {**info, "reason": "measurement_failed"}
        native = support_error(shapes, (local[first], local[second]), history, supports)
        info["native_support_error_mm"] = native
        residual = max(residual, native)
    if residual > NOMINAL_RESIDUAL_MM and faces == {"sphere": 1}:
        from ._meridian_fit import shared_meridian

        if shared_meridian(scene, local, pair, witnesses):
            residual = NOMINAL_RESIDUAL_MM / 2
            info["support_fit"] = "shared_meridian"
    if residual + error + resolution + drift > NOMINAL_RESIDUAL_MM:
        return {**info, "reason": "insufficient_precision"}
    return {**info, "status": "pass", "reason": "supported_pair"}


def relative_pair(scene, pose, pair, measurement):
    """An unresolved second measurement cannot authorize a contact."""
    try:
        return _relative_pair(scene, pose, pair, measurement)
    except (ArithmeticError, KernelError, model.ModelError):
        return {"status": "unknown", "reason": "measurement_failed"}


def _allowed(scene, pair, result, pose, allowance):
    if not engine._contact_candidate(result):
        return result
    noise = sum(scene._pose_noise(key, pose) for key in pair)
    if not 0 <= noise <= engine.CONTACT_GUARD_MM:
        return result
    # The lower bound applies even to permissions with no opening limit.
    # Retain the result for any obligation evaluated on this same pair.
    if noise + _support_error(result) > NOMINAL_RESIDUAL_MM:
        relative = relative_pair(scene, pose, pair, result)
        result = {**result, "relative_check": relative}
        if relative["status"] != "pass":
            return {**result, "status": "unknown", "reason": "placement_precision"}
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
