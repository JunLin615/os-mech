"""Optional whole-path bounds for a pure translation and replay of possible hits."""

import math

from . import engine, motion
from .errors import KernelError
from .planning import _route


def swept_gap(moving, fixed, approach, noise):
    """Enclose the whole translational sweep in the box spanning both endpoints."""
    if approach["angle_deg"]:
        return 0.0
    lower = 0.0
    for i, d in enumerate(approach["offset"]):
        a, b = moving["min"][i], moving["max"][i]
        x, y = fixed["min"][i], fixed["max"][i]
        magnitude = max(1.0, abs(a), abs(b), abs(x), abs(y), abs(d))
        pad = 2 * engine.CONTACT_GUARD_MM + noise + 64 * math.ulp(magnitude)
        gap = max(x - (b + max(0.0, d)), (a + min(0.0, d)) - y) - pad
        if math.isfinite(gap):
            lower = max(lower, gap)
    return lower


def _clear(lower, minimum):
    return lower > engine.CONTACT_GUARD_MM and lower >= minimum


def _sweep(stage, travel, fixed, installed):
    """Every new point comes from an outward moving face of the installed solid.

    On each line parallel to travel, the material consists of intervals.
    Translating extends each interval from its leading end. Tangencies and
    lower dimensional boundaries follow by closure from neighbouring lines.
    """
    from ._swept_faces import fronts, measure_prism

    offset = stage.approach["offset"]
    minimum = stage.controls["minimum_mm"]
    noise = travel._pose_noise("moving", installed["positions"])
    available = installed["gap_mm"] - minimum - noise - engine.CONTACT_GUARD_MM
    faces, sweep, drift = fronts(travel.body, offset, available)
    approach = {**stage.approach, "offset": sweep}
    if not faces:
        raise KernelError("sweep_failed", "Could not establish an advancing boundary")
    pad = noise + engine.CONTACT_GUARD_MM + drift
    lower = max(0.0, installed["gap_mm"] - pad)
    evidence = {
        "method": "advancing_faces",
        "installed": installed,
        "allowance_mm": pad,
        "offset_mm": list(sweep),
        "projection_allowance_mm": drift,
        "front_count": len(faces),
        "box_count": 0,
        "prism_count": 0,
        "limiting": {"source": "installed", "gap_mm": installed["gap_mm"]},
    }
    hits = []
    for index, face, box in faces:
        bound = swept_gap(box, stage.boxes[fixed], approach, noise + drift)
        row = {"face": index, "surface": face.support["type"], "bounds_mm": box}
        if _clear(bound, minimum):
            evidence["box_count"] += 1
            row.update(source="face_bounds", lower_bound_mm=bound)
        elif face.support["type"] != "plane":
            row.update(source="face_bounds", reason="unsupported_swept_surface")
        else:
            evidence["prism_count"] += 1
            try:
                measure, offsets = measure_prism(face, sweep, stage.shapes[fixed], minimum)
                bound = max(0.0, measure["gap_mm"] - pad)
                row.update(source="face_prism", lower_bound_mm=bound, **measure)
                hits.extend((s if stage.removal else 1.0 - s, index) for s in offsets)
                if not drift and engine._verdict(measure, minimum) in (
                    "interference",
                    "insufficient_gap",
                ):
                    evidence.setdefault("conflict", row)
            except KernelError as exc:
                row.update(source="face_prism", reason="sweep_failed", error=motion._error(exc))
        if not _clear(bound, minimum):
            evidence.setdefault("unresolved_face", row)
        if bound < lower:
            lower = bound
            evidence["limiting"] = row
    if _clear(lower, minimum):
        evidence["lower_bound_mm"] = lower
    return evidence, hits


def _replay(stage, travel, result, candidates):
    """Only a failed measurement of the original solids qualifies as a hit."""
    minimum = stage.controls["minimum_mm"]
    check = dict(left="moving", right="stationary", minimum_mm=minimum)
    # Rounding in 1 - t, 1 - u or scaling the offset can repeat a placement.
    # Compare the actual frames exactly, including every transverse component.
    tested = {travel._frame_at(sample["positions"]) for sample in result["samples"]}
    for t, face in sorted(candidates):
        if len(result["samples"]) >= motion.MAX_SAMPLES:
            break
        pose = {"u": 1.0 - t if stage.removal else t}
        frame = travel._frame_at(pose)
        if frame in tested:
            continue
        tested.add(frame)
        sample = {"t": t, "positions": pose, **motion._measure(travel, check, pose)}
        result["samples"].append(sample)
        if sample["status"] == "fail":
            sample.update(source="swept_face_replay", face=face)
            for interval in result["intervals"]:
                if interval["t0"] <= t <= interval["t1"]:
                    interval.pop("lower_bound_mm", None)
                    interval.update(status="failed", reason=sample["reason"], witness_t=t)
                    break
            result.update(
                method="swept_face_replay", status="fail", reason=sample["reason"], witness=sample
            )
            break
    result["samples"].sort(key=lambda s: s["t"])
    result["sampled_status"] = motion._status(result["samples"])


def _straight_route(stage, travel, fixed, seat):
    """Try an exact planar front before spending the adaptive sample budget."""
    controls = stage.controls
    initial = controls if seat else {**controls, "refine": 0}
    obstacle = stage.shapes[fixed]
    result = _route(travel, obstacle, initial, removal=stage.removal, pose_key=travel._frame_at)
    if result["status"] != "unknown":
        return result
    installed = result["samples"][0 if stage.removal else -1]
    evidence, hits = {}, []
    if "gap_mm" in installed:
        try:
            evidence, hits = _sweep(stage, travel, fixed, installed)
        except KernelError as exc:
            evidence = {"method": "advancing_faces", "error": motion._error(exc)}
    if "lower_bound_mm" in evidence and result["sampled_status"] == "pass":
        least = min(result["samples"], key=lambda s: s["gap_mm"])
        if least["gap_mm"] < evidence["lower_bound_mm"]:
            evidence["conflict"] = {
                "sample": least,
                "rejected_lower_bound_mm": evidence.pop("lower_bound_mm"),
            }
    if "lower_bound_mm" in evidence and result["sampled_status"] == "pass":
        result.update(
            method="swept_faces",
            sweep=evidence,
            status="pass",
            reason="path_clear",
            coverage="complete",
            intervals=[
                dict(
                    t0=0.0,
                    t1=1.0,
                    status="bounded",
                    reason="swept_faces",
                    lower_bound_mm=evidence["lower_bound_mm"],
                )
            ],
        )
        return result
    if evidence:
        result["sweep"] = evidence
    if hits:
        _replay(stage, travel, result, hits)
    if not seat and controls["refine"] and result["status"] == "unknown":
        refined = _route(
            travel,
            obstacle,
            controls,
            removal=stage.removal,
            prior_samples=result["samples"],
            pose_key=travel._frame_at,
        )
        if refined["status"] == "pass" and evidence.get("conflict"):
            result.update(
                reason="unresolved_sweep_conflict",
                samples=refined["samples"],
                sampled_status=refined["sampled_status"],
            )
        else:
            result = refined
            if evidence:
                result["sweep"] = evidence
    return result


def straight_route(stage, travel, fixed, seat):
    """Narrow the first open bracket with a one-sided displacement bound."""
    result = _straight_route(stage, travel, fixed, seat)
    if result["status"] == "pass":
        return result
    intervals = result["intervals"]
    index = next(i for i, row in enumerate(intervals) if row["status"] != "bounded")
    first = intervals[index]
    start = first["t0"]
    sample = next(s for s in result["samples"] if s["t"] == start)
    if sample["status"] != "pass":
        return result
    length = math.hypot(*stage.approach["offset"])
    noise = travel._pose_noise("moving", sample["positions"])
    minimum = stage.controls["minimum_mm"]
    budget = sample["gap_mm"] - minimum - noise - 2 * engine.CONTACT_GUARD_MM
    end = start + budget / length
    stop = next(
        (
            s["t"]
            for s in result["samples"]
            if start < s["t"] < first["t1"] and s["status"] != "pass"
        ),
        first["t1"],
    )
    lower = sample["gap_mm"] - length * (end - start) - noise
    if start < end < stop and _clear(lower, minimum):
        first["t0"] = end
        first.pop("half_motion_mm", None)
        intervals.insert(
            index,
            {
                "status": "bounded",
                "reason": "endpoint_motion_bound",
                "t0": start,
                "t1": end,
                "lower_bound_mm": lower,
            },
        )
    return result
