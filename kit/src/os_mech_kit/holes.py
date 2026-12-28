"""Revolved cutting tools and measured cuts, with depth along local negative Z."""

from __future__ import annotations

import math
from copy import deepcopy
from itertools import product

from os_mech import Frame, build, material_intervals

from ._base import choice, fields, frame_of, invalid, name, number, packet, positive, status, turn
from ._data import M6_SEAT
from .threads import thread

KINDS = ("drill", "clearance", "tap", "counterbore", "countersink")


def _angle(value, path):
    angle = positive(value, path)
    if not 0 < angle < 180:
        invalid(path, "Expected an included angle below 180 degrees")
    slope = math.tan(math.radians(angle) / 2)
    if not slope:
        invalid(path, "Included angle is too small")
    return slope


def hole_tool(
    kind,
    depth_mm,
    *,
    diameter_mm=None,
    designation=None,
    thread_depth_mm=None,
    point_angle_deg=None,
    mouth_mm=None,
    recess_mm=None,
    angle_deg=None,
    frame=None,
):
    """Make a standalone cutter. Tap subtracts the pilot and records requested full depth."""
    choice(kind, KINDS, "kind")
    pose = frame_of(frame)
    depth = positive(depth_mm, "depth_mm")
    sources = {}
    if kind == "drill":
        if designation is not None:
            invalid("designation", "Use a tap or clearance tool to specify a thread")
        info = None
    else:
        info = thread(designation, sex="internal" if kind == "tap" else "external")
    m6 = info and info["revision"] is not None and info["designation"] == "M6x1"
    if diameter_mm is None:
        if kind == "tap" and info["pilot_mm"] is not None:
            diameter_mm = info["pilot_mm"]
            sources["diameter_mm"] = info["pilot_source"]
        elif m6 and kind != "tap":
            diameter_mm = M6_SEAT["diameter_mm"]
            sources["diameter_mm"] = M6_SEAT["source"]
        else:
            invalid("diameter_mm", "Supply a diameter for this tool", "missing_field")
    diameter = positive(diameter_mm, "diameter_mm")
    if kind == "tap":
        if diameter >= info["major_mm"]:
            invalid("diameter_mm", "A cutting pilot must be smaller than the major diameter")
        if positive(thread_depth_mm, "thread_depth_mm") > depth:
            invalid("thread_depth_mm", "Full thread exceeds the cylindrical pilot depth")
    elif thread_depth_mm is not None:
        invalid("thread_depth_mm", "Only taps have a thread depth")
    elif info and diameter <= info["major_mm"]:
        invalid("diameter_mm", "Clearance must exceed the nominal shank diameter")

    r = diameter / 2
    tip = 0.0 if point_angle_deg is None else r / _angle(point_angle_deg, "point_angle_deg")
    profile = [[0, -depth - tip], [r, -depth]]
    volume = math.pi * r * r * (depth + tip / 3)
    if kind == "counterbore" and m6:
        if mouth_mm is None:
            mouth_mm = M6_SEAT["mouth_mm"]
            sources["mouth_mm"] = M6_SEAT["source"]
        if recess_mm is None:
            recess_mm = M6_SEAT["recess_mm"]
            sources["recess_mm"] = M6_SEAT["source"]
    if kind in ("counterbore", "countersink"):
        big = positive(mouth_mm, "mouth_mm") / 2
        if big <= r:
            invalid("mouth_mm", "Recess must exceed passage diameter")
        if kind == "counterbore":
            if angle_deg is not None:
                invalid("angle_deg", "A counterbore has a flat seat")
            recess = positive(recess_mm, "recess_mm")
            profile.extend([[r, -recess], [big, -recess], [big, 0]])
            volume += math.pi * recess * (big * big - r * r)
        else:
            if recess_mm is not None:
                invalid("recess_mm", "Countersink depth follows from angle and diameters")
            recess = (big - r) / _angle(angle_deg, "angle_deg")
            profile.extend([[r, -recess], [big, 0]])
            volume += math.pi * recess * (big * big + big * r - 2 * r * r) / 3
        if recess >= depth:
            invalid("recess_mm", "Recess consumes the entire cylindrical passage")
    else:
        if any(x is not None for x in (mouth_mm, recess_mm, angle_deg)):
            invalid("kind", "A mouth, recess or seat angle requires a counterbore or countersink")
        recess = 0.0
        profile.append([r, 0])
    profile.append([0, 0])
    result = turn(profile, tag="cutter")
    result["features"][0]["frame"] = pose.to_dict()
    return packet(
        "hole-tool",
        kind=kind,
        design=result,
        frame=pose.to_dict(),
        diameter_mm=diameter,
        depth_mm=depth,
        point_angle_deg=point_angle_deg,
        tip_mm=tip,
        total_depth_mm=depth + tip,
        mouth_mm=mouth_mm,
        recess_mm=recess,
        angle_deg=angle_deg,
        thread=info,
        thread_depth_mm=thread_depth_mm,
        model="pilot_only" if kind == "tap" else "cutting_volume",
        volume_mm3=volume,
        defaults=sources,
    )


def _stock(part, pose):
    # Span the entire projected bounding box, including the entry and exit faces.
    box = part.inspect()["bounds_mm"]
    inverse = pose.inverse()
    heights = [inverse.point(pt)[2] for pt in product(*zip(box["min"], box["max"], strict=True))]
    start = pose.point((0, 0, max(max(heights), 0) + 1))
    finish = pose.point((0, 0, min(min(heights), 0) - 1))
    probe = material_intervals(part, start, finish)
    if probe["status"] == "unknown":
        return {"status": "unknown", "reason": "stock_probe", "probe": probe}
    for span in probe["intervals"]:
        if math.dist(span["entry_mm"], pose.origin) <= 1e-6:
            return {"status": "pass", "probe": probe, "thickness_mm": span["thickness_mm"]}
    return {"status": "fail", "reason": "entry_off_surface", "probe": probe}


def cut_hole(design, id, hole, *, end="through", minimum_floor_mm=0):
    """Append a hole to a copy and compare actual removal with a local flat-stock model."""
    name(id, "id")
    choice(end, ("through", "blind"), "end")
    floor = number(minimum_floor_mm, "minimum_floor_mm", nonnegative=True)
    if end == "through" and floor:
        invalid("minimum_floor_mm", "Only blind cuts have a floor")
    fields(
        hole,
        "hole",
        ("kind", "depth_mm"),
        (
            "diameter_mm",
            "designation",
            "thread_depth_mm",
            "point_angle_deg",
            "mouth_mm",
            "recess_mm",
            "angle_deg",
            "frame",
        ),
    )
    tool = hole_tool(**hole)
    pose = Frame.from_dict(tool["frame"])
    before = build(design)
    stock = _stock(before, pose)
    candidate = deepcopy(design)
    cutter = {**deepcopy(tool["design"]["features"][0]), "id": id + ".tool"}
    candidate["features"] = [
        *candidate["features"],
        cutter,
        {"id": id, "op": "cut", "left": design["result"], "right": cutter["id"]},
    ]
    candidate["result"] = id
    after = build(candidate)
    actual = before.volume_mm3 - after.volume_mm3
    checks = [{"kind": "stock_axis", **stock}]
    if stock["status"] == "pass":
        thickness = stock["thickness_mm"]
        residual = thickness - tool["total_depth_mm"]
        if end == "through":
            satisfied = tool["depth_mm"] >= thickness - 1e-8 and tool["recess_mm"] < thickness
            expected = tool["volume_mm3"] + math.pi * (tool["diameter_mm"] / 2) ** 2 * (
                thickness - tool["depth_mm"] - tool["tip_mm"] / 3
            )
        else:
            satisfied = residual > 1e-6 and residual >= floor - 1e-9
            expected = tool["volume_mm3"]
        checks.append(
            {
                "kind": end,
                "status": "pass" if satisfied else "fail",
                "floor_mm": residual,
                "minimum_floor_mm": floor,
            }
        )
        if tool["kind"] == "tap":
            requested = tool["thread_depth_mm"]
            checks.append(
                {
                    "kind": "thread_stock",
                    "requested_mm": requested,
                    "available_mm": min(thickness, tool["depth_mm"]),
                    "status": "pass" if requested <= thickness + 1e-9 else "fail",
                }
            )
        delta = abs(expected - actual)
        tolerance = max(1e-8 * abs(expected), 1e-8)
        precision = 16 * math.ulp(before.volume_mm3)
        result = (
            "unknown"
            if precision >= tolerance
            else "pass"
            if delta <= tolerance and actual > 0
            else "fail"
        )
        checks.append(
            {
                "kind": "flat_stock_removal",
                "status": result,
                "expected_mm3": expected,
                "actual_mm3": actual,
                "tolerance_mm3": tolerance,
                "precision_mm3": precision,
            }
        )
    return packet(
        "cut-hole",
        id=id,
        tool=tool,
        design=candidate,
        design_id=after.design_id,
        input_id=before.design_id,
        removed_mm3=actual,
        volume_mm3=after.volume_mm3,
        checks=checks,
        status=status(checks),
        scope="one local flat stock interval, on-axis floor and removed volume",
    )
