"""A nominal through-bolted joint with independent seating and access evidence."""

from __future__ import annotations

import math
from copy import deepcopy

from os_mech import Frame, audit

from ._base import (
    digest,
    fields,
    frame_of,
    invalid,
    name,
    number,
    packet,
    positive,
    status,
    tube,
    turn,
)
from .hardware import hardware
from .holes import cut_hole, recipe_id
from .threads import thread_pair


def _driver(spec, pose, options):
    if options is None:
        options = {}
    fields(
        options,
        "driver",
        (),
        ("reach_mm", "holder_mm", "holder_height_mm", "standoff_mm", "travel_mm", "minimum_mm"),
    )
    shaft = spec["socket_af_mm"] / math.sqrt(3)
    reach = positive(options.get("reach_mm", 15), "driver.reach_mm")
    radius = positive(options.get("holder_mm", 18), "driver.holder_mm") / 2
    if radius <= shaft:
        invalid("driver.holder_mm", "Holder must exceed the rotating bit diameter")
    top = positive(options.get("holder_height_mm", 20), "driver.holder_height_mm")
    gap = positive(options.get("standoff_mm", 0.1), "driver.standoff_mm")
    travel = positive(options.get("travel_mm", 15), "driver.travel_mm")
    minimum = number(options.get("minimum_mm", 0), "driver.minimum_mm", nonnegative=True)
    base = spec["head_height_mm"] + gap
    shoulder = base + reach
    driver = turn(
        [
            [0, base],
            [shaft, base],
            [shaft, shoulder],
            [radius, shoulder],
            [radius, shoulder + top],
            [0, shoulder + top],
        ],
        frame=pose,
    )
    return {
        "id": "driver",
        "design": driver,
        "approach": list(pose.direction((0, 0, travel))),
        "minimum_mm": minimum,
        "segments": 4,
        "refine": 7,
    }


def _socket(spec, pose, seat_z, options):
    fields(
        options,
        "nut_socket",
        ("outer_mm", "height_mm", "cavity_depth_mm", "travel_mm"),
        ("radial_gap_mm", "standoff_mm", "minimum_mm"),
    )
    height = positive(options["height_mm"], "nut_socket.height_mm")
    depth = positive(options["cavity_depth_mm"], "nut_socket.cavity_depth_mm")
    travel = positive(options["travel_mm"], "nut_socket.travel_mm")
    radius = positive(options["outer_mm"], "nut_socket.outer_mm") / 2
    gap = positive(options.get("radial_gap_mm", 0.2), "nut_socket.radial_gap_mm")
    cavity = spec["af_mm"] / math.sqrt(3) + gap
    standoff = positive(options.get("standoff_mm", 0.2), "nut_socket.standoff_mm")
    if standoff >= spec["height_mm"] or radius <= cavity or depth >= height:
        invalid("nut_socket", "Check wall, engagement height and closed bottom dimensions")
    # Axisymmetric free part of the socket around the nut's corner envelope.
    # A projecting screw can hit the blind end even with enough radial clearance.
    rim = seat_z - standoff
    base = rim - height
    socket = turn(
        [
            [0, base],
            [radius, base],
            [radius, rim],
            [cavity, rim],
            [cavity, rim - depth],
            [0, rim - depth],
        ],
        frame=pose,
    )
    return {
        "id": "nut_socket",
        "design": socket,
        "approach": list(pose.direction((0, 0, -travel))),
        "minimum_mm": number(
            options.get("minimum_mm", 0), "nut_socket.minimum_mm", nonnegative=True
        ),
        "segments": 4,
        "refine": 7,
    }


def fastener_joint(
    stock,
    thickness_mm,
    *,
    frame=None,
    screw="M6-cap",
    washer="M6-washer",
    nut="M6-nut",
    diameter_mm=None,
    minimum_protrusion_mm=0,
    minimum_clearance_mm=0,
    driver=None,
    nut_socket=None,
    obstacles=None,
    operation_id=None,
):
    """Drill solid stock and seat a cap screw, far washer and nut along local -Z."""
    t = positive(thickness_mm, "thickness_mm")
    protrusion = number(minimum_protrusion_mm, "minimum_protrusion_mm", nonnegative=True)
    gap = number(minimum_clearance_mm, "minimum_clearance_mm", nonnegative=True)
    pose = frame_of(frame)
    items = {"screw": hardware(screw), "nut": hardware(nut), "washer": hardware(washer)}
    cap, lock, ring = (items[k]["spec"] for k in ("screw", "nut", "washer"))
    for key, kind in (("screw", "cap_screw"), ("nut", "nut"), ("washer", "washer")):
        if items[key]["spec"]["kind"] != kind:
            invalid(key, f"Expected a {kind}")
    callouts = thread_pair(cap["designation"], lock["designation"])
    cut = cut_hole(
        stock,
        recipe_id(stock, "bolt_hole", operation_id),
        {
            "kind": "clearance",
            "depth_mm": t,
            "designation": cap["designation"],
            "diameter_mm": diameter_mm,
            "frame": pose.to_dict(),
        },
    )
    passage = cut["tool"]["diameter_mm"]
    nominal = items["screw"]["thread"]["major_mm"]
    radial = (min(passage, ring["bore_mm"]) - nominal) / 2
    exposed = cap["length_mm"] - t - ring["height_mm"] - lock["height_mm"]
    top_d = cap["head_mm"]
    bottom_d = ring["outer_mm"]
    usable = min(
        top_d - passage,
        bottom_d - max(passage, ring["bore_mm"]),
        min(lock["af_mm"], bottom_d) - max(ring["bore_mm"], items["nut"]["thread"]["major_mm"]),
    )
    checks = [
        {"kind": "hole", "status": cut["status"], "measurements": cut["checks"]},
        callouts["checks"][0],
        {
            "kind": "radial_clearance",
            "status": "pass" if radial > 0 and radial >= gap - 1e-12 else "fail",
            "actual_mm": radial,
            "minimum_mm": gap,
        },
        {
            "kind": "protrusion",
            "actual_mm": exposed,
            "minimum_mm": protrusion,
            "status": "pass" if exposed >= protrusion - 1e-12 else "fail",
        },
        {
            "kind": "nominal_seat_width",
            "minimum_width_mm": usable / 2,
            "status": "pass" if usable > 0 else "fail",
        },
    ]
    parts = {"plate": cut["design"], **{k: row["design"] for k, row in items.items()}}
    instances = [{"id": "plate", "part": "plate"}]
    bottom = -t - ring["height_mm"]
    for key, z in (("screw", 0), ("washer", bottom), ("nut", bottom - lock["height_mm"])):
        mount = pose.compose(Frame(origin=(0, 0, z)))
        instances.append({"id": key, "part": key, "frame": mount.to_dict()})
    if obstacles is not None:
        if type(obstacles) is not dict:
            invalid("obstacles", "Expected a mapping of names to world-space designs")
        for key, body in obstacles.items():
            name(key, "obstacles")
            if key in parts:
                invalid("obstacles", "Use a distinct name for each obstacle", "duplicate_id")
            parts[key] = deepcopy(body)
            instances.append({"id": key, "part": key})
    scene = {"schema": "os-mech/assembly/1", "units": "mm", "parts": parts, "instances": instances}
    policy = {
        "schema": "os-mech/audit/1",
        "units": "mm",
        "contacts": [
            {"left": a, "right": b, "reason": why}
            for a, b, why in [
                ("plate", "screw", "head bears on stock"),
                ("plate", "washer", "far seat"),
                ("nut", "washer", "nut bears on washer"),
                ("nut", "screw", "nominal major diameter"),
            ]
        ],
        "tools": [_driver(cap, pose, driver)],
        "required": ["static_pairs", "tool_access"],
    }
    if nut_socket is not None:
        policy["tools"].append(_socket(lock, pose, bottom, nut_socket))
    # A zero gap on its own does not establish seating. Protect annular patches
    # immediately beneath the head and above the washer on the drilled stock.
    if usable > 0:
        h = min(t * 0.25, 0.1)
        policy["regions"] = [
            {
                "id": f"{key}_seat",
                "kind": "keep_material",
                "instance": "plate",
                "region": tube(inner / 2, outer / 2, lo, lo + h, frame=pose),
            }
            for key, inner, outer, lo in (
                ("head", passage, top_d, -h),
                ("washer", max(passage, ring["bore_mm"]), bottom_d, -t),
            )
        ]
        policy["required"].append("material")
    result = audit(scene, policy)
    return packet(
        "fastener-joint",
        status=status([*checks, result]),
        assembly=scene,
        stock_id=cut["input_id"],
        operation_id=cut["id"],
        hole_tool=cut["tool"],
        audit=result,
        policy=policy,
        checks=checks,
        hardware={k: v["spec"] for k, v in items.items()},
        criteria_id=digest(
            {"minimum_protrusion_mm": protrusion, "minimum_clearance_mm": gap, "policy": policy}
        ),
        tool_reference="rotating bit above head and holder",
        unchecked=[
            "socket engagement and torque transmission",
            *([] if nut_socket is not None else ["nut wrench"]),
            "preload",
            "thread strength",
            "assembly sequence",
            "stack variation",
        ],
    )
