"""Internal hex engagement and straight insertion into a posed assembly."""

from __future__ import annotations

import math
from fractions import Fraction
from inspect import Parameter, signature

from os_mech import Assembly, Frame, audit, build, check_tool, material_intervals

from ._base import (
    array,
    clearance,
    design,
    digest,
    fields,
    invalid,
    name,
    number,
    packet,
    positive,
    status,
)
from .hardware import _hex_prism, hardware


def _cylinder(label, diameter, z, height):
    return {
        "id": label,
        "op": "cylinder",
        "origin": [0, 0, z],
        "radius": diameter / 2,
        "height": height,
    }


def hex_driver(
    bit_af_mm,
    reach_mm,
    holder_mm,
    holder_height_mm,
    *,
    tip_length_mm=None,
    extension_mm=None,
    frame=None,
):
    """Build a hex driver from the tip at Z=0 to a cylindrical holder starting at +reach_mm."""
    af = positive(bit_af_mm, "bit_af_mm")
    reach = positive(reach_mm, "reach_mm")
    diameter = positive(holder_mm, "holder_mm")
    height = positive(holder_height_mm, "holder_height_mm")
    tip, extension = reach, None
    if tip_length_mm is not None or extension_mm is not None:
        tip = positive(tip_length_mm, "tip_length_mm")
        extension = positive(extension_mm, "extension_mm")
        if tip >= reach:
            invalid("tip_length_mm", "Leave positive length for the round extension")
    if diameter <= max(extension or 0, 2 * af / math.sqrt(3)):
        invalid("holder_mm", "Holder must be wider than both the bit and the extension")

    features = [_hex_prism("bit", af, 0, tip)]
    if extension is not None:
        features.append(_cylinder("extension", extension, tip, reach - tip))
    features.append(_cylinder("holder", diameter, reach, height))
    body = design(
        *features,
        {
            "id": "driver",
            "op": "combine",
            "mode": "fuse",
            "source": "bit",
            "tools": [feature["id"] for feature in features[1:]],
        },
        frame=frame,
    )
    return packet(
        "hex-driver",
        design=body,
        spec={
            "bit_af_mm": af,
            "reach_mm": reach,
            "holder_mm": diameter,
            "holder_height_mm": height,
            "tip_length_mm": tip if extension is not None else None,
            "extension_mm": extension,
        },
        reference="flat tip, first vertex on +X, holder on +Z",
        origin="caller",
        omitted=["edge breaks", "holder details", "runout"],
    )


def driver_fields():
    """The installed target determines the frame. All other tool dimensions are explicit."""
    params = signature(hex_driver).parameters
    return {
        "required": [k for k, v in params.items() if v.default is Parameter.empty],
        "defaults": {
            k: v.default
            for k, v in params.items()
            if v.default is not Parameter.empty and k != "frame"
        },
    }


def _socket_flats(part, cap):
    # Boolean differences can disappear at the kernel's coincidence tolerance.
    # Probe the two facing walls independently on each of the three normals.
    socket = cap["socket"]
    z = socket["floor_z_mm"] + socket["depth_mm"] / 2
    extent = cap["spec"]["head_mm"] / 2 + 1
    limits = []
    for axis in range(3):
        angle = math.radians(math.remainder(socket["phase_deg"], 360) + 30 + 60 * axis)
        x, y = extent * math.cos(angle), extent * math.sin(angle)
        line = material_intervals(part, [-x, -y, z], [x, y, z])
        if line["status"] != "ok" or len(line["intervals"]) != 2:
            return {"status": "unknown", "reason": "unresolved_flats", "probe": line}
        left, right = line["intervals"]
        limits.append([extent - left["end_mm"], right["start_mm"] - extent])
    error = max(abs(distance - socket["af_mm"] / 2) for walls in limits for distance in walls)
    # A tapered pocket can have exactly the intended width at this one
    # depth. Require six correctly oriented, full-depth planar walls too.
    floor = socket["floor_z_mm"]
    depth = socket["depth_mm"]
    half = socket["af_mm"] / 2
    side = socket["af_mm"] / math.sqrt(3)
    precision = 64 * math.ulp(max(extent, floor + depth))
    faces = part.inspect()["faces"]
    walls = [f for f in faces if f["type"] == "plane" and abs(f["normal"][2]) <= 1e-12]
    confirmed = 0
    for axis in range(6):
        angle = math.radians(math.remainder(socket["phase_deg"], 360) + 30 + 60 * axis)
        u, v = math.cos(angle), math.sin(angle)
        normal = (-u, -v, 0)
        center = (u * half, v * half, z)
        confirmed += any(
            math.dist(w["normal"], normal) <= 1e-12
            and math.dist(w["centroid_mm"], center) <= precision
            and abs(w["area_mm2"] - side * depth) <= precision * (side + depth)
            and abs(w["bounds_mm"]["min"][2] - floor) <= precision
            and abs(w["bounds_mm"]["max"][2] - floor - depth) <= precision
            for w in walls
        )
    resolved = error <= precision and len(walls) == confirmed == 6
    return {
        "status": "pass" if resolved else "unknown",
        "reason": "matched_flats" if resolved else "inconsistent_flats",
        "confirmed_walls": confirmed,
        "precision_mm": precision,
        "z_mm": z,
        "half_widths_mm": limits,
        "max_error_mm": error,
    }


def _match(part, cap):
    # A second feature tree may describe the same socket. Equal volumes alone
    # would also accept a clocked or displaced pocket.
    kinds = ("inside", "keep_material")
    report = audit(
        part,
        {
            "schema": "os-mech/audit/1",
            "units": "mm",
            "screen": {"sample_walls": False},
            "regions": [{"id": k, "kind": k, "region": cap["design"]} for k in kinds],
            "required": ["extent", "material"],
        },
    )
    flats = _socket_flats(part, cap) if report["status"] == "pass" else None
    return {
        "status": flats["status"] if flats else report["status"],
        "flats": flats,
        "subject_id": report["subject_id"],
        "requirements_id": report["requirements_id"],
        "checks": [c for c in report["checks"] if c["kind"] in kinds or c["status"] == "unknown"],
    }


def _profile(socket, bit, maximum, angle, offset):
    # Compare caller limits on the round-trip decimal values. AF is the
    # full difference across flats, twice the centered gap at zero phase.
    af = socket["af_mm"]
    gap = Fraction(str(af)) - Fraction(str(bit))
    corners = 2 * bit / math.sqrt(3)
    phase = abs(math.remainder(angle, 60))
    # At the nearest hexagonal symmetry, project the farthest vertex onto
    # a socket wall normal. The complete solids also test the shaft and holder.
    width = corners * math.cos(math.radians(30 - phase)) if phase else bit
    reasons = []
    if any(offset):
        reasons.append("noncoaxial")
    if gap < 0:
        reasons.append("oversized_bit")
    elif gap > Fraction(str(maximum)):
        reasons.append("undersized_bit")
    if corners <= af:
        reasons.append("free_rotation")
    if phase and bit <= af and width > af:
        reasons.append("phase_interference")
    decision = "fail" if reasons else "pass"
    if not reasons and corners - af <= 2e-8:
        decision = "unknown"
        reasons.append("unresolved_rotation")
    return {
        "status": decision,
        "reasons": reasons,
        "socket_af_mm": af,
        "bit_af_mm": bit,
        "af_gap_mm": float(gap),
        "maximum_af_gap_mm": maximum,
        "bit_across_corners_mm": corners,
        "angle_deg": angle,
        "offset_mm": offset,
        "centered_wall_gap_mm": (af - width) / 2,
    }


def _engagement(part, tool, frame, tip, cap, driver, insertion, minimum, match):
    spec = cap["spec"]
    head, length = spec["head_height_mm"], spec["length_mm"]
    socket = cap["socket"]
    hex_length = driver["tip_length_mm"] or driver["reach_mm"]
    floor = material_intervals(part, [0, 0, -length - 1], [0, 0, head + 1])
    span = driver["reach_mm"] + driver["holder_height_mm"]
    end = material_intervals(tool, tip.point((0, 0, -1)), tip.point((0, 0, span + 1)))
    record = {
        "scope": "axial overlap of the two hex sections, independent of profile fit",
        "minimum_engagement_mm": minimum,
        "requested_insertion_mm": insertion,
        "hex_length_mm": hex_length,
        "floor_probe": floor,
        "tip_probe": end,
    }
    if match["status"] != "pass":
        return {**record, "status": "unknown", "reason": "unverified_socket"}
    if any(p["status"] != "ok" or len(p["intervals"]) != 1 for p in (floor, end)):
        return {**record, "status": "unknown", "reason": "unresolved_axis"}
    bottom = floor["intervals"][0]["exit_mm"][2]
    tip_point = end["intervals"][0]["entry_mm"]
    head_point = frame.point((0, 0, head))
    measured = math.fsum(
        (a - b) * d for a, b, d in zip(head_point, tip_point, frame.z, strict=True)
    )
    z = head - measured
    record.update(
        insertion_mm=measured,
        floor_gap_mm=z - bottom,
        engaged_length_mm=max(0, min(head, z + hex_length) - max(bottom, z)),
    )
    # Require both independent probes to reproduce the specified planes before
    # comparing nominal lengths. This tolerance is never added to a fit limit.
    if max(abs(bottom - socket["floor_z_mm"]), abs(measured - insertion)) > 1e-8:
        return {**record, "status": "unknown", "reason": "inconsistent_planes"}
    reasons = []
    beyond_floor = max(0, insertion - socket["depth_mm"])
    if min(insertion, hex_length) - beyond_floor < minimum:
        reasons.append("insufficient_engagement")
    if insertion >= socket["depth_mm"]:
        reasons.append("bottomed")
    # The nominal input can round away when the placed tip is transformed
    # back from world coordinates. A measured zero cannot prove engagement.
    if not reasons and (
        measured <= 0
        or record["engaged_length_mm"] <= 0
        or measured <= 8 * max(math.ulp(v) for v in (*head_point, *tip_point))
        or record["engaged_length_mm"] + 8 * math.ulp(head) < minimum
    ):
        return {**record, "status": "unknown", "reason": "unresolved_engagement"}
    return {**record, "status": "fail" if reasons else "pass", "reasons": reasons}


def driver_access(
    assembly,
    target,
    item,
    socket_depth_mm,
    driver,
    insertion_mm,
    travel_mm,
    minimum_engagement_mm,
    maximum_af_gap_mm,
    *,
    minimum_mm=0,
    socket_phase_deg=0,
    angle_deg=0,
    offset_mm=None,
    positions=None,
    refine=10,
):
    """Check a cap screw, hex engagement and straight tool entry against every installed body."""
    name(target, "target")
    depth = positive(socket_depth_mm, "socket_depth_mm")
    cap = hardware(item, socket_depth_mm=depth, socket_phase_deg=socket_phase_deg)
    insertion = number(insertion_mm, "insertion_mm", nonnegative=True)
    travel = positive(travel_mm, "travel_mm")
    if travel <= insertion:
        invalid("travel_mm", "Start with the tip above the head")
    minimum = positive(minimum_engagement_mm, "minimum_engagement_mm")
    maximum = number(maximum_af_gap_mm, "maximum_af_gap_mm", nonnegative=True)
    gap = number(minimum_mm, "minimum_mm", nonnegative=True)
    angle = number(angle_deg, "angle_deg")
    offset = [0, 0] if offset_mm is None else array(offset_mm, "offset_mm")
    if len(offset) != 2:
        invalid("offset_mm", "Expected two transverse coordinates in the screw frame")
    offset = [number(x, f"offset_mm[{i}]") for i, x in enumerate(offset)]
    schema = driver_fields()
    fields(driver, "driver", schema["required"], schema["defaults"])
    tool = hex_driver(**driver)
    dims = tool["spec"]
    scene = assembly if isinstance(assembly, Assembly) else Assembly(assembly)
    pose = scene.positions(positions)
    frames = scene.frames(pose)
    if target not in frames:
        invalid("target", "Expected an installed instance ID", "unknown_instance")
    frame = frames[target]
    part = scene.parts[scene.instances[target]["part"]]
    socket = cap["socket"]
    local = Frame.axis_angle(
        (0, 0, 1),
        math.remainder(socket["phase_deg"], 360) + math.remainder(angle, 360),
        origin=(*offset, cap["spec"]["head_height_mm"] - insertion),
    )
    tip = frame.compose(local)
    features = tool["design"]["features"]
    request = {
        "id": "driver",
        "design": design(*features, frame=tip),
        "approach": list(frame.direction((0, 0, travel))),
        "segments": 1,
        "refine": refine,
        "minimum_mm": gap,
    }
    access = check_tool(scene, request, positions=pose)
    match = _match(part, cap)
    profile = _profile(socket, dims["bit_af_mm"], maximum, angle, offset)
    engagement = _engagement(
        part, build(request["design"]), frame, tip, cap, dims, insertion, minimum, match
    )
    # Keep the actual target in its own frame for the endpoint measurement.
    # Route lower bounds are different from this measured gap.
    endpoint = clearance(part, "seated", design(*features, frame=local), gap)
    return packet(
        "driver-access",
        status=status([match, profile, engagement, endpoint, access]),
        setup_id=digest(
            [
                access["subject_id"],
                target,
                item,
                socket,
                dims,
                insertion,
                angle,
                offset,
                request,
                minimum,
                maximum,
            ]
        ),
        assembly_id=scene.summary(pose)["assembly_id"],
        pose_id=access["subject_id"],
        positions=pose,
        target=target,
        target_frame=frame.to_dict(),
        tip_frame=tip.to_dict(),
        item=cap["spec"],
        socket=socket,
        driver=dims,
        match=match,
        profile=profile,
        engagement=engagement,
        endpoint=endpoint,
        request=request,
        access=access,
        scope="nominal internal hex, coaxial fixed-phase straight entry at the supplied pose",
        unchecked=[
            "access before the start pose",
            "turning path",
            "runout and tolerances",
            "torque, preload and strength",
            "thread fit",
        ],
    )
