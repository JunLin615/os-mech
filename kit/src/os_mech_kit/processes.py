"""Explicit, versioned process screens that measure the submitted solid."""

from __future__ import annotations

import math
from copy import deepcopy
from itertools import pairwise

from os_mech import Frame, audit, build, material_intervals, section
from os_mech.model import normalize_numbers

from ._base import (
    array,
    choice,
    clearance,
    digest,
    fields,
    frame_of,
    invalid,
    number,
    packet,
    positive,
    status,
    tube,
)
from ._data import PROCESS_SOURCES, REVISIONS

_AUDIT = {"schema": "os-mech/audit/1", "units": "mm"}


def _measured(kind, margin, **evidence):
    return {
        "kind": kind,
        "status": "pass" if margin >= -1e-9 else "fail",
        "margin_mm": margin,
        **evidence,
    }


def _cnc(part, inspection, policy):
    fields(policy, "limits", ("travel_mm",), ("minimum_edge_mm", "minimum_wall_mm"))
    axes = array(policy["travel_mm"], "limits.travel_mm")
    if len(axes) != 3:
        invalid("limits.travel_mm", "Expected three axis lengths")
    bounds = inspection["bounds_mm"]
    span = [b - a for a, b in zip(bounds["min"], bounds["max"], strict=True)]
    checks = [
        _measured(
            f"travel_{axis}",
            positive(maximum, "travel_mm") - actual,
            span_mm=actual,
            available_mm=maximum,
        )
        for axis, actual, maximum in zip("xyz", span, axes, strict=True)
    ]
    settings = {k: positive(v, k) for k, v in policy.items() if k != "travel_mm"}
    raw = audit(part, {**_AUDIT, "screen": {"sealed": "forbid", **settings}})
    checks.append({"kind": "topology", "status": raw["status"], "audit": raw})
    return checks, "oriented part spans, closed cavities and selected topology limits"


def _tangent(curve, endpoint):
    x, y = curve["start_mm"]
    u, v = curve["end_mm"]
    if curve["type"] == "line":
        return (u - x, v - y) if (x, y) != (u, v) else None
    if curve["type"] != "circle":
        return None
    # Core samples are ordered along the edge, with circular steps <= pi/2.
    # Their chord selects the sign of the exact normal-rotated tangent,
    # including for a major arc or a full circle with coincident endpoints.
    samples = curve.get("samples_mm")
    if not samples or len(samples) < 2:
        return None
    a, b = samples[:2] if endpoint == "start_mm" else samples[-2:]
    dx, dy = b[0] - a[0], b[1] - a[1]
    x, y = curve[endpoint]
    cx, cy = curve["center_mm"]
    tx, ty = cy - y, x - cx
    orientation = tx * dx + ty * dy
    if abs(orientation) <= 1e-8 * math.hypot(tx, ty) * math.hypot(dx, dy):
        return None
    return (tx, ty) if orientation > 0 else (-tx, -ty)


def _radius(loop, cutter):
    curves = loop["curves"]
    radii = [c["radius_mm"] for c in curves if c["type"] == "circle"]
    unresolved, corners = [], []
    for a, b in pairwise([*curves, curves[0]]):
        v, w = _tangent(a, "end_mm"), _tangent(b, "start_mm")
        if v is None or w is None or math.dist(a["end_mm"], b["start_mm"]) > 1e-6:
            unresolved.append(a["end_mm"])
        elif v[0] * w[0] + v[1] * w[1] <= 0 or abs(v[0] * w[1] - v[1] * w[0]) > 1e-7 * math.hypot(
            *v
        ) * math.hypot(*w):
            corners.append(a["end_mm"])
            radii.append(0.0)
    if not radii or (unresolved and min(radii) >= cutter / 2 - 1e-9):
        return {
            "kind": "section_radius",
            "status": "unknown",
            "reason": "unresolved_tangent",
            "unresolved_mm": unresolved,
        }
    r = min(radii)
    return _measured(
        "section_radius",
        r - cutter / 2,
        minimum_radius_mm=r,
        corners_mm=corners,
        unresolved_mm=unresolved,
        cutter_radius_mm=cutter / 2,
        loop_perimeter_mm=loop["perimeter_mm"],
    )


def _milling(part, inspection, policy):
    fields(policy, "limits", ("cutter_mm", "flute_mm", "probe_xy_mm", "section_z_mm"))
    cutter = positive(policy["cutter_mm"], "cutter_mm")
    flute = positive(policy["flute_mm"], "flute_mm")
    xy = array(policy["probe_xy_mm"], "probe_xy_mm")
    if len(xy) != 2:
        invalid("probe_xy_mm", "Expected an XY point")
    z = number(policy["section_z_mm"], "section_z_mm")
    bounds = inspection["bounds_mm"]
    top = bounds["max"][2]
    probe = material_intervals(part, [*xy, top + 1], [*xy, bounds["min"][2] - 1])
    if probe["status"] == "ok":
        floor = probe["intervals"][0]["entry_mm"][2]
        depth = top - floor
        checks = [
            _measured("flute_length", flute - depth, depth_mm=depth, probe=probe),
            {
                "kind": "open_above_floor",
                "section_z_mm": z,
                "floor_mm": floor,
                "status": "pass" if floor < z < top else "fail",
            },
        ]
    else:
        checks = [
            {
                "kind": "flute_length",
                "status": "unknown",
                "reason": "no_blind_floor",
                "probe": probe,
            }
        ]
    result = section(part, Frame(origin=(0, 0, z)))
    loops = [
        loop
        for region in result.get("regions") or []
        for loop in region["loops"]
        if loop["role"] == "hole"
    ]
    if result["status"] != "ok" or not loops:
        checks.append(
            {
                "kind": "section_radius",
                "reason": "no_closed_pocket",
                "status": "unknown",
                "section_status": result["status"],
            }
        )
    checks.extend(_radius(loop, cutter) for loop in loops)
    if probe["status"] == "ok" and floor < z < top:
        # Keep both stages to distinguish an obstructed approach from a
        # narrower step below the selected section. The same nominal contact
        # policy applies to the side walls at both locations.
        for label, bottom in (("section_entry", z), ("floor_entry", floor)):
            gauge = tube(0, cutter / 2, bottom, top + 1, frame=Frame(origin=(*xy, 0)))
            measurement = clearance(part, label, gauge, nominal_contact="machined floor and walls")
            checks.append(
                {"kind": label, "status": measurement["status"], "measurement": measurement}
            )
    return checks, "axial cutter access to one probed floor and closed contours on one XY section"


def _vertical(vector):
    return math.hypot(*vector[:2]) <= 1e-8


def _turning(part, inspection, policy):
    fields(policy, "limits", ("stock_diameter_mm", "stock_length_mm"))
    radius = positive(policy["stock_diameter_mm"], "stock_diameter_mm") / 2
    length = positive(policy["stock_length_mm"], "stock_length_mm")
    bounds = inspection["bounds_mm"]
    start = bounds["min"][2]
    stock = tube(0, radius, start, start + length)
    contained = audit(
        part,
        {
            **_AUDIT,
            "required": ["extent"],
            "regions": [{"id": "bar", "kind": "inside", "region": stock}],
        },
    )
    checks = [{"kind": "bar_stock", "status": contained["status"], "audit": contained}]
    unknown, blocked, radii = [], [], []
    for face in inspection["faces"]:
        if face["type"] == "plane":
            if not _vertical(face["normal"]):
                blocked.append(face)
        elif face["type"] == "cylinder":
            if not _vertical(face["axis"]) or math.hypot(*face["point"][:2]) > 1e-6:
                blocked.append(face)
            elif face["side"] == "outer":
                radii.append(face["radius"])
        else:
            unknown.append(face)
    result = "fail" if blocked else "unknown" if unknown or not radii else "pass"
    checks.append(
        {
            "kind": "two_axis_turning",
            "status": result,
            "nonaxial": blocked,
            "unclassified": unknown,
            "radial_allowance_mm": radius - max(radii) if radii and result == "pass" else None,
        }
    )
    return (
        checks,
        "two-axis coaxial cylinders and flat shoulders inside round bar, free axial origin",
    )


def _fdm(part, inspection, policy):
    fields(
        policy, "limits", ("extrusion_mm", "perimeters", "overhang_deg"), ("mate", "minimum_gap_mm")
    )
    width = positive(policy["extrusion_mm"], "extrusion_mm")
    n = normalize_numbers(policy["perimeters"], "perimeters")
    if type(n) is not int or n < 1:
        invalid("perimeters", "Expected a positive integer")
    max_angle = number(policy["overhang_deg"], "overhang_deg", nonnegative=True)
    if max_angle > 90:
        invalid("overhang_deg", "Measure the maximum angle from vertical, up to 90 degrees")
    wall = width * positive(n, "perimeters")
    evidence = audit(
        part, {**_AUDIT, "screen": {"minimum_wall_mm": wall}, "required": ["sampled_walls"]}
    )
    checks = [
        {"kind": "perimeters", "minimum_mm": wall, "status": evidence["status"], "audit": evidence}
    ]
    bed = inspection["bounds_mm"]["min"][2]
    flagged, unresolved = [], []
    for face in inspection["faces"]:
        if face["type"] == "plane":
            nz = face["normal"][2]
            if nz < 0 and face["bounds_mm"]["max"][2] > bed + 1e-6:
                angle = math.degrees(math.asin(min(1.0, -nz)))
                if angle > max_angle + 1e-9:
                    flagged.append({"from_vertical_deg": angle, "face": face})
        elif face["type"] != "cylinder" or not _vertical(face["axis"]):
            unresolved.append(face)
    checks.append(
        {
            "kind": "unsupported_slopes",
            "limit_deg": max_angle,
            "flagged": flagged,
            "unclassified": unresolved,
            "bed_z_mm": bed,
            "status": "fail" if flagged else "unknown" if unresolved else "pass",
        }
    )
    if "mate" in policy or "minimum_gap_mm" in policy:
        if not {"mate", "minimum_gap_mm"} <= policy.keys():
            invalid("limits", "Supply mate and minimum_gap_mm together")
        rule = {
            "id": "fit",
            "kind": "clearance",
            "minimum_mm": policy["minimum_gap_mm"],
            "against": policy["mate"],
        }
        checks.extend(
            part.report({"schema": "os-mech/requirements/1", "units": "mm", "checks": [rule]})[
                "checks"
            ]
        )
    return (
        checks,
        "sampled walls, planar slopes above the bed and optional local-frame mating solid",
    )


_SCREENS = {"cnc": _cnc, "milling": _milling, "turning": _turning, "fdm": _fdm}


def process_check(design, process, limits, *, frame=None):
    """Screen one setup in local machine coordinates. Limits belong to the caller."""
    choice(process, _SCREENS, "process")
    original = build(design)
    pose = frame_of(frame)
    local = original
    if pose != Frame.identity():
        # Preserve arbitrary original IDs and avoid reinterpreting world datum selectors.
        transformed = deepcopy(design)
        transformed.pop("datums", None)
        key = "kit.setup"
        used = {feature["id"] for feature in transformed["features"]}
        while key in used:
            key += "_"
        transformed["features"] = [
            *transformed["features"],
            {
                "id": key,
                "op": "transform",
                "source": design["result"],
                "frame": pose.inverse().to_dict(),
            },
        ]
        transformed["result"] = key
        local = build(transformed)
    inspection = local.inspect()
    checks, scope = _SCREENS[process](local, inspection, limits)
    policy = {
        "process": process,
        "limits": deepcopy(limits),
        "frame": pose.to_dict(),
        "revision": REVISIONS["processes"],
        "context_source": PROCESS_SOURCES[process],
    }
    return packet(
        "process-check",
        policy=policy,
        policy_id=digest(policy),
        design_id=original.design_id,
        setup_design_id=local.design_id,
        checks=checks,
        status=status(checks),
        scope=scope,
        unchecked=["process capability", "complete tool paths", "loads", "tolerance stack"],
    )
