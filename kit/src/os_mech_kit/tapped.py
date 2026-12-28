"""Installed tapped joints with independently measured bearing and thread stations."""

from __future__ import annotations

from fractions import Fraction

from os_mech import Assembly, Frame, audit, check_tool
from os_mech.model import resolve

from ._base import (
    array,
    choice,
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
)
from ._stack_geometry import Stack, cylindrical_land
from .drivers import _match
from .hardware import hardware
from .holes import recipe_id
from .threads import thread_pair


def _mm(value):
    """Compare limits on their round-trip decimal values before converting results."""
    return Fraction(str(value))


def _ids(scene, screw, layers, receiver):
    if type(layers) not in (list, tuple):
        invalid("layers", "Expected an ordered list of installed occurrences", "invalid_type")
    ids = [
        name(screw, "screw"),
        *[name(v, f"layers[{i}]") for i, v in enumerate(layers)],
        name(receiver, "receiver"),
    ]
    if len(set(ids)) != len(ids):
        invalid("layers", "Every stack occurrence must be distinct", "duplicate_id")
    for key in ids:
        if key not in scene.instances:
            invalid("assembly", f"Unknown installed occurrence {key!r}", "unknown_instance")
    return ids


def _shank(stack, major):
    key = stack.ids[0]
    land = cylindrical_land(stack.inspect[key], stack.local[key], side="outer", major=major)
    spans = stack.spans(stack.axis, key)
    if spans is None:
        return {**land, "status": "unknown", "reason": "unresolved_tip", "tip_mm": None}
    if not spans:
        return {**land, "status": "fail", "reason": "missing_core", "tip_mm": None}
    axis_tip = spans[-1][1]
    tip = stack.tip_bound if abs(stack.tip_bound - axis_tip) <= stack.roundoff else axis_tip
    land["axis_tip_mm"] = axis_tip
    land["tip_mm"] = tip
    if land["status"] == "pass":
        if tip < land["end_mm"] - stack.roundoff:
            return {**land, "status": "fail", "reason": "incomplete_tip"}
        stack.region(key, "core", 0, land["radius_mm"], land["start_mm"], land["end_mm"])
        stack.envelope(land["radius_mm"], tip)
    return land


def _bore(stack, major, maximum, wall):
    key = stack.ids[-1]
    land = cylindrical_land(stack.inspect[key], stack.local[key], side="inner", major=major)
    if land["status"] == "pass":
        start, end, radius = land["start_mm"], land["end_mm"], land["radius_mm"]
        # Preserve equality at a specified radial limit such as 2.02 - 2 = .02.
        gap = _mm(radius) - _mm(major) / 2
        land.update(radial_gap_mm=float(gap), maximum_radial_gap_mm=maximum)
        if gap <= 0 or gap > _mm(maximum):
            land.update(status="fail", reason="bore_clearance")
        stack.region(key, "wall", radius, radius + wall, start, end)
    return land


def _bottom(stack, shank, bore, end, minimum):
    key = stack.ids[-1]
    rows = stack.spans(stack.axis, key)
    tip = shank["tip_mm"]
    result = dict(
        end=end,
        minimum_clearance_mm=minimum if end == "blind" else None,
        clearance_mm=None,
        floor_mm=None,
        projection_mm=None,
    )
    if rows is None or tip is None:
        return dict(**result, status="unknown", reason="unresolved_axis")
    if end == "blind":
        if not rows:
            return dict(**result, status="fail", reason="no_floor")
        # For a flat floor two independent observations must agree. Prefer
        # the local cylindrical boundary to a world-space round trip.
        axis_floor = rows[0][0]
        coincident = bore["status"] == "pass" and abs(axis_floor - bore["end_mm"]) <= stack.roundoff
        floor = bore["end_mm"] if coincident else axis_floor
        gap = _mm(floor) - _mm(tip)
        margin = gap - _mm(minimum)
        error = stack.projection_error if coincident else 2 * stack.roundoff
        result.update(
            axis_floor_mm=axis_floor,
            floor_mm=floor,
            clearance_mm=float(gap),
            margin_mm=float(margin),
            projection_error_mm=error,
        )
        if error and abs(margin) <= _mm(error):
            return dict(**result, status="unknown", reason="unresolved_bottom_clearance")
        if gap <= 0 or margin < 0:
            return dict(
                **result, status="fail", reason="bottomed" if gap <= 0 else "bottom_clearance"
            )
    elif rows:
        return dict(**result, status="fail", reason="blocked_exit", stock_mm=rows)
    if bore["status"] != "pass":
        return dict(**result, status="unknown", reason="unverified_bore")
    radius = bore["radius_mm"]
    inset = min(0.001, radius / 10, bore["length_mm"] / 10)
    if end == "blind":
        if not coincident:
            return dict(**result, status="unknown", reason="nonflat_or_interrupted_bore")
        depth = min(0.1, (rows[0][1] - floor) / 4)
        if depth <= 1e-6:
            return dict(**result, status="unknown", reason="unresolved_floor")
        stack.region(key, "floor", 0, radius - inset, floor, floor + depth)
        stop = floor - inset
    else:
        result["projection_mm"] = float(_mm(tip) - _mm(bore["end_mm"]))
        stop = stack.high
    stack.region(key, "passage", 0, radius - inset, stack.low, stop, "keep_empty")
    return dict(**result, status="pass", reason="measured_end", passage_inset_mm=inset)


def _engagement(stack, shank, bore, depth, start, length, minimum):
    result = dict(
        minimum_mm=minimum,
        thread_depth_mm=depth,
        thread_start_mm=start,
        external_length_mm=length,
        effective_mm=None,
    )
    exceeds_declared = minimum > depth or (length is not None and minimum > length)
    if shank["status"] != "pass" or bore["status"] != "pass":
        if exceeds_declared:
            return dict(
                **result,
                status="fail",
                reasons=["insufficient_engagement"],
                unresolved=["unverified_cylinders"],
            )
        return dict(**result, status="unknown", reason="unverified_cylinders")
    # Limit both caller windows by actual continuous geometry. No assumption
    # that the final clamped layer and the tapped face share a plane.
    # Use exact arithmetic throughout the intersection. Subtracting two
    # rounded endpoints can spuriously enlarge a short declared window.
    entry, bottom = _mm(bore["start_mm"]), _mm(bore["end_mm"])
    first, last = _mm(shank["start_mm"]), _mm(shank["end_mm"])
    start, depth, minimum = map(_mm, (start, depth, minimum))
    reasons = []
    unresolved = []
    error = _mm(stack.projection_error)
    if length is not None:
        length = _mm(length)
        spare = last - first - length
        if error and abs(spare) <= error:
            unresolved.append("shank_extent")
        elif spare < 0:
            reasons.append("external_length_exceeds_shank")
        first = max(first, last - length)
    spare = bottom - entry - start - depth
    if error and abs(spare) <= error:
        unresolved.append("bore_extent")
    elif spare < 0:
        reasons.append("thread_depth_exceeds_bore")
    tap_start = entry + start
    tap_end = min(tap_start + depth, bottom)
    low, high = max(first, tap_start), min(last, tap_end)
    overlap = max(0, high - low)
    result.update(
        external_mm=[float(first), float(last)],
        internal_mm=[float(tap_start), float(tap_end)] if tap_end > tap_start else [],
        overlap_mm=[float(low), float(high)] if overlap else [],
        effective_mm=float(overlap),
        margin_mm=float(overlap - minimum),
        projection_error_mm=float(error),
    )
    # Known limits take precedence even if an endpoint is below resolution.
    if exceeds_declared or overlap + error < minimum:
        reasons.append("insufficient_engagement")
    elif (error and abs(overlap - minimum) <= error) or (0 < overlap <= _mm(stack.roundoff)):
        unresolved.append("overlap_resolution")
    verdict = "fail" if reasons else "unknown" if unresolved else "pass"
    return dict(**result, status=verdict, reasons=reasons, unresolved=unresolved)


def _shaft_clearance(stack, shank):
    if shank["status"] != "pass":
        return {"status": "unknown", "reason": "unverified_shank"}
    # Explicit cylindrical envelope out to the actual tip, including the
    # portion beyond a through exit. Include even undeclared obstacles.
    gauge = dict(
        id="shaft",
        design=tube(0, shank["radius_mm"], -shank["tip_mm"], 0),
        frame=stack.frame.to_dict(),
        minimum_mm=0,
        instances=[k for k in stack.scene.instances if k != stack.ids[0]],
    )
    return stack.scene.check_gauges([gauge], positions=stack.pose)


def _confirm(row, proofs, *labels):
    """Make a missing annulus visible on its own seat, shank or bore."""
    if row["status"] != "pass":
        return
    states = {tag: proofs.get(tag, "unknown") for tag in labels}
    row["regions"] = states
    result = status([{"status": state} for state in states.values()])
    if result != "pass":
        row.update(status=result, reason="unconfirmed_region")


def _driver(stack, driver):
    if driver is None:
        return {"status": "not_run"}
    fields(driver, "driver", ("design", "travel_mm"), ("minimum_mm", "segments", "refine"))
    travel = positive(driver["travel_mm"], "driver.travel_mm")
    source = resolve(driver["design"])
    key = recipe_id(source, "installed_driver", None)
    source["features"].append(
        dict(id=key, op="transform", source=source["result"], frame=stack.frame.to_dict())
    )
    source["result"] = key
    request = dict(
        id="driver",
        design=source,
        approach=list(stack.frame.direction((0, 0, travel))),
        minimum_mm=number(driver.get("minimum_mm", 0), "driver.minimum_mm", nonnegative=True),
        segments=driver.get("segments", 1),
        refine=driver.get("refine", 10),
    )
    result = check_tool(stack.scene, request, positions=stack.pose)
    return {**result, "request": request}


def _reference(stack, reference, external):
    if reference is None:
        return {"status": "not_run"}
    fields(reference, "reference", ("item",), ("socket_depth_mm", "socket_phase_deg"))
    key = stack.ids[0]
    cap = hardware(**reference, frame=stack.local[key])
    if cap["spec"]["kind"] != "cap_screw":
        invalid("reference.item", "A cap screw reference is required")
    if "socket" in cap and stack.local[key] == Frame.identity():
        # Reuse the canonical drive comparison, including its independent
        # six-flat checks against near-coincidence Boolean results.
        geometry = _match(stack.parts[key], cap)
        checks = geometry["checks"].copy()
        checks.append({"kind": "socket", "status": geometry["status"], "flats": geometry["flats"]})
    else:
        kinds = ("inside", "keep_material")
        geometry = audit(
            stack.parts[key],
            dict(
                schema="os-mech/audit/1",
                units="mm",
                screen={"sample_walls": False},
                regions=[dict(id=k, kind=k, region=cap["design"]) for k in kinds],
            ),
        )
        checks = [r for r in geometry["checks"] if r.get("id") in kinds]
        if "socket" in cap:
            checks.append({"kind": "socket", "status": "unknown", "reason": "nonlocal_socket"})
    checks.append(thread_pair(external, cap["spec"]["designation"])["checks"][0])
    return dict(
        status=status(checks),
        checks=checks,
        spec=cap["spec"],
        subject_id=geometry["subject_id"],
        requirements_id=geometry["requirements_id"],
        scope="reference envelope in both containment directions and nominal callout",
    )


def tapped_joint(
    assembly,
    screw,
    layers,
    receiver,
    *,
    seat_radii_mm,
    external,
    internal,
    thread_depth_mm,
    end,
    minimum_engagement_mm,
    maximum_radial_gap_mm,
    wall_mm,
    minimum_bottom_clearance_mm=0,
    thread_start_mm=0,
    external_length_mm=None,
    seat_width_mm=0.1,
    frame=None,
    positions=None,
    driver=None,
    reference=None,
):
    """Check an installed screw through ordered layers into a blind or through tapped envelope."""
    scene = assembly if isinstance(assembly, Assembly) else Assembly(assembly)
    ids = _ids(scene, screw, layers, receiver)
    width = positive(seat_width_mm, "seat_width_mm")
    wall = positive(wall_mm, "wall_mm")
    depth = positive(thread_depth_mm, "thread_depth_mm")
    start = number(thread_start_mm, "thread_start_mm", nonnegative=True)
    length = (
        None if external_length_mm is None else positive(external_length_mm, "external_length_mm")
    )
    bottom_limit = number(
        minimum_bottom_clearance_mm, "minimum_bottom_clearance_mm", nonnegative=True
    )
    required = positive(minimum_engagement_mm, "minimum_engagement_mm")
    maximum = positive(maximum_radial_gap_mm, "maximum_radial_gap_mm")
    choice(end, ("blind", "through"), "end")
    if end == "through" and bottom_limit:
        invalid("minimum_bottom_clearance_mm", "Through holes have no floor")
    pair = thread_pair(external, internal)
    callout = pair["checks"][0].copy()
    if pair["left"]["sex"] != "external" or pair["right"]["sex"] != "internal":
        callout.update(status="fail", reason="reversed_thread_roles")
    major = pair["left"]["major_mm"]
    radii = [
        positive(r, f"seat_radii_mm[{i}]")
        for i, r in enumerate(array(seat_radii_mm, "seat_radii_mm"))
    ]
    if len(radii) != len(ids) - 1 or any(r <= width / 2 for r in radii):
        invalid("seat_radii_mm", "Supply one positive bearing annulus per interface")
    if min(wall, width) <= 1e-6:
        invalid("wall_mm" if wall <= 1e-6 else "seat_width_mm", "Use a width above 1e-6 mm")
    local = frame_of(frame)
    criteria = dict(
        instances=ids,
        seat_radii_mm=radii,
        seat_width_mm=width,
        external=external,
        internal=internal,
        thread_depth_mm=depth,
        thread_start_mm=start,
        external_length_mm=length,
        minimum_engagement_mm=required,
        minimum_bottom_clearance_mm=bottom_limit,
        end=end,
        maximum_radial_gap_mm=maximum,
        wall_mm=wall,
        frame=local.to_dict(),
        driver=driver,
        reference=reference,
    )
    stack = Stack(scene, ids, local, positions)
    intervals = stack.measure(radii)
    seats, measured = stack.seats(radii, width)
    shank = _shank(stack, major)
    bore = _bore(stack, major, maximum, wall)
    bottom = _bottom(stack, shank, bore, end, bottom_limit)
    material = stack.proofs()
    proofs = {c["id"]: c["status"] for p in material["parts"] for c in p["checks"]}
    for i, seat in enumerate(seats):
        _confirm(seat, proofs, f"bearing{i}", f"support{i}")
    _confirm(shank, proofs, "core", "shaft_limit")
    _confirm(bore, proofs, "wall")
    _confirm(bottom, proofs, "passage", *(["floor"] if end == "blind" else []))
    engagement = _engagement(stack, shank, bore, depth, start, length, required)
    passage = _shaft_clearance(stack, shank)
    checks = [
        callout,
        dict(kind="stations", status="pass" if intervals["complete"] else "unknown"),
        dict(kind="seats", status=status(seats)),
        *[
            dict(kind=k, status=row["status"])
            for k, row in (
                ("shank", shank),
                ("bore", bore),
                ("engagement", engagement),
                ("bottom", bottom),
                ("material", material),
                ("shaft_clearance", passage),
            )
        ],
    ]
    stack_status = status(checks)
    access = _driver(stack, driver)
    match = _reference(stack, reference, external)
    checks.extend(
        [
            dict(kind="driver", status=access["status"]),
            dict(kind="reference", status=match["status"]),
        ]
    )
    return packet(
        "tapped-joint",
        status=status(checks),
        stack_status=stack_status,
        checks=checks,
        criteria_id=digest(criteria),
        criteria=criteria,
        assembly_id=intervals["assembly_id"],
        pose_id=intervals["pose_id"],
        positions=stack.pose,
        frame=stack.frame.to_dict(),
        intervals=intervals,
        seats=seats,
        layers=measured,
        shank=shank,
        bore=bore,
        engagement=engagement,
        bottom=bottom,
        external=pair["left"],
        internal=pair["right"],
        material=material,
        shaft_clearance=passage,
        driver=access,
        reference=match,
        scope="station samples, protected annuli and nominal thread windows at one installed pose",
        unchecked=[
            "thread form, class and actual formed length",
            "preload, torque and strength",
            "driver engagement and turning",
            "assembly sequence and tolerances",
            *(["driver path"] if driver is None else []),
            *(["catalog shape"] if reference is None else []),
        ],
    )
