"""Geometric transfer, release and fault witnesses for the clamp and counter fixtures."""

from __future__ import annotations

from copy import deepcopy
from math import acos, asin, atan, atan2, cos, degrees, hypot, isclose, sin, sqrt

from os_mech import Assembly, Frame, material_intervals


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _near(value, target, label, tol=2e-5):
    _require(
        isclose(value, target, abs_tol=tol, rel_tol=0), f"{label} expected {target}, got {value}"
    )
    return value


def _feature(doc, part, key):
    for feature in doc["parts"][part]["features"]:
        if feature["id"] == key:
            return feature
    raise ValueError(f"Missing {part}.{key}")


def _pair(scene, left, right, *, pose=None, gap=0, overlap=0):
    """Check exact solids, preserving the solver's zero-clearance uncertainty."""
    request = {
        "schema": "os-mech/assembly-requirements/1",
        "units": "mm",
        "checks": [
            {"id": "fit", "kind": "clearance", "left": left, "right": right, "minimum_mm": 0}
        ],
    }
    (row,) = scene.report(request, positions=pose)["checks"]
    label = f"{left}/{right} at {pose or scene.positions()}"
    if overlap:
        expected = ("fail", "interference")
    elif gap:
        expected = ("pass", "clear")
    else:
        expected = ("unknown", "unresolved_contact")
    _require((row["status"], row["reason"]) == expected, f"{label} expected {expected}, got {row}")
    _near(row["gap_mm"], gap, label + " gap", 2e-5 if gap else 1e-6)
    _near(
        row["interference_mm3"],
        overlap,
        label + " volume",
        max(1e-7, overlap * 0.001) if overlap else 0,
    )
    return {k: row[k] for k in ("left", "right", "status", "reason", "gap_mm", "interference_mm3")}


def _spans(scene, part, start, end, count, pose=None):
    """Measure distances along a single world chord in each local solid frame."""
    local = scene.frames(pose)[part].inverse()
    report = material_intervals(scene.parts[part], local.point(start), local.point(end))
    status = "ok" if count else "empty"
    _require(
        report["status"] == status and len(report["intervals"]) == count,
        f"{part} expected {count} spans from {start} to {end}, got {report}",
    )
    return [(i["start_mm"], i["end_mm"]) for i in report["intervals"]]


def _xz(frame):
    return frame.origin[0], frame.origin[2]


def _pins(scene, pose=None):
    frames = scene.frames(pose)
    return [_xz(frames[f"pin_{name}"]) for name in "ABCD"]


def _early_stop(doc, closed):
    """Solve the same four-bar branch with the handle stopped at 62 degrees."""
    changed = deepcopy(doc)
    angle = 62.0
    (ax, az), (bx, bz), (cx, cz), (dx, dz) = _pins(closed, {"crank": angle, "rocker": 0})
    r = hypot(dx - bx, dz - bz)
    side = hypot(cx - bx, cz - bz)
    link = _feature(doc, "link", "D")["frame"]["origin"][0]
    # D is clockwise from BC as viewed in the XZ plane.
    direction = atan2(cz - bz, cx - bx) - acos((r * r + side * side - link * link) / (2 * r * side))
    rocker = degrees(atan2(sin(direction), cos(direction)) - atan2(dz - bz, dx - bx))
    dx, dz = bx + r * cos(direction), bz + r * sin(direction)
    pose = {
        "crank": angle,
        "rocker": rocker,
        "link_R": degrees(atan2(dz - cz, dx - cx)) - angle,
        "plunger": 0,
    }
    frames = closed.frames(pose)
    button = _feature(doc, "plunger", "button")
    sheet_top = _feature(doc, "coupon", "sheet")["size"][2]
    free = frames["plunger"].point(button["center"])[2] - button["radius"]
    pose["plunger"] = (sheet_top - free) / frames["plunger"].z[2]
    # Move the physical rear stop up to the lower edge of the actual handle.
    stop = _feature(changed, "bed", "shut_stop")
    edge = stop["origin"][0] + stop["size"][0]
    arm = _feature(doc, "crank", "lever")
    x, _, z = frames["crank"].direction(arm["frame"]["x"])
    height = az + (z * (edge - ax) - arm["profile"]["start"][1]) / x
    stop["size"][2] = height - stop["origin"][2]
    for node in changed["instances"]:
        if node["id"] in pose:
            node["joint"]["value"] = pose[node["id"]]
    # The compressed spring has a different solid envelope.
    for point in _feature(changed, "spring", "envelope")["profile"]:
        if point[1] > 0:
            point[1] += closed.positions()["plunger"] - pose["plunger"]
    return Assembly(changed), height


def _toggle(doc, read):
    closed = Assembly(doc)
    early, height = _early_stop(doc, closed)
    states = {
        "open": Assembly(read("open.json")),
        "straight": Assembly(read("dead.json")),
        "closed": closed,
        "early_stop": early,
    }
    ball = _feature(doc, "plunger", "button")["center"]
    straight = states["straight"].positions()["crank"]
    _near(straight, 66.370622, "straight input angle")
    result = {}
    for name, scene in states.items():
        (ax, az), (bx, bz), (cx, cz), (dx, dz) = _pins(scene)
        length = hypot(dx - ax, dz - az)
        offset = ((dx - ax) * (cz - az) - (dz - az) * (cx - ax)) / length
        _near(hypot(cx - ax, cz - az), 17, "AC")
        _near(hypot(dx - cx, dz - cz), 17.92849839, "CD")
        _near(hypot(dx - bx, dz - bz), hypot(28, 14), "BD")
        # Differentiate the fixed CD length. At fixed plunger stroke a positive
        # ball height derivative means upward reaction drives further closure.
        numerator = (cx - ax) * (dz - cz) - (cz - az) * (dx - cx)
        denominator = (dx - bx) * (dz - cz) - (dz - bz) * (dx - cx)
        ball_x = scene.frames()["plunger"].point(ball)[0]
        lever = (ball_x - bx) * numerator / denominator
        input_angle = scene.positions()["crank"]
        stroke = scene.positions()["plunger"]
        result[name] = {
            "input_deg": input_angle,
            "over_center_deg": input_angle - straight,
            "knee_offset_mm": offset,
            "stroke_mm": stroke,
            "upward_reaction_arm_mm": lever,
            "foot": _pair(scene, "plunger", "coupon", gap=14.8140615 if name == "open" else 0),
            "stop": _pair(scene, "crank", "bed", gap=0.4 if name == "straight" else 0),
            "link_pin": _pair(scene, "link_R", "pin_D", gap=0.03),
            "spring_seat": _pair(scene, "spring", "sleeve"),
        }
    _near(result["open"]["input_deg"], 0, "open handle")
    _require(result["open"]["knee_offset_mm"] < -14, "Open knee on wrong side")
    _near(result["straight"]["knee_offset_mm"], 0, "straight knee")
    _near(result["straight"]["stroke_mm"], 1, "peak preload")
    for key, angle, stroke, arm in (
        ("closed", 76.5, 0.602336, 4.52416),
        ("early_stop", 62, 0.92565, -1.95572),
    ):
        row = result[key]
        _near(row["input_deg"], angle, key)
        _near(row["stroke_mm"], stroke, key)
        _near(row["upward_reaction_arm_mm"], arm, key)
        accepted = (
            3 <= row["over_center_deg"] <= 12
            and row["knee_offset_mm"] > 0
            and row["upward_reaction_arm_mm"] > 0
            and 0.2 <= row["stroke_mm"] <= 1
        )
        _require(accepted == (key == "closed"), f"Unexpected clamp verdict at {key}")
        row["retains_preload_over_center"] = accepted
    result["early_stop"]["stop_height_mm"] = height
    result["rigid_foot_at_closure"] = _pair(
        closed, "plunger", "coupon", pose={"plunger": 0}, overlap=4.89896
    )
    return result


def _squeeze(scene, *, thick=False, long_pins=False):
    # Keep the arm measurement local. The global lid/board minimum can occur on a standoff.
    start, end = (0, -22, 5.8), (0, 22, 5.8)
    left, right = _spans(scene, "lid", start, end, 2)
    (board,) = _spans(scene, "pcb", start, end, 1)
    margins = [board[0] - left[1], right[0] - board[1]]
    for gap in margins:
        _near(gap, -0.261997 if thick else 0.736586, "Arm to PCB on central chord")
    result = {
        "board_chord_margins_mm": margins,
        "board": _pair(
            scene, "lid", "pcb", overlap=1.371618 if thick else 0, gap=0 if thick else 0.2
        ),
        "seam": _pair(scene, "lid", "tray"),
        "tool_contacts": [
            _pair(scene, target, tool)
            for target in ("lid", "tray")
            for tool in ("tool_N", "tool_S")
        ],
    }
    if not thick:
        # This is a fixed-shape clearance sample, without re-solving arm deflection.
        result["frozen_shape_lift_1mm"] = _pair(
            scene, "lid", "tray", pose={"lid": 1.0}, gap=0.111791 if long_pins else 0.215972
        )
    return result


def _snap(doc, read):
    scene = Assembly(doc)
    short = Assembly(read("states/short_hook.json"))
    pull = {"lid": 1.45}
    result = {
        "seated": _pair(scene, "lid", "tray"),
        "rigid_pull": _pair(scene, "lid", "tray", pose=pull, overlap=12.49868),
        "short_hook_seated": _pair(short, "lid", "tray"),
        "short_hook_misses": _pair(short, "lid", "tray", pose=pull, gap=0.186787),
        "dual": _squeeze(Assembly(read("states/nominal_squeezed.json"))),
        "thick_arm": _squeeze(Assembly(read("states/thick_arm_squeezed.json")), thick=True),
    }
    for key, stroke, gap, volume in (
        ("trigger", 0.9, 0.55, 0),
        ("hard_stop", 1.45, 0, 0),
        ("overtravel", 1.55, 0, 9.142035),
    ):
        pose = {"key": stroke, "plunger": stroke}
        result[key] = {
            "stroke_mm": stroke,
            "button": _pair(scene, "key", "plunger", pose=pose),
            "switch": _pair(scene, "key", "switch", pose=pose, gap=gap, overlap=volume),
        }
    return result


def _guide_margins(scene, expected):
    """Signed margins between the two posts and bores along transverse chords."""
    margins = []
    for x in (-23.5, 23.5):
        start, end = (x, -13, 20.65), (x, -5, 20.65)
        posts = _spans(scene, "tray", start, end, int(expected is not None))
        walls = _spans(scene, "lid", start, end, 2)
        if posts:
            gap = min(posts[0][0] - walls[0][1], walls[1][0] - posts[0][1])
            margins.append(_near(gap, expected, "Guide margin"))
    return margins


def _transfer(doc, scene, alternate):
    # With the tool withdrawn the outer shoulder on each bent arm is the
    # highest of the furthest-out points on its extruded section.
    shoulders = []
    for side in ("north", "south"):
        feature = _feature(doc, "lid", side + "_arm")
        outline = feature["profile"]["segments"]
        xy = max(seg["line"] for seg in outline if "line" in seg)
        frame = scene.frames()["lid"].compose(Frame.from_dict(feature["frame"]))
        shoulders.append(frame.point((*xy, 0))[2])
    window = _feature(doc, "tray", "window_N")
    sill = window["frame"]["origin"][2] - window["profile"]["start"][1]
    _near(sill, 8.85, "Window ceiling")
    _require(shoulders[0] > sill > shoulders[1], "N and S shoulders must straddle window ceiling")
    targets = (8.913309, 8.799786) if alternate else (9.422287, 8.754134)
    for actual, target in zip(shoulders, targets, strict=True):
        _near(actual, target, "Transfer shoulder")
    return {"window_top_mm": sill, "north_south_shoulder_z_mm": shoulders}


def _snap_robust(doc, read):
    home = Assembly(doc)
    result = {
        "home_guide_margins_mm": _guide_margins(home, 0.107148),
        "dual": _squeeze(Assembly(read("states/dual_depress.json")), long_pins=True),
    }
    for state in (
        "original_roll",
        "blocked_top",
        "original_transfer",
        "blocked_transfer",
        "alternate_transfer_07",
    ):
        variant = read(f"states/{state}.json")
        scene = Assembly(variant)
        before = state in ("original_roll", "blocked_top")
        blocked = state in ("blocked_top", "blocked_transfer")
        alternate = state == "alternate_transfer_07"
        lid = scene.frames()["lid"]
        heights = [lid.point((0, y, 10))[2] - 10 for y in (19, -19)]
        shift = lid.point((0, 0, 10))[1]
        _near(heights[0], 0.50 if alternate else 1.03, "North lift")
        _near(heights[1], 0.09 if alternate else 0.03, "South lift")
        _near(shift, 0.043 if alternate else 0, "Transverse shift")
        tools = sorted(n for n in scene.frames() if n.startswith("tool_"))
        _require(tools == (["tool_N"] if before else []), f"Wrong tools for {state}")
        expected = -0.160464 if blocked else (0.038950 if alternate else None)
        row = {
            "north_south_lift_mm": heights,
            "shift_mm": shift,
            "tools": tools,
            "roll_deg": degrees(asin(-lid.z[1])),
            "guide_chord_margins_mm": _guide_margins(scene, expected),
            "shells": _pair(
                scene,
                "lid",
                "tray",
                gap=0.03 if before and not blocked else 0,
                overlap=1.456842 if blocked else 0,
            ),
            "board": _pair(scene, "lid", "pcb", gap=0.369512 if alternate else 0.424668),
            "display": _pair(scene, "lid", "lcd", gap=0.752349 if alternate else 0.712370),
            "key": _pair(scene, "key", "plunger", gap=0.262500 if alternate else 0.452947),
        }
        if before:
            row["tool_contacts"] = [_pair(scene, part, "tool_N") for part in ("lid", "tray")]
        else:
            row.update(_transfer(variant, scene, alternate))
        result[state] = row
    result["dual_only_requirement"] = "not_met"
    return result


def _drive(north, south):
    # Nominal pin centre equations. The yoke angle is in degrees.
    return {
        "pushN": north,
        "pushS": south,
        "bearing": (south - north) / 2,
        "yoke": -degrees(atan((north + south) / 10)),
    }


def _roll_checks(hold):
    """Pose the lid about the z=14 seam with the yoke at maximum upward float."""
    result = {}
    for name, high, low, shift, volume in (
        ("large", 1.03, 0.03, 0, 1.245085),
        ("small_shift", 0.50, 0.09, 0.043, 0.418224),
        ("small_centered", 0.485, 0.120, 0, 0.412107),
        ("edge_contact", 0.237259445353218, 0.047259445353218, 0, 0),
    ):
        doc = deepcopy(hold)
        nodes = {n["id"]: n for n in doc["instances"]}
        sine = (high - low) / 38
        cosine = sqrt(1 - sine * sine)
        origin = (0, shift + 14 * sine, (high + low) / 2 + 14 * (1 - cosine))
        del nodes["lid"]["joint"]
        nodes["lid"]["frame"] = Frame(origin=origin, z=(0, -sine, cosine)).to_dict()
        nodes["yoke"]["frame"]["origin"][2] = 0.10
        scene = Assembly(doc)
        row = {
            "north_south_lift_mm": [high, low],
            "shift_mm": shift,
            "held": _pair(scene, "lid", "yoke", overlap=volume),
        }
        if not volume:
            # Isolate the pair: the forced return is a counterfactual yoke pose.
            zero = _drive(0, 0)
            row["forced_return"] = _pair(scene, "lid", "yoke", pose=zero, overlap=0.00036362)
            start, end = (0, 15.67, 8), (0, 15.67, 13)
            (toe,) = _spans(scene, "lid", start, end, 1, zero)
            (bar,) = _spans(scene, "yoke", start, end, 1, zero)
            common = min(toe[1], bar[1]) - max(toe[0], bar[0])
            row["shared_chord_mm"] = _near(common, 0.000570174, "Yoke return chord", 1e-6)
        result[name] = row
    return result


def _interlock(doc, read):
    scene = Assembly(doc)
    n_only = {"pushN": 1.6}
    linked = _drive(1.6, 0)
    hold = read("states/hold_N.json")
    result = {
        "seated": _pair(scene, "lid", "yoke", gap=0.12),
        "stale_link": _pair(scene, "pushN", "yoke", pose=n_only, overlap=1.662010),
        "stale_spring": _pair(scene, "pushN", "springN", pose=n_only, overlap=3.892559),
        "linked_pin": _pair(scene, "pushN", "yoke", pose=linked, gap=0.05),
        "linked_stale_spring": _pair(scene, "pushN", "springN", pose=linked, overlap=3.892559),
        "single_side_roll": _roll_checks(hold),
    }
    # Full return on the centre line is incompatible with the raised hook
    # between 0.12 and 3.07 mm at zero yoke float. Bracket both ends.
    result["zero_drive"] = [
        {"lift_mm": h, **_pair(scene, "lid", "yoke", pose={"lid": h}, gap=gap, overlap=volume)}
        for h, gap, volume in (
            (0.11, 0.01, 0),
            (0.13, 0, 0.1584),
            (0.7, 0, 9.1872),
            (3.06, 0, 0.1584),
            (3.08, 0.01, 0),
            (3.4, 0.33, 0),
        )
    ]
    for name, north, south, tools, gap, volume in (
        ("hold_N", 1.6, 0, ["toolN"], 0, 2.663991),
        ("cross", 1.6, 1.6, ["toolN", "toolS"], 0.847256, 0),
        ("short_blade_blocked", 0.95, 0.95, ["toolN", "toolS"], 0, 1.573011),
        ("lost_restore", 1.6, 1.6, ["toolN"], 0.847256, 0),
    ):
        state = Assembly(hold if name == "hold_N" else read(f"states/{name}.json"))
        _require(
            sorted(k for k in state.frames() if k.startswith("tool")) == tools, name + " tools"
        )
        for key, position in _drive(north, south).items():
            _near(state.positions()[key], position, f"{name} {key}")
        _near(state.positions()["lid"], 0 if name == "hold_N" else 0.7, name + " lift")
        row = {
            "tools": tools,
            "strokes_mm": [north, south],
            "drive_clearances": [_pair(state, "push" + s, "yoke", gap=0.05) for s in "NS"],
            "springs": [_pair(state, "push" + s, "spring" + s) for s in "NS"],
            "tool_contacts": [_pair(state, t, "push" + t[-1]) for t in tools],
            "lift_0_7mm": _pair(state, "lid", "yoke", pose={"lid": 0.7}, gap=gap, overlap=volume),
        }
        if name == "cross":
            # Only the hook/yoke pair is queried at these prescribed partial returns.
            row["before_return_contact"] = _pair(
                state, "lid", "yoke", pose=_drive(1.3, 1.3), gap=0.112405
            )
            row["past_return_contact"] = _pair(
                state, "lid", "yoke", pose=_drive(1.205128, 1.205128), overlap=0.040392
            )
        result[name] = row
    result["single_tool_opening"] = "undetermined"
    return result


def check(name, assembly_doc, read_fixture):
    """Check one case and return JSON evidence. All fixture paths are relative to its result root."""
    checks = {
        "toggle": _toggle,
        "snap": _snap,
        "snap_robust": _snap_robust,
        "interlock": _interlock,
    }
    if name not in checks:
        raise ValueError(f"Unknown fixture group {name!r}")
    try:
        return checks[name](assembly_doc, read_fixture)
    except (KeyError, IndexError, TypeError, ZeroDivisionError) as exc:
        raise ValueError(f"{name} malformed station or measurement: {exc}") from exc
