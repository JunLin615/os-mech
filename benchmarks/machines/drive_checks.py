"""Independent controls for three delivered assemblies, using the public OS Mech API."""

from math import acos, cos, hypot, isclose, pi, radians, sin, sqrt

from os_mech import Assembly, check_gauges, check_group_motion, probe_segments


def _expect(label, actual, expected):
    if actual != expected:
        raise ValueError(f"{label}: expected {expected!r}, got {actual!r}")


def _near(label, actual, expected):
    if not isclose(actual, expected, rel_tol=0.0, abs_tol=1e-5):
        raise ValueError(f"{label}: expected {expected}, got {actual}")


def _pair(scene, left, right, **pose):
    criterion = {
        "id": f"{left}_{right}",
        "kind": "clearance",
        "left": left,
        "right": right,
        "minimum_mm": 0,
    }
    request = {"schema": "os-mech/assembly-requirements/1", "units": "mm", "checks": [criterion]}
    report = scene.report(request, positions=pose)
    (row,) = report["checks"]
    _expect("pair", (row["left"], row["right"]), (left, right))
    _expect("pair status", report["status"], row["status"])
    return {
        **row,
        "assembly_id": report["assembly_id"],
        "pose_id": report["pose_id"],
        "requirements_id": report["requirements_id"],
        "positions": report["positions"],
    }


def _bend(scene, x, expected_tail):
    """Locate the centre of a 15 mm rolling bend by probing through its nose."""
    _expect("drive coordinates", scene.positions(), {"slide": x, "rotor": -9 * x, "idler": -9 * x})
    reader_x = scene.frames()["reader"].origin[0]
    _near("reader station", reader_x, x)
    contact = _pair(scene, "reader", "ribbon")
    _near("reader contact gap", contact["gap_mm"], 0)
    _expect("reader overlap", contact["interference_mm3"], 0)
    # Contact is a measurement here. An unresolved contact cannot certify a seat.
    if contact["status"] == "unknown":
        _expect("reader contact guard", contact["reason"], "unresolved_contact")
    else:
        _expect("reader contact", contact["status"], "pass")
    probe = {"id": "nose", "start_mm": [0, 70, 25], "end_mm": [125, 70, 25]}
    report = probe_segments(scene, [probe], instances=["ribbon"])
    _expect("nose crossing", report["status"], "blocked")
    (event,) = report["paths"][0]["events"]
    _expect("nose instance", event["instance"], "ribbon")
    (span,) = event["intervals"]
    _near("ribbon thickness", span["thickness_mm"], 0.4)
    centre = (span["start_mm"] + span["end_mm"]) / 2 - 15
    tail = centre - reader_x
    _near("moving straight length", tail, expected_tail)
    length = scene.parts["flex"].volume_mm3 / (10 * 0.4)
    _near(
        "two straight legs, two 6 mm inserts and half a circle",
        length,
        centre + tail + 12 + 15 * pi,
    )
    return {
        "reader_contact": contact,
        "probe_query_id": report["query_id"],
        "bend_x_mm": centre,
        "moving_straight_mm": tail,
        "total_length_mm": length,
        "straight_requirement": "pass" if min(centre, tail) >= 10 else "fail",
    }


def _carriage(scene, read_fixture):
    home = _bend(scene, 0, 60)
    stale = _pair(scene, "reader", "ribbon", slide=5)
    _expect("stale slide", (stale["status"], stale["reason"]), ("fail", "interference"))
    _near("stale overlap", stale["interference_mm3"], 5 * 10 * 0.4)
    end = _bend(Assembly(read_fixture("positions/R75/assembly.json")), 75, 22.5)
    short = _bend(Assembly(read_fixture("variants/short_at_work_end/assembly.json")), 75, 8.5)
    _near("constant ribbon length", end["total_length_mm"], home["total_length_mm"])
    _near("ribbon cut error", end["total_length_mm"] - short["total_length_mm"], 28)
    return {"stale_slide": stale, "ribbon_travel": {"home": home, "work_end": end, "short": short}}


def _hood(scene, retained):
    # Restrict the inventory to the tray, hood and optional retained fastener.
    fixed = ["tray", "cap1"] if retained else ["tray"]
    request = {
        "moving": ["hood"],
        "fixed": fixed,
        "removed": sorted(set(scene.instances) - set(fixed) - {"hood"}),
        "direction": "removal",
        "approach": [0, 0, 1],
        "segments": 2,
        "refine": 1,
    }
    report = check_group_motion(scene, request)
    by_fixed = {row["fixed"]: row for row in report["pairs"]}
    _expect("hood scope", sorted(by_fixed), sorted(fixed))
    tray = by_fixed["tray"]
    _expect("tray path", (tray["status"], tray["coverage"]), ("pass", "complete"))
    lower_bound = tray["path"]["lower_bound_mm"]
    if not 0.5 <= lower_bound <= 0.8 + 1e-5:
        raise ValueError(f"Hood clearance bound outside the 0.5 to 0.8 mm interval: {lower_bound}")
    if retained:
        hit = report["first_obstruction"]
        _expect("retained screw", report["status"], "fail")
        _expect(
            "obstruction",
            (hit["moving"], hit["fixed"], hit["reason"]),
            ("hood", "cap1", "interference"),
        )
        witness = by_fixed["cap1"]["path"]["witness"]
        _expect("cap1 witness", (witness["status"], witness["reason"]), ("fail", "interference"))
        _near("first failing sample", hit["witness_t"], 0.5)
        _near("sample time", witness["t"], hit["witness_t"])
        _near("annular overlap", witness["interference_mm3"], pi * (2.75**2 - 1.8**2) * 0.5)
    else:
        _expect("removed screw", (report["status"], report["first_obstruction"]), ("pass", None))
    return {
        key: report[key]
        for key in (
            "assembly_id",
            "subject_id",
            "request_id",
            "status",
            "pairs",
            "first_obstruction",
        )
    }


def _fan(scene, doc, shift):
    frame = scene.instances["fan"]["frame"]
    x, y, z = frame["origin"]
    gauge = {
        "id": "staged_fan",
        "design": doc["parts"]["fan"],
        "frame": {**frame, "origin": [x, y - shift, z]},
        "minimum_mm": 0.5,
        "instances": ["pillar4"],
    }
    report = check_gauges(scene, [gauge], accelerate=False)
    (row,) = report["checks"][0]["instances"]
    _expect("staging target", (row["instance"], row["method"]), ("pillar4", "exact"))
    _expect("staging status", row["status"], report["status"])
    if shift == 8:
        _expect("fan insertion station", report["status"], "pass")
        _near("fan corner to post", row["gap_mm"], hypot(59 - 56, 118.5 - 112) - 4)
        _near("fan overlap", row["interference_mm3"], 0)
    else:
        _expect("mis-staged fan", (report["status"], row["reason"]), ("fail", "interference"))
        # At this station the corner cuts a circular segment 1.5 mm high from the post.
        area = 4**2 * acos(3 / 4) - 3 * sqrt(4**2 - 3**2)
        _near("fan clipping pillar4", row["interference_mm3"], 1.5 * area)
    return {**row, "shift_mm": shift, "query_id": report["query_id"]}


def _cylinder(name, origin, axis, height):
    feature = {"id": "pin", "op": "cylinder", "origin": [0, 0, 0], "radius": 0.2, "height": height}
    return {
        "id": name,
        "design": {
            "schema": "os-mech/design/1",
            "units": "mm",
            "features": [feature],
            "result": "pin",
        },
        "frame": {"origin": origin, "x": [1, 0, 0] if axis[2] else [0, 0, 1], "z": axis},
        "minimum_mm": 0.01,
    }


def _off(scene, angle):
    """Each solid bridge overlaps the central inlet and its own outlet at z=4.2."""
    _expect("OFF position", scene.positions(), {"spindle": 0, "index_pin": 0})
    x, y = 18 * cos(radians(angle)), 18 * sin(radians(angle))
    # Bisect the overlap of the compact bore and groove. Reuse that offset on both valves.
    offset = (18 * sin(radians(20)) + 3 - 3.8) / 2
    gauges = [_cylinder("inlet", [0, 0, -25], [0, 0, 1], 29.4)]
    lines = []
    for side, sign in (("A", -1), ("B", 1)):
        lines.append({"id": side, "start_mm": [x, sign * y, -25], "end_mm": [x, sign * y, 4.4]})
        edge_y = sign * (y - offset)
        length = hypot(x, edge_y)
        gauges.append(_cylinder(side + "_out", [x, edge_y, -25], [0, 0, 1], 29.4))
        gauges.append(
            _cylinder(side + "_link", [0, 0, 4.2], [x / length, edge_y / length, 0], length)
        )

    probes = probe_segments(scene, lines)
    _expect("centre lines", probes["by_path"], {"blocked": 2, "clear": 0, "unknown": 0})
    _expect("unresolved centre probes", probes["coverage"]["unresolved_pairs"], 0)
    thickness = {}
    for path in probes["paths"]:
        (event,) = path["events"]
        _expect("centre obstruction", event["instance"], "spindle")
        (span,) = event["intervals"]
        thickness[path["id"]] = span["thickness_mm"]
        _near("spindle occupancy", span["thickness_mm"], 4.4 - 1.7)

    report = check_gauges(scene, gauges)
    _expect("OFF pair coverage", (report["pair_count"], report["complete"]), (75, True))
    _expect("OFF scope", [c["id"] for c in report["checks"]], [g["id"] for g in gauges])
    compact = angle == 20
    _expect("OFF connected gauges", report["status"], "pass" if compact else "fail")
    spindle = {}
    for check in report["checks"]:
        name = check["id"]
        rows = {row["instance"]: row for row in check["instances"]}
        _expect("OFF targets", sorted(rows), sorted(scene.instances))
        failures = {i for i, row in rows.items() if row["status"] != "pass"}
        _expect(name, failures, set() if compact or name == "inlet" else {"spindle"})
        row = rows["spindle"]
        spindle[name] = {k: row[k] for k in ("status", "gap_mm", "interference_mm3")}
        if name.endswith("_out"):
            _near("outlet bore clearance", rows["housing"]["gap_mm"], 3 - offset - 0.2)
            if compact:
                _near("compact outlet clearance", row["gap_mm"], 3.8 - (y - offset) - 0.2)
            else:
                _near("OFF blocked gauge", row["interference_mm3"], pi * 0.2**2 * 2.7)
    return {
        "angle_deg": angle,
        "assembly_id": report["assembly_id"],
        "centre_query_id": probes["query_id"],
        "centre_blocked_mm": thickness,
        "gauge_query_id": report["query_id"],
        "gauge_status": report["status"],
        "pair_count": report["pair_count"],
        "spindle": spindle,
        "crossfeed_witness": report["status"] == "pass",
    }


def _pin_overlap(lift):
    """Integrate the pin area outside the OFF bore at a fixed six-degree rotation."""
    if lift >= 4:
        return 0
    offset = 2 * 24 * sin(radians(3))
    bore = 2.1

    def blocked_area(radius):
        # Split two intersecting circles at their common chord.
        x = (offset**2 + radius**2 - bore**2) / (2 * offset)
        return (
            radius**2 * acos(-x / radius)
            - bore**2 * acos((offset - x) / bore)
            + offset * sqrt(radius**2 - x**2)
        )

    depth = 4 - lift
    step = min(0.55, depth) / 256
    taper = step * sum(blocked_area(1.45 + (i + 0.5) * step) for i in range(256))
    return taper + max(depth - 0.55, 0) * blocked_area(2)


def _valve(scene, read_fixture):
    pins = {}
    for lift in (0, 3, 7):
        overlap = _pin_overlap(lift)
        row = _pair(scene, "index_pin", "cover", spindle=6, index_pin=lift)
        expected = ("fail", "interference") if overlap else ("pass", "clear")
        _expect(f"pin lift {lift}", (row["status"], row["reason"]), expected)
        _near("pin overlap", row["interference_mm3"], overlap)
        _near("pin gap", row["gap_mm"], max(lift - 4, 0))
        pins[str(lift)] = row
    compact = Assembly(read_fixture("evidence/compact/assembly.json"))
    return {"pin_at_6_deg": pins, "off": {"nominal": _off(scene, 75), "compact": _off(compact, 20)}}


def check(name, assembly_doc, read_fixture):
    """Check a parsed case. read_fixture loads parsed JSON relative to this case's result/."""
    scene = Assembly(assembly_doc)
    if name == "carriage":
        return _carriage(scene, read_fixture)
    if name == "chassis":
        return {
            "hood_start": {"released": _hood(scene, False), "retained": _hood(scene, True)},
            "fan_stage": {
                "forward_8": _fan(scene, assembly_doc, 8),
                "forward_20": _fan(scene, assembly_doc, 20),
            },
        }
    if name == "valve":
        return _valve(scene, read_fixture)
    raise ValueError(f"Unknown drive case {name!r}")
