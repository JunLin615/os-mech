"""Replay fixed axial support stations on seven isolated native part pairs."""

from math import isclose, radians, tan

from os_mech import Assembly, check_contacts

COUNTS = {
    "reducer": 53,
    "carriage": 79,
    "chassis": 81,
    "toggle": 81,
    "valve": 65,
    "indexer": 20,
    "snap": 18,
}
LIMIT = 0.00001
TILT = 0.02


def _require(ok, message):
    if not ok:
        raise ValueError(message)


def _near(actual, expected, label):
    _require(
        isclose(actual, expected, rel_tol=0, abs_tol=1e-7),
        f"{label} expected {expected}, got {actual}",
    )


def _stations(name, land):
    xs, ys = land["x_mm"], land["y_mm"]
    _require(xs == sorted(set(xs)) and ys == sorted(set(ys)), "Station axes must increase")
    patches = [[], []]
    for x, row in zip(xs, land["rows"], strict=True):
        _require(set(row) <= {"0", "1"}, "Invalid station mask")
        group = int(x >= (xs[0] + xs[-1]) / 2)
        for y, included in zip(ys, row, strict=True):
            if included == "1":
                patches[group].append([x, y, land["z_mm"]])
    _require(
        sum(map(len, patches)) == COUNTS[name] and all(patches), f"{name} station count changed"
    )
    return patches


def _scene(source, land, tilt):
    # The selected occurrences are world roots at zero joint displacement.
    # Reuse their product definitions and frames. Only the upper test joint changes.
    nodes = {i["id"]: i for i in source["instances"]}
    low, high = [nodes[n] for n in land["pair"]]
    for node in (low, high):
        _require(
            "parent" not in node and node.get("joint", {}).get("value", 0) == 0,
            f"Unexpected root placement for {node['id']}",
        )
    if tilt:
        joint = {
            "type": "revolute",
            "axis": [0, -1, 0],
            "pivot": [land["pivot_x_mm"], 0, land["z_mm"]],
            "value": 0,
            "limits": [0, TILT],
        }
    else:
        joint = {"type": "prismatic", "axis": [0, 0, 1], "value": 0, "limits": [-0.05, 0.05]}
    return Assembly(
        {
            "schema": source["schema"],
            "units": source["units"],
            "parts": {n["part"]: source["parts"][n["part"]] for n in (low, high)},
            "instances": [low, {**high, "joint": joint}],
        }
    )


def _patch(report, points, land, rise, tilt, limit):
    _require(report["complete"] is True, "Incomplete support samples")
    gaps = []
    failed = []
    for i, (station, point) in enumerate(zip(report["stations"], points, strict=True)):
        # Vertical distance from the original plane to the rotated plane.
        expected = rise + (point[0] - land["pivot_x_mm"]) * tan(radians(tilt))
        if expected < 0:
            verdict = ("fail", "common_material")
        elif expected > limit:
            verdict = ("fail", "missing_contact")
        else:
            verdict = ("pass", "within_gap_limit")
        label = f"{land['pair']} station {point}"
        _require(
            (station["status"], station["reason"]) == verdict,
            f"{label} expected {verdict}, got {station}",
        )
        for observed, target in zip(station["station_mm"], point, strict=True):
            _near(observed, target, label)
        _near(station["left_mm"][2], point[2], label + " exit")
        _near(station["right_mm"][2], point[2] + expected, label + " entry")
        _near(station["signed_gap_mm"], expected, label + " signed gap")
        _near(station["common_mm"], max(0, -expected), label + " common material")
        _near(station["margin_mm"], limit - expected, label + " margin")
        gaps.append(station["signed_gap_mm"])
        if verdict[0] == "fail":
            failed.append(i)
    _require(report["status"] == ("fail" if failed else "pass"), "Incorrect patch verdict")
    _require(report["first_problem"] == next(iter(failed), None), "Wrong first failing station")
    worst = report["worst_gap_station"]
    _require(type(worst) is int and 0 <= worst < len(gaps), "Missing worst station")
    _near(gaps[worst], max(gaps), "Worst station")
    _near(report["minimum_margin_mm"], limit - max(gaps), "Worst opening margin")
    return {"failed": len(failed), "gap_range_mm": [min(gaps), max(gaps)]}


def _trial(scene, land, groups, *, rise=0, tilt=0, limit=LIMIT):
    low, high = land["pair"]
    local = scene.frames()[low].inverse()
    patches = [
        {
            "relative_to": low,
            "normal": list(local.direction((0, 0, 1))),
            "depth_mm": 0.32,
            "location_tolerance_mm": LIMIT,
            "stations_mm": [list(local.point(p)) for p in points],
        }
        for points in groups
    ]
    rule = {
        "left": low,
        "right": high,
        "reason": "Axial bearing at the declared support plane",
        "maximum_gap_mm": limit,
        "patches": patches,
    }
    report = check_contacts(scene, [rule], positions={high: tilt or rise})
    (row,) = report["pairs"]
    _require(
        report["station_count"] == sum(map(len, groups)) and report["pair_count"] == 1,
        "Dropped support samples",
    )
    _require([row["left"], row["right"]] == land["pair"], "Reversed contact direction")
    samples = [
        _patch(patch, points, land, rise, tilt, limit)
        for patch, points in zip(row["patches"], groups, strict=True)
    ]
    status = "fail" if rise or tilt else "pass"
    _require(
        report["status"] == row["status"] == status, f"Unexpected {land['pair']} obligation verdict"
    )
    _require(
        report["complete"] == (row["proximity"]["status"] != "unknown"), "Wrong completeness flag"
    )
    measurement = row["measurement"]
    return {
        "status": status,
        "reason": row["reason"],
        "complete": report["complete"],
        "proximity": row["proximity"]["status"],
        "proximity_reason": row["proximity"]["reason"],
        "contact_method": measurement.get("contact_evidence", {}).get("method"),
        "pair_gap_mm": measurement.get("gap_mm"),
        "interference_mm3": measurement.get("interference_mm3"),
        "patches": samples,
    }


def check(name, assembly_doc, read_fixture):
    """Check a single bearing pair with a fixed two-patch sample from lands.json."""
    if name not in COUNTS:
        raise ValueError(f"Unknown bearing case {name!r}")
    try:
        data = read_fixture("lands.json")
        land = data.get(name, data)
        groups = _stations(name, land)
        slide = _scene(assembly_doc, land, False)
        roll = _scene(assembly_doc, land, True)
        result = {
            "scope": "isolated_pair_axial_samples",
            "pair": land["pair"],
            "z_mm": land["z_mm"],
            "pivot_x_mm": land["pivot_x_mm"],
            "patch_counts": list(map(len, groups)),
            "maximum_gap_mm": LIMIT,
            "nominal": _trial(slide, land, groups),
            "rise_0_05mm": _trial(slide, land, groups, rise=0.05),
            "tilt_0_02deg": _trial(roll, land, groups, tilt=TILT),
            "intrude_0_05mm": _trial(slide, land, groups, rise=-0.05),
        }
        raised = result["rise_0_05mm"]
        tilted = result["tilt_0_02deg"]
        _require(
            result["nominal"]["complete"] and raised["complete"],
            f"{name} incomplete nominal or lift measurement",
        )
        # A tilted edge may be unresolved globally. Every local measurement must
        # still resolve and reject the tilt at the declared bearing stations.
        if not tilted["complete"]:
            _require(
                tilted["proximity_reason"] == "unresolved_contact"
                and tilted["interference_mm3"] == 0
                and 0 <= tilted["pair_gap_mm"] <= 1e-6
                and tilted["reason"] == "patch_fail"
                and [p["failed"] for p in tilted["patches"]] == result["patch_counts"],
                f"{name} unexpected incomplete tilt: {tilted}",
            )
        if name == "toggle":
            _near(raised["pair_gap_mm"], 0, "Lifted coupon against side stop")
            _require(
                raised["proximity"] == "pass" and raised["reason"] == "patch_fail",
                "Side stop must not satisfy the bed support requirement",
            )
        if name == "chassis":
            # Open the limit just enough for the low-X patch alone. The high-X
            # patch must still veto this tilted part despite contact at the edge.
            mixed = _trial(roll, land, groups, tilt=TILT, limit=0.0045)
            _require(
                mixed["proximity"] == "pass"
                and mixed["reason"] == "patch_fail"
                and [p["failed"] for p in mixed["patches"]] == [0, 36],
                "Expected second patch alone to reject the tilted ADC",
            )
            result["tilt_0_02deg_limit_0_0045mm"] = mixed
        return result
    except (KeyError, TypeError, IndexError, AttributeError) as exc:
        raise ValueError(f"{name} invalid contact fixture or measurement: {exc}") from exc
