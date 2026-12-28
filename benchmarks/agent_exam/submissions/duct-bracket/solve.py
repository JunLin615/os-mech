"""Rebuild and verify the fan bracket in a fresh directory with the OS Mech SDK."""

import argparse
import json
import math
from pathlib import Path

from os_mech import Frame, build, loads
from os_mech.exchange import compare_cad, import_cad, recognize
from os_mech.sections import material_intervals, section

X, Y, Z = [1, 0, 0], [0, 1, 0], [0, 0, 1]
MOUNTS = [[x, y] for x in (7, 41) for y in (5, 39)]
TIES = [[55, 36], [73, 36]]
START, INLET = [64, 16, -8], [64, 16, 4]
OUTLET, END = [64, 28, 16], [64, 58, 16]
BEND = {"arc": {"through": [64, 20.8, 13.6], "to": OUTLET}}
LENGTHS = {"rise": 12, "bend": 6 * math.pi, "run": 30}
LENGTHS["cable"] = sum(LENGTHS.values())
AREA = 24 * 14 + 49 * math.pi
LIMIT = 18500
GAP = 0.75


def write_json(path, data):
    path.write_text(json.dumps(data, allow_nan=False, indent=2) + "\n", encoding="utf-8")


def design(*features):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": list(features),
        "result": features[-1]["id"],
    }


def box(name, origin, size):
    return {"op": "box", "id": name, "origin": origin, "size": size}


def cylinder(name, origin, radius, height, axis=Z):
    return {
        "op": "cylinder",
        "id": name,
        "radius": radius,
        "height": height,
        "origin": [0, 0, 0],
        "frame": {"origin": origin, "x": X, "z": axis},
    }


def window():
    # Local X/Y are world X/Z. The extrusion goes from Y=51 to Y=45.
    return {
        "op": "extrude",
        "id": "lightener",
        "z": 0,
        "height": 6,
        "frame": {"origin": [0, 51, 0], "x": X, "z": [0, -1, 0]},
        "profile": {
            "start": [15, 9],
            "segments": [
                {"line": [39, 9]},
                {"arc": {"through": [46, 16], "to": [39, 23]}},
                {"line": [15, 23]},
                {"arc": {"through": [8, 16], "to": [15, 9]}},
            ],
        },
    }


def bracket():
    """Subtract only the specified openings. Through tools overrun by 1 mm."""
    cutters = [
        cylinder("fan", [24, 22, -1], 15, 6),
        cylinder("base_port", [64, 16, -1], 5, 6),
        cylinder("flange_port", [64, 45, 16], 5, 6, Y),
        *(cylinder(f"mount_{x}_{y}", [x, y, -1], 1.6, 6) for x, y in MOUNTS),
        *(box(f"tie_{x}", [x - 1.5, y - 4, -1], [3, 8, 6]) for x, y in TIES),
        window(),
    ]
    return design(
        box("base", [0, 0, 0], [80, 50, 4]),
        box("flange", [0, 46, 4], [80, 4, 24]),
        {"op": "fuse", "id": "blank", "left": "base", "right": "flange"},
        *cutters,
        {
            "op": "combine",
            "mode": "cut",
            "id": "bracket",
            "source": "blank",
            "tools": [tool["id"] for tool in cutters],
        },
    )


def sweep(name, start, segments):
    """Two exact semicircles define the round cable section."""
    return design(
        {
            "op": "sweep",
            "id": name,
            "path": {"start": start, "segments": segments},
            "profile": {
                "start": [4, 0],
                "segments": [
                    {"arc": {"through": [0, 4], "to": [-4, 0]}},
                    {"arc": {"through": [0, -4], "to": [4, 0]}},
                ],
            },
        }
    )


def envelopes():
    return {
        "air": design(cylinder("air", [24, 22, -5], 14, 37)),
        "rise": design(cylinder("rise", START, 4, 12)),
        "bend": sweep("bend", INLET, [BEND]),
        "run": design(cylinder("run", OUTLET, 4, 30, Y)),
        "cable": sweep("cable", START, [{"line": INLET}, BEND, {"line": END}]),
    }


def requirements(objects, minimum):
    return {
        "schema": "os-mech/requirements/1",
        "units": "mm",
        "checks": [
            {"id": name, "kind": "clearance", "against": obj, "minimum_mm": minimum}
            for name, obj in objects.items()
        ],
    }


def close(value, expected):
    return math.isclose(value, expected, rel_tol=0, abs_tol=1e-6)


def holes(part):
    """Recover dimensions from analytic walls and test through access."""
    return [
        {
            "start_mm": f["frame"]["origin"],
            "axis": f["frame"]["z"],
            "diameter_mm": f["diameter_mm"],
            "depth_mm": f["depth_mm"],
            "access": f["access"],
        }
        for f in recognize(part)["features"]
        if f["kind"] == "hole"
    ]


def bores_match(measured):
    criteria = [([24, 22, 0], Z, 30), ([64, 16, 0], Z, 10), ([64, 46, 16], Y, 10)]
    criteria.extend(([x, y, 0], Z, 3.2) for x, y in MOUNTS)
    return len(measured) == len(criteria) and all(
        any(
            close(math.dist(h["start_mm"], point), 0)
            and close(math.dist(h["axis"], axis), 0)
            and close(h["diameter_mm"], diameter)
            and close(h["depth_mm"], 4)
            and h["access"] == "through"
            for h in measured
        )
        for point, axis, diameter in criteria
    )


def openings(cut):
    return [loop for region in cut["regions"] for loop in region["loops"] if loop["role"] == "hole"]


def rectangles(cut):
    result = []
    for loop in openings(cut):
        edges = loop["curves"]
        if len(edges) != 4 or not all(e["type"] == "line" for e in edges):
            continue
        xs, ys = zip(*(e["start_mm"] for e in edges), strict=False)
        result.append(
            {
                "center_mm": [(min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2],
                "size_mm": [max(xs) - min(xs), max(ys) - min(ys)],
            }
        )
    return sorted(result, key=lambda rect: rect["center_mm"][0])


def window_bounds():
    extents = build(design(window())).inspect()["bounds_mm"]
    return [[extents[k][i] for k in ("min", "max")] for i in (0, 2)]


def solve(out):
    out.mkdir(parents=True, exist_ok=False)
    guide = Path(__file__).resolve().with_name("SOLUTION.md")
    if guide.is_file():
        (out / guide.name).write_bytes(guide.read_bytes())
    write_json(out / "design.json", bracket())
    source = loads((out / "design.json").read_text(encoding="utf-8"))
    part = build(source)
    path = out / "result.step"
    path.write_bytes(part.step_bytes())

    keepouts = envelopes()
    shapes = {k: build(v) for k, v in keepouts.items()}
    for name in ("air", "cable"):
        write_json(out / f"{name}.json", keepouts[name])
        (out / f"{name}.step").write_bytes(shapes[name].step_bytes())
    rules = requirements(keepouts, GAP)
    write_json(out / "requirements.json", rules)
    report = part.report(rules)
    write_json(out / "report.json", report)

    # Protect the whole rectangular tie cross sections where a tie could be fed.
    corridors = {
        f"tie_{x}": design(box(f"access_{x}", [x - 1.5, y - 4, -8], [3, 8, 40])) for x, y in TIES
    }
    coexist = shapes["cable"].report(requirements({"air": keepouts["air"], **corridors}, 0))
    write_json(out / "access.json", coexist)

    xy = section(part, Frame(origin=(0, 0, 2)))
    xz = section(part, Frame(origin=(0, 48, 0), x=X, z=(0, -1, 0)))
    ties = rectangles(xy)
    probes = [material_intervals(part, [x, y, -8], [x, y, 32]) for x, y in TIES]
    write_json(out / "sections.json", {"base_xy": xy, "flange_xz": xz, "tie_axes": probes})
    # At Y=48 the section also includes the base under the flange.
    removed_area = 80 * 28 - xz["area_mm2"] - 25 * math.pi
    bounds = window_bounds()
    measured_holes = holes(part)
    expected_base_area = 80 * 50 - math.pi * (225 + 4 * 1.6**2 + 25) - 48
    expected_volume = 4 * (expected_base_area + 80 * 24 - 25 * math.pi - AREA)

    packet = import_cad(path.read_bytes(), format="step", units="mm")
    comparison = compare_cad(source, packet)
    write_json(
        out / "transfer.json",
        {
            "source": packet["source"],
            "diagnostics": packet["diagnostics"],
            "comparison": comparison["status"],
        },
    )
    lengths = {key: shapes[key].volume_mm3 / (16 * math.pi) for key in LENGTHS}
    checks = {c["id"]: c for c in report["checks"]}
    status = {
        "one_solid": packet["document"]["schema"] == "os-mech/design/1",
        "step_roundtrip": comparison["status"] == "unchanged",
        "through_bores": bores_match(measured_holes),
        "tie_slots": len(ties) == 2
        and all(
            close(math.dist(d["center_mm"], ctr), 0) and close(math.dist(d["size_mm"], [3, 8]), 0)
            for d, ctr in zip(ties, TIES, strict=False)
        )
        and all(p["status"] == "empty" for p in probes),
        "base_section": xy["status"] == "ok"
        and len(openings(xy)) == 8
        and close(xy["area_mm2"], expected_base_area),
        "one_window": xz["status"] == "ok"
        and len(openings(xz)) == 2
        and close(removed_area, AREA)
        and 6 <= bounds[0][0] < bounds[0][1] <= 48
        and 8 <= bounds[1][0] < bounds[1][1] <= 24,
        "volume": close(part.volume_mm3, expected_volume) and part.volume_mm3 <= LIMIT,
        "route_lengths": all(close(lengths[k], v) for k, v in LENGTHS.items()),
        "air_and_tie_access": coexist["status"] == "pass",
    }
    for key in keepouts:
        check = checks[key]
        status[f"{key}_clearance"] = check["status"] == "pass" and close(check["gap_mm"], 1)
    result = {
        "status": "pass" if all(status.values()) else "fail",
        "checks": {k: "pass" if v else "fail" for k, v in status.items()},
        "units": "mm",
        "design_id": report["design_id"],
        "versions": report["versions"],
        "volume_mm3": part.volume_mm3,
        "expected_mm3": expected_volume,
        "limit_mm3": LIMIT,
        "volume_margin_mm3": LIMIT - part.volume_mm3,
        "lightening_area_mm2": removed_area,
        "window_removed_mm3": removed_area * 4,
        "window_profile": {
            "type": "obround",
            "x_mm": bounds[0],
            "z_mm": bounds[1],
            "end_radius_mm": 7,
            "through_y_mm": [46, 50],
        },
        "mount_centres_xy_mm": MOUNTS,
        "bores": measured_holes,
        "tie_slots_xy": ties,
        "lengths_mm": lengths,
        "bend_centre_mm": [64, 28, 4],
        "bend_radius_mm": 12,
        "bend_angle_deg": 90,
        "cable_radius_mm": 4,
        "required_gap_mm": GAP,
        "clearances_to_bracket": checks,
        "cable_to_other_envelopes": coexist["checks"],
        "access_envelope_z_mm": [-8, 32],
        "scope": "Nominal solid geometry only. See SOLUTION.md for the continuous clearance proof.",
    }
    write_json(out / "evidence.json", result)
    print(
        json.dumps(
            {
                "status": result["status"],
                "failed": [k for k, v in status.items() if not v],
                "volume_mm3": part.volume_mm3,
                "window_mm2": removed_area,
                "lengths_mm": lengths,
                "gaps_mm": {k: v.get("gap_mm") for k, v in checks.items()},
            }
        )
    )
    return 0 if result["status"] == "pass" else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path, help="New output directory")
    raise SystemExit(solve(parser.parse_args().out))
