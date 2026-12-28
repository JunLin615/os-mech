"""Direct three-cut rework of the supplied STEP plate, with independent STEP readback."""

import argparse
import json
from copy import deepcopy
from hashlib import sha256
from math import dist, pi
from pathlib import Path

from os_mech import build, loads
from os_mech.exchange import compare_cad, edit_bore, import_cad, recognize
from os_mech.sections import material_intervals

DONOR = Path(__file__).resolve().with_name("donor.step")
UP, DOWN = [0, 0, 1], [0, 0, -1]
GROWTH, SEAT_RADIUS, DEPTH = 1.0, 6.0, 2.0
OFFSET, DRILL_RADIUS = (18.0, 0.0), 1.5
OVERTRAVEL = 1.0
EPS = 1e-6  # Nominal comparison, in mm, mm² or mm³ as appropriate.


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def unique(items, label):
    matches = list(items)
    if len(matches) != 1:
        raise ValueError(f"Expected one {label}, found {len(matches)}")
    return matches[0]


def near(a, b):
    return abs(a - b) <= EPS


def origin(feature):
    return feature["frame"]["origin"]


def xy(feature):
    return origin(feature)[:2]


def levels(feature):
    start = origin(feature)[2]
    return [start, start + feature["length_mm"]]


def select(part):
    """Resolve the broad plate planes, the raised boss and the plate-only bore."""
    features = recognize(part)["features"]

    def main_plane(normal):
        seats = [
            f
            for f in features
            if f["kind"] == "planar_seat" and dist(f["frame"]["z"], normal) < 1e-9
        ]
        area = max(f["area_mm2"] for f in seats)
        return unique((f for f in seats if near(f["area_mm2"], area)), "main plane")

    bottom, top = main_plane(DOWN), main_plane(UP)
    lo, hi = origin(bottom)[2], origin(top)[2]
    vertical = [
        f for f in features if f["kind"] in ("shaft", "hole") and dist(f["frame"]["z"], UP) < 1e-9
    ]
    boss = unique(
        (f for f in vertical if f["kind"] == "shaft" and near(levels(f)[0], hi)),
        "boss rising from plate",
    )
    bores = [f for f in vertical if f["kind"] == "hole" and f["access"] == "through"]
    boss_hole = unique(
        (
            f
            for f in bores
            if dist(xy(f), xy(boss)) <= EPS and dist(levels(f), [lo, levels(boss)[1]]) <= EPS
        ),
        "boss bore",
    )
    target = unique(
        (
            f
            for f in bores
            if dist(levels(f), [lo, hi]) <= EPS
            and dist(xy(f), xy(boss)) > (f["diameter_mm"] + boss["diameter_mm"]) / 2
        ),
        "plate-only through bore outside boss",
    )
    return bottom, top, target, boss, boss_hole


def rework(document, target, lo, hi):
    """The imported BREP stays at the root. Every downstream operation removes stock."""
    radius = target["diameter_mm"] / 2 + GROWTH
    if not (radius < SEAT_RADIUS and lo < hi - DEPTH):
        raise ValueError("The requested counterbore must leave a shoulder and a lower bore")
    design = edit_bore(deepcopy(document), target["reference"], diameter_mm=2 * radius)

    def cut(name, center, r, start):
        tool = name + "-tool"
        design["features"].extend(
            [
                {
                    "id": tool,
                    "op": "cylinder",
                    "origin": [*center, start],
                    "radius": r,
                    "height": hi + OVERTRAVEL - start,
                },
                {"id": name, "op": "cut", "left": design["result"], "right": tool},
            ]
        )
        design["result"] = name

    x, y = xy(target)
    cut("counterbore", [x, y], SEAT_RADIUS, hi - DEPTH)
    cut("offset-hole", [x + OFFSET[0], y + OFFSET[1]], DRILL_RADIUS, lo - OVERTRAVEL)
    return design


def valid_solid(packet):
    if packet["document"]["schema"] != "os-mech/design/1" or len(packet["diagnostics"]) != 1:
        return False
    body = packet["diagnostics"][0]["after"]
    return (
        body["type"] == "solid"
        and body["closed"]
        and body["valid"]
        and body["boolean_ready"]
        and body["signed_volume_mm3"] > 0
    )


def compare(before, after):
    return {k: v for k, v in compare_cad(before, after).items() if k != "references"}


def cylinder(feature):
    result = {
        "axis": feature["frame"]["z"],
        "xy_mm": xy(feature),
        "z_mm": levels(feature),
        "diameter_mm": feature["diameter_mm"],
    }
    if feature["kind"] == "hole":
        result["access"] = feature["access"]
    return result


def matches(feature, center, span, radius):
    return (
        dist(feature["frame"]["z"], UP) < 1e-9
        and dist(xy(feature), center) <= EPS
        and dist(levels(feature), span) <= EPS
        and near(feature["diameter_mm"], 2 * radius)
        and (feature["kind"] == "shaft" or feature["access"] == "through")
    )


def lateral_faces(report):
    return [f for f in report["faces"] if f["type"] == "plane" and abs(f["normal"][2]) < 1e-9]


def preserved(face, candidates):
    """Match the trimmed planar supports in world coordinates without traversal indices."""
    return (
        sum(
            dist(face["normal"], f["normal"]) < 1e-9
            and near(face["area_mm2"], f["area_mm2"])
            and dist(face["centroid_mm"], f["centroid_mm"]) <= EPS
            and all(dist(face["bounds_mm"][k], f["bounds_mm"][k]) <= EPS for k in ("min", "max"))
            for f in candidates
        )
        == 1
    )


def check_corner(before, after, initial, final):
    source, result = lateral_faces(initial), lateral_faces(final)
    limits = initial["bounds_mm"]

    def inset(axis):
        low, high = limits["min"][axis], limits["max"][axis]
        return unique(
            (
                f
                for f in source
                if near(abs(f["normal"][axis]), 1)
                and low + EPS < f["centroid_mm"][axis] < high - EPS
            ),
            "inset wall",
        )

    wall_x, wall_y = inset(0), inset(1)
    # Each wall's midpoint locates the middle of the opening along its tangent.
    center = [wall_y["centroid_mm"][0], wall_x["centroid_mm"][1]]
    start = [*center, limits["min"][2] - OVERTRAVEL]
    end = [*center, limits["max"][2] + OVERTRAVEL]
    probes = [material_intervals(p, start, end) for p in (before, after)]
    ok = (
        len(source) == len(result)
        and all(preserved(f, result) for f in source)
        and all(p["status"] == "empty" for p in probes)
    )
    return ok, {
        "original_inset_walls": [wall_x, wall_y],
        "readback_side_faces": result,
        "source_and_readback_probes": probes,
    }


def removed_region(regions, center, radius, lo, hi, volume):
    """Require one Boolean difference component at this location and of this volume."""
    x, y = center
    return (
        sum(
            near(region["volume_mm3"], volume)
            and dist(region["bounds_mm"]["min"], [x - radius, y - radius, lo]) <= EPS
            and dist(region["bounds_mm"]["max"], [x + radius, y + radius, hi]) <= EPS
            for region in regions
        )
        == 1
    )


def verify(before, built, after, selection):
    bottom, top, target, boss, boss_hole = selection
    lo, hi = origin(bottom)[2], origin(top)[2]
    floor = hi - DEPTH
    old = target["diameter_mm"] / 2
    new = old + GROWTH
    center = xy(target)
    offset = [a + b for a, b in zip(center, OFFSET, strict=False)]
    initial, final = before.inspect(), after.inspect()
    measured = recognize(after)["features"]
    holes = [f for f in measured if f["kind"] == "hole"]
    shafts = [f for f in measured if f["kind"] == "shaft"]
    seats = [f for f in measured if f["kind"] == "planar_seat"]
    checks = {}

    def record(name, passed, **data):
        checks[name] = {"status": "pass" if passed else "fail", **data}

    def bore_at(point, base):
        return unique(
            (f for f in holes if dist(xy(f), point) <= EPS and near(levels(f)[0], base)),
            f"bore at {point}, z = {base}",
        )

    lower = bore_at(center, lo)
    upper = bore_at(center, floor)
    extra = bore_at(offset, lo)
    shoulder = unique((f for f in seats if near(origin(f)[2], floor)), "counterbore floor")
    unchanged = compare(built, after)
    record("step_matches_design", unchanged["status"] == "unchanged", comparison=unchanged)

    def plane_level(normal):
        return origin(
            max(
                (f for f in seats if dist(f["frame"]["z"], normal) < 1e-9),
                key=lambda f: f["area_mm2"],
            )
        )[2]

    read_levels = [plane_level(DOWN), plane_level(UP)]
    record(
        "plate_placement",
        dist(read_levels, [lo, hi]) <= EPS
        and all(
            dist(initial["bounds_mm"][k], final["bounds_mm"][k]) <= EPS for k in ("min", "max")
        ),
        base_levels_mm=read_levels,
        bounds_mm=final["bounds_mm"],
    )
    record(
        "enlarged_bore",
        matches(lower, center, [lo, floor], new),
        source=cylinder(target),
        readback=cylinder(lower),
    )
    annulus = pi * (SEAT_RADIUS**2 - new**2)
    record(
        "counterbore",
        matches(upper, center, [floor, hi], SEAT_RADIUS)
        and dist(shoulder["frame"]["z"], UP) < 1e-9
        and near(shoulder["area_mm2"], annulus)
        and dist(xy(shoulder), center) <= EPS,
        readback=cylinder(upper),
        floor_z_mm=origin(shoulder)[2],
        depth_mm=read_levels[1] - origin(shoulder)[2],
        floor_normal=shoulder["frame"]["z"],
        floor_area_mm2=shoulder["area_mm2"],
        expected_area_mm2=annulus,
    )
    witness = [center[0] + (new + SEAT_RADIUS) / 2, center[1]]
    probe = material_intervals(
        after, [*witness, lo - OVERTRAVEL], [*witness, initial["bounds_mm"]["max"][2] + OVERTRAVEL]
    )
    record(
        "shoulder_open_above",
        probe["status"] == "ok"
        and len(probe["intervals"]) == 1
        and near(probe["intervals"][0]["entry_mm"][2], lo)
        and near(probe["intervals"][0]["exit_mm"][2], floor),
        axial_probe=probe,
    )
    record(
        "offset_hole",
        matches(extra, offset, [lo, hi], DRILL_RADIUS),
        readback=cylinder(extra),
        displacement_mm=[a - b for a, b in zip(xy(extra), center, strict=False)],
    )
    boss_after = unique(shafts, "outer boss")
    bore_after = bore_at(xy(boss), lo)
    cap = unique((f for f in seats if near(origin(f)[2], levels(boss)[1])), "boss cap")
    cap_area = pi / 4 * (boss["diameter_mm"] ** 2 - boss_hole["diameter_mm"] ** 2)
    record(
        "boss_and_bore",
        matches(boss_after, xy(boss), levels(boss), boss["diameter_mm"] / 2)
        and matches(bore_after, xy(boss_hole), levels(boss_hole), boss_hole["diameter_mm"] / 2)
        and dist(cap["frame"]["z"], UP) < 1e-9
        and near(cap["area_mm2"], cap_area)
        and dist(xy(cap), xy(boss)) <= EPS,
        source=[cylinder(boss), cylinder(boss_hole)],
        readback=[cylinder(boss_after), cylinder(bore_after)],
        cap_area_mm2=cap["area_mm2"],
    )
    open_corner, proof = check_corner(before, after, initial, final)
    record("open_corner_and_side_faces", open_corner, **proof)
    losses = {
        "enlarge": pi * (new**2 - old**2) * (hi - lo),
        "counterbore_annulus": annulus * DEPTH,
        "offset_hole": pi * DRILL_RADIUS**2 * (hi - lo),
    }
    expected = sum(losses.values())
    change = compare(before, after)
    volumes = change["volume_mm3"]
    # The enlargement and concentric recess form a single connected volume loss.
    removed = change["material"]["removed"]
    record(
        "only_three_removals",
        change["status"] == "changed"
        and len(holes) == 4
        and len(removed) == 2
        and not change["material"]["added"]
        and removed_region(
            removed, center, SEAT_RADIUS, lo, hi, losses["enlarge"] + losses["counterbore_annulus"]
        )
        and removed_region(removed, offset, DRILL_RADIUS, lo, hi, losses["offset_hole"])
        and near(volumes["added"], 0)
        and near(volumes["removed"], expected)
        and near(volumes["delta"], -expected),
        expected_losses_mm3=losses,
        expected_total_mm3=expected,
        comparison=change,
    )
    return checks


def main(out):
    raw = DONOR.read_bytes()
    packet = import_cad(raw, format="step", units="mm")
    if not valid_solid(packet):
        raise ValueError("Expected one valid imported solid")
    before = build(packet["document"])
    selection = select(before)
    bottom, top, target, boss, boss_hole = selection
    design = rework(packet["document"], target, origin(bottom)[2], origin(top)[2])
    out.mkdir(parents=True, exist_ok=False)
    write_json(out / "design.json", design)
    built = build(loads((out / "design.json").read_text(encoding="utf-8")))
    step_path = out / "result.step"
    step_path.write_bytes(built.step_bytes())
    readback = import_cad(step_path.read_bytes(), format="step", units="mm")
    if not valid_solid(readback):
        raise ValueError("STEP readback did not yield one valid solid")
    after = build(readback["document"])
    checks = verify(before, built, after, selection)
    checks["one_valid_solid"] = {"status": "pass", "diagnostics": readback["diagnostics"]}
    identical = DONOR.read_bytes() == raw and sha256(raw).hexdigest() == packet["source"]["sha256"]
    checks["donor_unchanged"] = {"status": "pass" if identical else "fail"}
    status = "pass" if all(v["status"] == "pass" for v in checks.values()) else "fail"
    evidence = {
        "status": status,
        "units": "mm",
        "versions": packet["versions"],
        "source": {"file": DONOR.name, **packet["source"], "diagnostics": packet["diagnostics"]},
        "result": {"file": step_path.name, **readback["source"]},
        "selection": {
            "base_bottom": bottom["reference"],
            "base_top": top["reference"],
            "target": target["reference"],
            "boss_wall": boss["face_references"],
            "boss_bore": boss_hole["reference"],
        },
        "absolute_tolerance": {"mm": EPS, "mm2": EPS, "mm3": EPS, "unit_vector_distance": 1e-9},
        "checks": checks,
    }
    write_json(out / "evidence.json", evidence)
    print(json.dumps({"status": status, "checks": {k: v["status"] for k, v in checks.items()}}))
    return 0 if status == "pass" else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path, help="New output directory")
    raise SystemExit(main(parser.parse_args().out))
