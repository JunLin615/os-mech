"""Build and verify the reversible parallel jaws with the installed OS Mech SDK."""

import argparse
import json
import math
from pathlib import Path

from os_mech import Assembly, audit, loads
from os_mech.exchange import compare_cad, import_cad

SIDES = {"left": -1, "right": 1}
POSES = {"open": 44, "halfway": 32, "closed": 20}
STROKE = (POSES["open"] - POSES["closed"]) / 2
MIN_GAP = 0.4
RELIEF_Y = 2.75
RELIEF_Z = 12.75


def save(path, data):
    with path.open("x", encoding="utf-8", newline="\n") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write("\n")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_number(measured, expected, name):
    require(
        math.isclose(measured, expected, rel_tol=0, abs_tol=1e-7),
        f"{name} measured {measured}, expected {expected}",
    )


def document(kind, **fields):
    return {"schema": f"os-mech/{kind}/1", "units": "mm", **fields}


def part(*features, **fields):
    return document("design", features=list(features), result=features[-1]["id"], **fields)


def box(name, origin, size):
    return {"id": name, "op": "box", "origin": origin, "size": size}


def boolean(name, op, left, right):
    return {"id": name, "op": op, "left": left, "right": right}


def x_plane(x, sign):
    return {"type": "plane", "normal": [sign, 0, 0], "point": [x, 0, 17]}


def jaw(extra_x=0):
    """Extend each X prism independently to construct its exact swept set."""
    return part(
        box("blank", [0, -6, 6], [6 + extra_x, 12, 16]),
        box("tongue", [1, -2, 1], [4 + extra_x, 4, 5]),
        boolean("stock", "fuse", "blank", "tongue"),
        box("side_tool", [-1, "$side_y", 5], [8 + extra_x, "$tool_width", "$tool_height"]),
        boolean("relieved", "cut", "stock", "side_tool"),
        parameters={
            "side_y": RELIEF_Y,
            "roof_z": RELIEF_Z,
            "tool_width": {"op": "sub", "args": [7, "$side_y"]},
            "tool_height": {"op": "sub", "args": ["$roof_z", 5]},
        },
        datums={"grip": x_plane(0, -1)},
    )


def model():
    guide = part(
        box("blank", [-33, -13, 0], [66, 26, 5]),
        box("slot", [-31, -2.5, 0.5], [62, 5, 5.5]),
        boolean("channel", "cut", "blank", "slot"),
        {"id": "sensor", "op": "cylinder", "origin": [19, 5, 5], "radius": 1.5, "height": 7},
        boolean("integral_guide", "fuse", "channel", "sensor"),
    )
    coupon = part(
        box("coupon", [-10, -5, 14], [20, 10, 6]),
        datums={side: x_plane(10 * sign, sign) for side, sign in SIDES.items()},
    )
    instances = [{"id": name, "part": name} for name in ("guide", "coupon")]
    for side, sign in SIDES.items():
        instances.append(
            {
                "id": side,
                "part": "jaw",
                "frame": {"origin": [0, 0, 0], "x": [sign, 0, 0], "z": [0, 0, 1]},
                "joint": {
                    "type": "prismatic",
                    "axis": [sign, 0, 0],
                    "limits": [10, 22],
                    "value": 10,
                },
            }
        )
    return document(
        "assembly", parts={"guide": guide, "jaw": jaw(), "coupon": coupon}, instances=instances
    )


def positions(opening):
    return {side: opening / 2 for side in SIDES}


def pair(left, right, gap=0, **path):
    return {
        "id": f"{left}_{right}",
        "kind": "path" if path else "clearance",
        "left": left,
        "right": right,
        "minimum_mm": gap,
        **path,
    }


def measure(scene, checks, pose=None):
    criteria = document("assembly-requirements", checks=checks)
    report = scene.report(criteria, positions=pose)
    require(report["status"] == "pass", f"Check failed {report['checks']}")
    return report


def verify_motion(scene, out):
    # The worst half-interval displacement is 12/(2*64) < 0.50 - 0.40.
    trajectory = {"start": positions(44), "end": positions(20)}
    checks = [pair(side, "guide", MIN_GAP, segments=64, **trajectory) for side in SIDES]
    checks.append(pair("left", "right", segments=2, **trajectory))
    report = measure(scene, checks)
    save(out / "motion.json", document("assembly-requirements", checks=checks))
    save(out / "motion-report.json", report)
    result = {}
    for check in report["checks"]:
        require(check["coverage"] == "complete", check["id"])
        least = min(sample["gap_mm"] for sample in check["samples"])
        check_number(least, 20 if check["right"] == "right" else 0.5, check["id"])
        result[check["id"]] = {
            "status": check["status"],
            "coverage": check["coverage"],
            "measured_min_mm": least,
            "segments": check["segments"],
            "lower_bound_mm": min(i["lower_bound_mm"] for i in check["intervals"]),
        }
    return result


def verify_sweep(design, out):
    # Diagnostic assembly only. The exported guide is always one fused part.
    guide = design["parts"]["guide"]["features"]
    parts = {"channel": part(*guide[:3]), "sensor": part(guide[3]), "sweep": jaw(STROKE)}
    instances = [{"id": name, "part": name} for name in ("channel", "sensor")]
    for side, sign in SIDES.items():
        instances.append(
            {
                "id": side,
                "part": "sweep",
                "frame": {"origin": [10 * sign, 0, 0], "x": [sign, 0, 0], "z": [0, 0, 1]},
            }
        )
    swept = document("assembly", parts=parts, instances=instances)
    checks = [pair(side, target, MIN_GAP) for side in SIDES for target in ("channel", "sensor")]
    report = measure(Assembly(swept), checks)
    save(
        out / "sweep.json",
        {
            "model": swept,
            "requirements": document("assembly-requirements", checks=checks),
            "report": report,
        },
    )
    gaps = {check["id"]: check["gap_mm"] for check in report["checks"]}
    for key, expected in {
        "left_channel": 0.5,
        "right_channel": 0.5,
        "left_sensor": 27.5,
        "right_sensor": 0.75,
    }.items():
        check_number(gaps[key], expected, key)
    return gaps


def verify_closure(scene, out):
    contacts, mates, regions = [], [], []
    for side, sign in SIDES.items():
        x = 10 * sign
        contacts.append(
            {"left": side, "right": "coupon", "reason": "Full coupon side seat at closure"}
        )
        mates.append(
            {
                "id": f"{side}_seat",
                "relation": "seats",
                "tolerance_deg": 1e-6,
                "trim_mm": 1e-6,
                "left": {"instance": side, "datum": "grip"},
                "right": {"instance": "coupon", "datum": side},
                "gap_mm": [0, 0],
                "stations_mm": [[x, y, z] for y in (-5, 0, 5) for z in (14, 17, 20)],
            }
        )
        start = min(x, 16 * sign)
        for name, origin, size in (
            ("upper", [start, -6, 14], [6, 12, 8]),
            ("tongue", [start + 1, -2, 1], [4, 4, 5]),
        ):
            regions.append(
                {
                    "id": f"{side}_{name}",
                    "kind": "keep_material",
                    "instance": side,
                    "region": part(box(name, origin, size)),
                }
            )
    policy = document(
        "audit",
        minimum_mm=MIN_GAP,
        contacts=contacts,
        mates=mates,
        regions=regions,
        screen={"sealed": "forbid", "minimum_edge_mm": 0.01},
    )
    report = audit(scene, policy, positions=positions(20))
    save(out / "closure.json", policy)
    save(out / "closure-report.json", report)
    require(report["status"] == "pass", f"Closure audit {report['findings']}")
    pairs = next(c for c in report["checks"] if c["kind"] == "static_pairs")
    faces = scene.parts["coupon"].report()["datums"]
    contacts = {}
    for side in SIDES:
        row = next(c for c in pairs["witnesses"] if {c["left"], c["right"]} == {side, "coupon"})
        check_number(row["gap_mm"], 0, side)
        check_number(row["interference_mm3"], 0, side)
        require(faces[side]["status"] == "resolved", f"Missing coupon face {side}")
        (face,) = faces[side]["candidates"]
        check_number(face["area_mm2"], 10 * 6, f"{side} contact area")
        contacts[side] = {**row, "coupon_face": face}
    return contacts


def verify_poses(scene, contacts, design):
    # Isolate the cylindrical component because the tongue sets the fused guide gap.
    sensor = next(f for f in design["parts"]["guide"]["features"] if f["id"] == "sensor")
    sliders = [i for i in design["instances"] if i["part"] == "jaw"]
    sensor_scene = Assembly(
        document(
            "assembly",
            parts={"jaw": design["parts"]["jaw"], "sensor": part(sensor)},
            instances=[*sliders, {"id": "sensor", "part": "sensor"}],
        )
    )
    poses = {}
    for name, opening in POSES.items():
        pose = positions(opening)
        frames = scene.frames(pose)
        for side, sign in SIDES.items():
            require(frames[side].point((0, 0, 17)) == (sign * opening / 2, 0, 17), side)
        checks = [pair(side, "guide", MIN_GAP) for side in SIDES] + [pair("left", "right")]
        if opening > 20:
            checks.extend(pair(side, "coupon") for side in SIDES)
        measured = measure(scene, checks, pose)
        sensor_report = measure(sensor_scene, [pair(s, "sensor", MIN_GAP) for s in SIDES], pose)
        gaps = {c["id"]: c["gap_mm"] for c in measured["checks"] + sensor_report["checks"]}
        for side in SIDES:
            if opening == 20:
                gaps[f"{side}_coupon"] = contacts[side]["gap_mm"]
            check_number(gaps[f"{side}_coupon"], opening / 2 - 10, name)
        check_number(gaps["left_right"], opening, name)
        check_number(gaps["left_sensor"], opening / 2 + 17.5, name)
        check_number(gaps["right_sensor"], 0.75 if opening == 32 else math.hypot(1.5, 0.75), name)
        poses[name] = {
            "status": "pass",
            "g_mm": opening,
            "t": (44 - opening) / 24,
            "positions": pose,
            "travel_per_jaw_mm": (44 - opening) / 2,
            "pose_id": measured["pose_id"],
            "frames": {key: frame.to_dict() for key, frame in frames.items()},
            "gaps_mm": gaps,
            "contact_area_per_jaw_mm2": 60 if opening == 20 else 0,
        }
    return poses


def run(out):
    out.mkdir(parents=True, exist_ok=False)
    save(out / "design.json", model())
    design = loads((out / "design.json").read_text(encoding="utf-8"))
    scene = Assembly(design)
    require(scene.positions() == positions(20), "Closed pose must be the assembly default")
    expected = {
        "guide": 66 * 26 * 5 - 62 * 5 * 4.5 + math.pi * 1.5**2 * 7,
        "jaw": 6 * 12 * 16 + 4 * 4 * 5 - 6 * (6 - RELIEF_Y) * (RELIEF_Z - 6),
        "coupon": 20 * 10 * 6,
    }
    volumes = {key: scene.parts[key].volume_mm3 for key in expected}
    for key, volume in volumes.items():
        check_number(volume, expected[key], key)

    contacts = verify_closure(scene, out)
    poses = verify_poses(scene, contacts, design)
    sweep = verify_sweep(design, out)
    paths = verify_motion(scene, out)

    step = out / "result.step"
    step.write_bytes(scene.step_bytes(positions=positions(20)))
    imported = import_cad(step.read_bytes(), format="step", units="mm")
    comparison = compare_cad(scene, imported)
    require(comparison["status"] == "unchanged", f"STEP transfer {comparison}")
    save(
        out / "step-check.json",
        {
            "source": imported["source"],
            "occurrences": imported["occurrences"],
            "diagnostics": imported["diagnostics"],
            "comparison": comparison,
        },
    )
    summary = scene.summary()
    evidence = {
        "id": "parallel-grip",
        "status": "pass",
        "units": "mm",
        "versions": imported["versions"],
        "assembly_id": summary["assembly_id"],
        "bom": summary["bom"],
        "part_volumes_mm3": volumes,
        "checks": {
            "geometry": "pass",
            "full_stroke": "pass",
            "swept_sensor": "pass",
            "coupon_approach": "pass",
            "closed_contact": "pass",
            "step_roundtrip": "pass",
        },
        "poses": poses,
        "travel_per_jaw_mm": STROKE,
        "motion": paths,
        "trajectory": "For 0 <= t <= 1, g = 44 - 24t. Both joint values equal g/2 on opposite X axes.",
        "minimum_gaps_mm": {
            side: {
                "guide_without_sensor": sweep[f"{side}_channel"],
                "sensor": sweep[f"{side}_sensor"],
                "guide_including_sensor": paths[f"{side}_guide"]["measured_min_mm"],
                "coupon": contacts[side]["gap_mm"],
            }
            for side in SIDES
        },
        "minimum_jaw_gap_mm": paths["left_right"]["measured_min_mm"],
        "seats": {
            "contact_area_mm2": {"left": 60, "right": 60, "total": 120},
            "contact_rectangles_mm": "X = +/-10, Y in [-5,5], Z in [14,20].",
            "measurements": contacts,
        },
        "proof": [
            "Each jaw is a union of X prisms. Extending each prism by 12 mm outwards at closure gives its exact sweep.",
            "The tongues sweep |X| in [11,27]. Floor and flank gaps are 0.5, end gaps at least 4. Bodies start 1 above the guide.",
            "Below the relief roof the right jaw has Y <= 2.75, versus sensor Y >= 3.5. Above it Z >= 12.75 versus sensor Z <= 12. Both limits bind at halfway.",
            "The left jaw lies at X <= -10. Sensor X >= 17.5. At closure Y = 5 and Z = 9 attain that 27.5 separation.",
            "Opposing jaw separation is g. Each coupon gap equals g/2 - 10 = 12(1-t), positive for t < 1. At closure opposing half-spaces share only the contact plane.",
            "The audit verifies all upper stock from Z = 14 plus both tongues. The entire 10 by 6 coupon side lies on each uncut upper face at closure.",
        ],
        "step": {
            "pose": "closed",
            "comparison": comparison["status"],
            "sha256": imported["source"]["sha256"],
        },
        "scope": "Nominal rigid geometry. Two structural slides are commanded together. No tolerances, actuation, loads or friction.",
    }
    save(out / "evidence.json", evidence)
    print(
        json.dumps(
            {
                "status": evidence["status"],
                "minimum_gaps_mm": evidence["minimum_gaps_mm"],
                "step": comparison["status"],
            }
        )
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="A new directory for all outputs")
    run(parser.parse_args().out)


if __name__ == "__main__":
    main()
