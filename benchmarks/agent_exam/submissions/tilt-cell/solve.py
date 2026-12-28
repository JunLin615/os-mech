"""Build and verify the nominal fork and tilting cell using OS Mech."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from os_mech import Assembly, loads
from os_mech.exchange import import_cad
from os_mech.sections import material_intervals

CENTER = [6, -4, 24]
X, Y, Z = [1, 0, 0], [0, 1, 0], [0, 0, 1]
CENTER_FRAME = {"origin": CENTER, "x": X, "z": Z}
ALONG_Y = {"origin": [0, 0, 0], "x": X, "z": Y}
ANGLES = (-15, 0, 15)
EXPORT_POSE = {"cell": 15}
EPS = 1e-6  # Numerical comparison only. The model is nominal.


def box(name, origin, size):
    return dict(id=name, op="box", origin=origin, size=size)


def cylinder(name, lo, hi, radius, *, along_y=False):
    feature = dict(id=name, op="cylinder", origin=[0, 0, lo], height=hi - lo, radius=radius)
    if along_y:
        feature["frame"] = ALONG_Y
    return feature


def boolean(name, operation, left, right):
    return dict(id=name, op=operation, left=left, right=right)


def solid(*features):
    return dict(
        schema="os-mech/design/1", units="mm", features=list(features), result=features[-1]["id"]
    )


def mechanical_design():
    """Each definition uses C as local origin. Root frames translate both by C."""
    fork = solid(
        box("deck", [-20, -19, -12], [40, 38, 4]),
        cylinder("window", -13, -7, 11),
        boolean("open_deck", "cut", "deck", "window"),
        box("south", [-4, -17, -8], [8, 4, 13]),
        box("north", [-4, 13, -8], [8, 4, 13]),
        boolean("one_cheek", "fuse", "open_deck", "south"),
        boolean("two_cheeks", "fuse", "one_cheek", "north"),
        cylinder("line_bore", -18, 18, 2.3, along_y=True),
        boolean("fork", "cut", "two_cheeks", "line_bore"),
    )
    cell = solid(
        cylinder("blank", -3, 3, 12),
        cylinder("aperture", -4, 4, 8),
        boolean("annulus", "cut", "blank", "aperture"),
        cylinder("south_pin", -18, -10, 2, along_y=True),
        cylinder("north_pin", 10, 18, 2, along_y=True),
        boolean("one_pin", "fuse", "annulus", "south_pin"),
        boolean("cell", "fuse", "one_pin", "north_pin"),
    )
    return {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {"fork": fork, "cell": cell},
        "instances": [
            dict(id="fork", part="fork", frame=CENTER_FRAME),
            dict(
                id="cell",
                part="cell",
                frame=CENTER_FRAME,
                joint=dict(
                    type="revolute",
                    axis=Y,
                    pivot=CENTER,
                    limits=[-15, 15],
                    value=EXPORT_POSE["cell"],
                ),
            ),
        ],
    }


def with_beam(design):
    """Add a rigid, coaxial child only in the verification assembly."""
    beam = solid(cylinder("reserved_volume", -22, 22, 6.5))
    return {
        **design,
        "parts": dict(design["parts"], beam=beam),
        "instances": design["instances"] + [dict(id="beam", part="beam", parent="cell")],
    }


def requirements(continuous=False):
    checks = []
    for left, right, minimum, n in (
        ("cell", "fork", 0.20, 64),
        ("beam", "cell", 0.75, 20),
        ("beam", "fork", 0.75, 8),
    ):
        check = dict(
            id=f"{left}_{right}", kind="clearance", left=left, right=right, minimum_mm=minimum
        )
        if continuous:
            check.update(kind="path", start={"cell": -15}, end={"cell": 15}, segments=n, refine=3)
        checks.append(check)
    return dict(schema="os-mech/assembly-requirements/1", units="mm", checks=checks)


def verdict(condition):
    return "pass" if condition else "fail"


def local_checks(scene):
    # Transverse lines verify dimensions on the actual material, including the
    # central air space between the two integrated pins. Endpoints are in air.
    checks = {}
    for name, part, axis, at, expected in (
        ("deck_window", "fork", 0, (0, 0, -10), [(-20, -11), (11, 20)]),
        ("deck_width", "fork", 1, (0, 0, -10), [(-19, -11), (11, 19)]),
        ("deck_depth", "fork", 2, (15, 0, 0), [(-12, -8)]),
        ("cheeks", "fork", 1, (0, 0, 4), [(-17, -13), (13, 17)]),
        ("south_height", "fork", 2, (3, -15, 0), [(-12, 5)]),
        ("north_height", "fork", 2, (3, 15, 0), [(-12, 5)]),
        ("south_bore", "fork", 0, (0, -15, 0), [(-4, -2.3), (2.3, 4)]),
        ("north_bore", "fork", 0, (0, 15, 0), [(-4, -2.3), (2.3, 4)]),
        ("ring", "cell", 0, (0, 0, 0), [(-12, -8), (8, 12)]),
        ("ring_depth", "cell", 2, (10, 0, 0), [(-3, 3)]),
        ("pins_and_open_bore", "cell", 1, (0, 0, 0), [(-18, -8), (8, 18)]),
        ("south_pin", "cell", 2, (0, -15, 0), [(-2, 2)]),
        ("north_pin", "cell", 2, (0, 15, 0), [(-2, 2)]),
        ("beam_length", "beam", 2, (0, 0, 0), [(-22, 22)]),
        ("beam_diameter", "beam", 0, (0, 0, 0), [(-6.5, 6.5)]),
    ):
        a, b = list(at), list(at)
        a[axis], b[axis] = -30, 30
        query = material_intervals(scene.parts[part], a, b)
        observed = [(i["entry_mm"][axis], i["exit_mm"][axis]) for i in query["intervals"] or []]
        ok = len(observed) == len(expected) and all(
            math.dist(m, e) <= EPS for m, e in zip(observed, expected, strict=False)
        )
        checks[name] = dict(
            part=part,
            from_mm=a,
            to_mm=b,
            along="XYZ"[axis],
            expected_mm=expected,
            observed_mm=observed,
            status=verdict(ok) if query["status"] == "ok" else "unknown",
            reason=query.get("reason"),
        )
    return checks


def supports(inspections, frames, part, radius, side, coordinate):
    """Intersect measured cylinder support lines with a central world plane."""
    lines = []
    frame = frames[part]
    for face in inspections[part]["faces"]:
        if face["type"] != "cylinder" or face["side"] != side or abs(face["radius"] - radius) > EPS:
            continue
        p = frame.point(face["point"])
        d = frame.direction(face["axis"])
        if d[coordinate] < 0:
            d = [-v for v in d]
        shift = (CENTER[coordinate] - p[coordinate]) / d[coordinate]
        anchor = [u + shift * v for u, v in zip(p, d, strict=False)]
        lines.append(
            dict(
                point_mm=anchor,
                direction=d,
                radius_mm=face["radius"],
                face_centroid_mm=frame.point(face["centroid_mm"]),
            )
        )
    return sorted(lines, key=lambda item: item["face_centroid_mm"][1])


def pose_check(scene, inspections, angle):
    positions = {"cell": angle}
    report = scene.report(requirements(), positions=positions)
    frames = scene.frames(positions)
    pins = supports(inspections, frames, "cell", 2, "outer", 1)
    bearings = supports(inspections, frames, "fork", 2.3, "inner", 1)
    aperture = supports(inspections, frames, "cell", 8, "inner", 2)
    beam = supports(inspections, frames, "beam", 6.5, "outer", 2)
    theta = math.radians(angle)
    optical = [math.sin(theta), 0, math.cos(theta)]
    aligned = (
        len(pins) == len(bearings) == 2
        and len(aperture) == len(beam) == 1
        and all(
            math.dist(line["point_mm"], CENTER) <= EPS
            and math.dist(line["direction"], target) <= 1e-9
            for lines, target in ((pins + bearings, Y), (aperture + beam, optical))
            for line in lines
        )
    )
    return dict(
        angle_deg=angle,
        pose_id=report["pose_id"],
        axis_status=verdict(aligned),
        trunnions=pins,
        cheek_bores=bearings,
        pivot_mm=pins[0]["point_mm"] if pins else None,
        optical_axis=aperture[0] if aperture else None,
        beam_axis=beam,
        clearance_status=report["status"],
        clearances={c["id"]: c for c in report["checks"]},
    )


def analytic_bounds():
    # Full derivation in SOLUTION.md. All quantities here refer to local C.
    limit = math.radians(15)
    s, c = math.sin(limit), math.cos(limit)
    pairs = {
        "cell_fork": (
            0.2,
            {
                "ring_cheeks": 13 - 12,
                "pins_cheeks": 2.3 - 2,
                "ring_deck": 8 - 3 * c - 12 * s,
                "pins_deck": 8 - 2,
            },
        ),
        "beam_cell": (0.75, {"ring": 8 - 6.5, "pins": 10 - 6.5}),
        "beam_fork": (0.75, {"cheeks": 13 - 6.5, "deck": 11 * c - 12 * s - 6.5}),
    }
    return {
        name: dict(
            status=verdict(min(bounds.values()) >= minimum),
            minimum_mm=minimum,
            lower_bound_mm=min(bounds.values()),
            contributions_mm=bounds,
        )
        for name, (minimum, bounds) in pairs.items()
    }


def step_check(machine, path):
    packet = import_cad(path.read_bytes(), format="step", units="mm")
    replay = Assembly(packet["document"])
    criteria = requirements()
    criteria["checks"] = [c for c in criteria["checks"] if c["id"] == "cell_fork"]
    imported_gap = replay.report(criteria)["checks"][0]
    reference, actual = machine.frames(EXPORT_POSE), replay.frames()
    errors = {}
    for part in ("fork", "cell"):
        before, after = reference[part], actual[part]
        volume_change = replay.parts[part].volume_mm3 - machine.parts[part].volume_mm3
        errors[part] = dict(
            delta_volume_mm3=volume_change,
            translation_error_mm=math.dist(before.point((0, 0, 0)), after.point((0, 0, 0))),
            max_basis_error=max(
                math.dist(before.direction(d), after.direction(d)) for d in (X, Y, Z)
            ),
        )
    ok = (
        imported_gap["status"] == "pass"
        and set(actual) == set(reference) == {"fork", "cell"}
        and set(replay.parts) == set(machine.parts)
        and all(
            d["after"]["boolean_ready"] and d["after"]["valid"] and d["after"]["closed"]
            for d in packet["diagnostics"]
        )
        and all(
            abs(item["delta_volume_mm3"]) <= 0.001
            and item["translation_error_mm"] <= EPS
            and item["max_basis_error"] <= 1e-9
            for item in errors.values()
        )
    )
    return dict(
        status=verdict(ok),
        file=path.name,
        source=packet["source"],
        diagnostics=packet["diagnostics"],
        occurrences=packet["occurrences"],
        errors=errors,
        pose=EXPORT_POSE,
        imported_clearance=imported_gap,
    )


def save(path, data):
    with path.open("x", encoding="utf-8") as handle:
        json.dump(data, handle, allow_nan=False, indent=2)
        handle.write("\n")


def solve(out):
    out.mkdir(parents=True, exist_ok=False)
    source = out / "design.json"
    save(source, mechanical_design())
    design = loads(source.read_text(encoding="utf-8"))
    machine = Assembly(design)
    step = out / "result.step"
    with step.open("xb") as handle:
        handle.write(machine.step_bytes(positions=EXPORT_POSE))

    augmented = with_beam(design)
    save(out / "verification.json", augmented)
    scene = Assembly(augmented)
    inspections = {part: body.inspect() for part, body in scene.parts.items()}
    probes = local_checks(scene)
    poses = [pose_check(scene, inspections, a) for a in ANGLES]
    criteria = requirements(continuous=True)
    save(out / "path-requirements.json", criteria)
    report = scene.report(criteria)
    save(out / "path-report.json", report)
    paths = {
        check["id"]: dict(
            status=check["status"],
            coverage=check["coverage"],
            sample_count=len(check["samples"]),
            interval_count=len(check["intervals"]),
            lower_bound_mm=min(i["lower_bound_mm"] for i in check["intervals"])
            if check["coverage"] == "complete"
            else None,
        )
        for check in report["checks"]
    }
    step_result = step_check(machine, step)
    analytic = analytic_bounds()
    summary = machine.summary()
    statuses = (
        {
            "one_revolute_dof": verdict(summary["dof"] == 1),
            "step_round_trip": step_result["status"],
            "continuous_sdk": report["status"],
        }
        | {f"probe_{name}": item["status"] for name, item in probes.items()}
        | {
            f"pose_{p['angle_deg']}_{key}": p[key]
            for p in poses
            for key in ("axis_status", "clearance_status")
        }
        | {f"bound_{name}": item["status"] for name, item in analytic.items()}
    )
    status = (
        "pass"
        if set(statuses.values()) == {"pass"}
        else "fail"
        if "fail" in statuses.values()
        else "unknown"
    )
    evidence = dict(
        status=status,
        checks=statuses,
        units="mm",
        angles="deg",
        axes="World coordinates for poses and STEP. Local coordinates for probes.",
        scope="Nominal rigid motion only. No assembly sequence, retention, "
        "locking, actuation, manufacturing tolerance or optical evaluation.",
        assembly=summary,
        poses=poses,
        local_probes=probes,
        continuous_interval_deg=[-15, 15],
        continuous_analytic=analytic,
        continuous_sdk=paths,
        motion_detail="path-report.json",
        step=step_result,
    )
    save(out / "evidence.json", evidence)
    print(
        json.dumps(
            dict(status=status, checks=statuses, paths=paths, step=step_result["errors"]),
            allow_nan=False,
        )
    )
    return {"pass": 0, "fail": 1, "unknown": 3}[status]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path, help="new output directory")
    raise SystemExit(solve(parser.parse_args().out))
