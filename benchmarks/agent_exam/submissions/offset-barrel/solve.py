"""Build and verify the nominal offset barrel. Only OS Mech and stdlib are needed."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from os_mech import Assembly, loads
from os_mech.exchange import compare_cad, import_cad

# World coordinates in mm. The ring part starts at z=0 so its joint coordinate
# is the actual lower face height. The fixed parts use their installed geometry.
AXIS = (1.0, -1.0)
OUTER, FLAT, LENGTH = 17.0, 14.5, 20.0
THROAT, SOCKET, SEAT = 8.0, 10.5, 3.0
WINDOW_R, WINDOW_T = 10.0, 4.0
RING_RO, RING_RI, RING_T = 20.5 / 2, 16.4 / 2, 2.0
PITCH, DRILL_R = 9.25, 0.5
INSTALLED = SEAT + WINDOW_T + 0.15
FRONT, REAR = 21.0, -3.0


def cylinder(name, radius, z, height, center=AXIS):
    return dict(id=name, op="cylinder", origin=[*center, z], radius=radius, height=height)


def cut(name, stock, tool):
    return dict(id=name, op="cut", left=stock, right=tool)


def part(*features):
    return dict(schema="os-mech/design/1", units="mm", features=features, result=features[-1]["id"])


def ring(z, height):
    """Constant drilled section, also used for the exact translation sweep."""
    x, y = AXIS
    return part(
        cylinder("blank", RING_RO, z, height),
        cylinder("clear-bore", RING_RI, z - 1, height + 2),
        cut("annulus", "blank", "clear-bore"),
        cylinder("north", DRILL_R, z - 1, height + 2, (x, y + PITCH)),
        cylinder("south", DRILL_R, z - 1, height + 2, (x, y - PITCH)),
        dict(id="retainer", op="combine", source="annulus", mode="cut", tools=["north", "south"]),
    )


def design():
    side = OUTER + 1
    barrel = part(
        cylinder("stock", OUTER, 0, LENGTH, (0, 0)),
        dict(
            id="flat-tool",
            op="box",
            origin=[FLAT, -side, -1],
            size=[side - FLAT, 2 * side, LENGTH + 2],
        ),
        cut("d-blank", "stock", "flat-tool"),
        cylinder("pilot", THROAT, -1, LENGTH + 2),
        cut("drilled", "d-blank", "pilot"),
        cylinder("counterbore", SOCKET, SEAT, LENGTH - SEAT + 1),
        cut("barrel", "drilled", "counterbore"),
    )
    parts = dict(
        barrel=barrel,
        window=part(cylinder("window", WINDOW_R, SEAT, WINDOW_T)),
        ring=ring(0, RING_T),
    )
    instances = [dict(id=k, part=k) for k in parts]
    instances[-1]["joint"] = dict(
        type="prismatic", axis=[0, 0, 1], limits=[REAR, FRONT], value=INSTALLED
    )
    return dict(schema="os-mech/assembly/1", units="mm", parts=parts, instances=instances)


def clearance(name, left, right, minimum):
    return dict(id=name, kind="clearance", left=left, right=right, minimum_mm=minimum)


def stroke(name, start, obstacle, minimum, segments, refine=0):
    return dict(
        clearance(name, "ring", obstacle, minimum),
        kind="path",
        start={"ring": start},
        end={"ring": INSTALLED},
        segments=segments,
        refine=refine,
    )


def check_scene(scene, *checks):
    return scene.report(dict(schema="os-mech/assembly-requirements/1", units="mm", checks=checks))


def check_walls(solid, *checks):
    return solid.report(dict(schema="os-mech/requirements/1", units="mm", checks=checks))


def wall(name, start, end, count, minimum):
    return dict(
        id=name, kind="wall", start=start, end=end, interval_count=count, minimum_mm=minimum
    )


def check(condition, message):
    if not condition:
        raise ValueError(message)


def close(value, target, label):
    check(
        math.isclose(value, target, abs_tol=1e-7, rel_tol=1e-10),
        f"{label} measured {value}, expected {target}",
    )


def cylinders(inspection, side):
    return sorted(
        (
            face
            for face in inspection["faces"]
            if face["type"] == "cylinder" and face["side"] == side
        ),
        key=lambda face: face["radius"],
    )


def measured_geometry(scene):
    geometry = {name: solid.inspect() for name, solid in scene.parts.items()}
    barrel, window, retainer = (geometry[k] for k in ("barrel", "window", "ring"))
    throat, socket = cylinders(barrel, "inner")
    (lens,) = cylinders(window, "outer")
    (rim,) = cylinders(retainer, "outer")
    hole1, hole2, bore = cylinders(retainer, "inner")
    for face in (throat, socket, lens, rim, bore):
        close(math.dist(face["point"][:2], AXIS), 0, "optical centering")
    for face in (throat, socket, lens, rim, bore, hole1, hole2):
        close(abs(face["axis"][2]), 1, "parallel to Z")

    seat_z = socket["bounds_mm"]["min"][2]
    close(seat_z, throat["bounds_mm"]["max"][2], "shoulder plane")
    close(seat_z, window["bounds_mm"]["min"][2], "seated window")
    close(seat_z, 3, "shoulder height")
    ring_z = scene.frames()["ring"].point((0, 0, retainer["bounds_mm"]["min"][2]))[2]
    play = ring_z - window["bounds_mm"]["max"][2]
    close(play, 0.15, "axial play")
    radial_window = socket["radius"] - lens["radius"]
    radial_ring = socket["radius"] - rim["radius"]
    close(radial_window, 0.5, "window radial fit")
    close(radial_ring, 0.25, "ring radial fit")

    x, y = AXIS
    flat = check_walls(
        scene.parts["barrel"], wall("socket-to-flat", [x, y, 10], [19, y, 10], 1, 2.8)
    )
    ligaments = check_walls(
        scene.parts["ring"],
        *(
            wall(name, [x, y, 1], [x, y + s * 12, 1], 2, 0.45)
            for name, s in (("north", 1), ("south", -1))
        ),
    )
    check(flat["status"] == ligaments["status"] == "pass", "wall or ligament check failed")
    flat_mm = flat["checks"][0]["minimum_observed_mm"]
    close(flat_mm, barrel["bounds_mm"]["max"][0] - x - socket["radius"], "flat normal")
    close(flat_mm, 3, "flat wall")
    holes = []
    for face, probe in zip(
        sorted((hole1, hole2), key=lambda f: -f["point"][1]), ligaments["checks"], strict=False
    ):
        center = face["point"][:2]
        pitch = math.dist(center, AXIS)
        close(pitch, 9.25, "hole pitch radius")
        close(2 * face["radius"], 1, "spanner diameter")
        for key in ("min", "max"):
            close(face["bounds_mm"][key][2], retainer["bounds_mm"][key][2], "through hole")
        inner, outer = (i["thickness_mm"] for i in probe["measurement"]["intervals"])
        close(inner, pitch - face["radius"] - bore["radius"], "inner ligament")
        close(outer, rim["radius"] - pitch - face["radius"], "outer ligament")
        holes.append(
            dict(
                center_xy_mm=center,
                diameter_mm=2 * face["radius"],
                pitch_mm=pitch,
                inner_ligament_mm=inner,
                outer_ligament_mm=outer,
                through=True,
            )
        )
    close(math.dist(holes[0]["center_xy_mm"], holes[1]["center_xy_mm"]), 18.5, "opposite holes")

    # Independent analytic stock/void accounting catches any unintended extra cuts.
    cap = 17**2 * math.acos(14.5 / 17) - 14.5 * math.sqrt(17**2 - 14.5**2)
    expected = dict(
        barrel=(math.pi * 17**2 - cap) * 20 - math.pi * (8**2 * 3 + 10.5**2 * 17),
        window=math.pi * 10**2 * 4,
        ring=math.pi * (10.25**2 - 8.2**2 - 2 * 0.5**2) * 2,
    )
    for key, volume in expected.items():
        close(geometry[key]["volume_mm3"], volume, f"{key} volume")
    values = dict(
        flat_side_wall_mm=flat_mm,
        window_radial_fit_mm=radial_window,
        ring_radial_fit_mm=radial_ring,
        axial_play_mm=play,
        shoulder_z_mm=seat_z,
        installed_ring_z_mm=ring_z,
        ring_volume_mm3=retainer["volume_mm3"],
        support_width_mm=lens["radius"] - throat["radius"],
        spanner_holes=holes,
    )
    return values, dict(
        flat=flat, ligaments=ligaments, inspected_parts=geometry, analytic_volumes_mm3=expected
    )


def paths(document, scene, measurements):
    # Native path bounds subdivide until the maximum half-step falls below
    # the available margin. Reverse travel needs just one interior collision.
    forward = check_scene(
        scene,
        stroke("front-barrel", FRONT, "barrel", 0.20, 14, 4),
        stroke("front-window", FRONT, "window", 0.10, 14, 4),
    )
    empty = dict(
        document,
        parts={k: v for k, v in document["parts"].items() if k != "window"},
        instances=[i for i in document["instances"] if i["id"] != "window"],
    )
    reverse = check_scene(Assembly(empty), stroke("rear-barrel", REAR, "barrel", 0.20, 3))
    witness = reverse["checks"][0]["witness"]
    check(
        reverse["status"] == "fail" and witness["reason"] == "interference", "rear witness missing"
    )
    close(witness["interference_mm3"], measurements["ring_volume_mm3"], "rear full overlap")

    # If P is the perforated XY annulus then union_z P x [z,z+t]
    # is exactly P x [installed,front+t]. Measure that entire union at once.
    sweep_parts = dict(document["parts"], ring=ring(INSTALLED, FRONT + RING_T - INSTALLED))
    sweep_scene = Assembly(
        dict(document, parts=sweep_parts, instances=[dict(id=k, part=k) for k in sweep_parts])
    )
    swept = check_scene(
        sweep_scene,
        clearance("sweep-barrel", "ring", "barrel", 0.20),
        clearance("sweep-window", "ring", "window", 0.10),
    )
    check(swept["status"] == "pass", "swept solid clearance failed")
    check(
        forward["status"] == "pass" and all(c["coverage"] == "complete" for c in forward["checks"]),
        "incomplete front path bounds",
    )
    close(swept["checks"][0]["gap_mm"], measurements["ring_radial_fit_mm"], "swept barrel gap")
    close(swept["checks"][1]["gap_mm"], measurements["axial_play_mm"], "swept window gap")
    summary = {
        "from_positive_z": dict(
            status="pass",
            coverage="complete",
            window="seated",
            lower_face_z_mm=[FRONT, INSTALLED],
            swept_z_mm=[INSTALLED, FRONT + RING_T],
            minimum_barrel_gap_mm=swept["checks"][0]["gap_mm"],
            minimum_window_gap_mm=swept["checks"][1]["gap_mm"],
            bounds=[
                dict(
                    id=c["id"],
                    intervals=len(c["intervals"]),
                    lower_bound_mm=min(i["lower_bound_mm"] for i in c["intervals"]),
                )
                for c in forward["checks"]
            ],
        ),
        "from_negative_z": dict(
            status="fail",
            window="absent",
            reason="shoulder interference",
            lower_face_z_mm=[REAR, INSTALLED],
            witness_lower_face_z_mm=witness["positions"]["ring"],
            witness=witness,
            positive_overlap_for_lower_z_open_interval_mm=[-RING_T, SEAT],
        ),
    }
    return summary, dict(forward=forward, reverse=reverse, exact_sweep=swept)


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def solve(out: Path):
    out.mkdir(parents=True, exist_ok=False)
    source = out / "design.json"
    write_json(source, design())
    document = loads(source.read_text(encoding="utf-8"))
    scene = Assembly(document)
    measurements, detail = measured_geometry(scene)
    installed = check_scene(
        scene,
        clearance("ring-to-barrel", "ring", "barrel", 0.20),
        clearance("ring-to-window", "ring", "window", 0.10),
    )
    check(installed["status"] == "pass", "installed clearances failed")
    detail["installed"] = installed

    # This gauge belongs only to the test fixture. The window is optically transmissive.
    beam = part(cylinder("beam", 7.75, -1, 22))
    fixture = dict(
        document,
        parts=dict(document["parts"], beam=beam),
        instances=document["instances"] + [dict(id="beam", part="beam")],
    )
    aperture = check_scene(
        Assembly(fixture),
        clearance("beam-barrel", "beam", "barrel", 0.20),
        clearance("beam-ring", "beam", "ring", 0.20),
    )
    check(aperture["status"] == "pass", "beam obstructed")
    gap1, gap2 = (c["gap_mm"] for c in aperture["checks"])
    close(gap1, 0.25, "beam to throat")
    close(gap2, 0.45, "beam to retainer")
    measurements.update(
        beam_barrel_gap_mm=gap1, beam_ring_gap_mm=gap2, aperture_clearance_mm=min(gap1, gap2)
    )
    detail["beam"] = aperture
    insertion, records = paths(document, scene, measurements)
    write_json(out / "paths.json", records)

    step = out / "result.step"
    step.write_bytes(scene.step_bytes())
    imported = import_cad(step.read_bytes(), format="step", units="mm")
    comparison = compare_cad(document, imported)
    check(
        len(imported["occurrences"]) == 3 and comparison["status"] == "unchanged",
        "STEP material or placement changed",
    )
    detail["step_comparison"] = comparison
    detail["step_import"] = {k: v for k, v in imported.items() if k != "document"}
    write_json(out / "checks.json", detail)
    statuses = dict(
        installed=installed["status"],
        flat_wall=detail["flat"]["status"],
        spanner_ligaments=detail["ligaments"]["status"],
        aperture=aperture["status"],
        from_positive_z=insertion["from_positive_z"]["status"],
        from_negative_z=insertion["from_negative_z"]["status"],
        step_round_trip=comparison["status"],
    )
    evidence = dict(
        units="mm",
        assembly_id=installed["assembly_id"],
        versions=installed["versions"],
        statuses=statuses,
        measurements=measurements,
        insertion=insertion,
        reports={
            "checks.json": "Nominal geometry, installed clearances and STEP reimport",
            "paths.json": "Native path bounds, failure witness and exact swept solid",
        },
        scope="Nominal coaxial motion only. Rear failure is required by the intact shoulder. "
        "No accounting for bond, tooling, process variations or optical performance.",
    )
    write_json(out / "evidence.json", evidence)
    return statuses


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out", required=True, type=Path, help="New directory for the design and evidence"
    )
    print(json.dumps(solve(parser.parse_args().out)))
