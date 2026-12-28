"""Regenerate the example in a separate OS Optics checkout's Python environment."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path

OUTPUT = Path(__file__).with_name("double_gauss_rays.json")
COMMIT = "dd23cc18c12b490b3145c5dd6d1b9decbfac3637"
CSV = "tests/fixtures/prescriptions/double_gauss_6.csv"
DIGEST = "9735e88809fdc0246f09fd09c642f71666ee7800f0a62270048617a937256ca0"
FIELDS = {"minus5": -5, "axial": 0, "plus5": 5}
STOP = "prescription/STOP-stop"
IMAGE = "observation/image"
WAVE = 550
D = math.sqrt(0.5)
PUPIL = [
    (0, 0),
    (0.5, 0),
    (0, 0.5),
    (-0.5, 0),
    (0, -0.5),
    (1, 0),
    (D, D),
    (0, 1),
    (-D, D),
    (-1, 0),
    (-D, -D),
    (0, -1),
    (D, -D),
]


def source(name, angle):
    a = math.radians(angle)
    return {
        "instance_id": name,
        "optical_role": "source",
        "custom_part": {"custom_part_key": "collimated", "description": "Geometric pupil probe."},
        "nominal_pose": {
            "position_mm": [-10 * math.tan(a), 0, -10],
            "quaternion_wxyz": [math.cos(a / 2), 0, math.sin(a / 2), 0],
        },
        "source_model": {
            "model_kind": "GAUSSIAN_BEAM",
            "wavelength_nm": WAVE,
            "power_w": 0.001,
            "waist_radius_mm": 3,
            "waist_position_mm": 0,
            "m2": 1,
            "polarization": {"kind": "LINEAR", "angle_deg": 0},
        },
    }


def at_z(leg, z):
    start, end = leg["start_mm"], leg["end_mm"]
    if not start[2] < z < end[2]:
        raise ValueError(f"Plane z={z} lies outside the forward air segment")
    t = (z - start[2]) / (end[2] - start[2])
    return [round(start[i] + t * (end[i] - start[i]), 9) or 0.0 for i in (0, 1)] + [z]


def generate():
    os.environ["OS_OPTICS_MONITOR_PROVIDERS"] = "0"
    import os_optics
    from os_optics.local import EvaluationSession, trace_system_pupil
    from os_optics.prescription import import_prescription, merge_into_project

    checkout = Path(os_optics.__file__).resolve().parents[2]
    text = (checkout / CSV).read_text(encoding="utf-8")
    if (os_optics.ENGINE_VERSION, os_optics.SCHEMA_VERSION) != ("0.18.0", "1.14.0"):
        raise ValueError(f"Use the editable OS Optics checkout at {COMMIT}")
    if hashlib.sha256(text.encode()).hexdigest() != DIGEST:
        raise ValueError(f"Wrong source prescription. Check {checkout / CSV}")
    lens = import_prescription(text, glass_source="inline", unknown_glass="refuse")
    image_z = float(lens.report["image_plane_z_mm"])
    base = {
        "schema": "opensci.project",
        "project_schema_version": "2.0",
        "design_intent": "OPTICAL_SYSTEM",
        "components": [source(name, angle) for name, angle in FIELDS.items()],
        "environment": {"temperature_c": "20", "pressure_pa": "101325"},
        "observations": [
            {
                "observation_id": "image",
                "pose": {"position_mm": [0, 0, image_z], "quaternion_wxyz": [1, 0, 0, 0]},
                "absorbing": True,
            }
        ],
        "system_aperture": {
            "kind": "FLOAT_BY_STOP",
            "object_conjugate": "INFINITE",
            "stop_surface_id": STOP,
            "primary_wavelength_nm": WAVE,
        },
    }
    project = merge_into_project(base, lens)
    session = EvaluationSession()
    segments, clipped = [], []
    lineage = None
    warnings = set()
    for name, angle in FIELDS.items():
        trace = trace_system_pupil(
            project, source_id=name, pupil_coordinates=PUPIL, session=session
        )
        for issue in trace["issues"]:
            if (issue["code"], issue["status"]) != ("BULK_LOSS_NOT_ESTABLISHED", "WARNING"):
                raise ValueError(issue)
            warnings.add(issue["code"])
        for k, (uv, ray) in enumerate(zip(PUPIL, trace["rays"], strict=True)):
            (path,) = ray["paths"]
            item = {
                "ray_id": f"{name}_{k:02}",
                "path_id": path["path_id"],
                "field_deg": angle,
                "pupil_uv": ray["pupil_coordinate"],
            }
            if tuple(item["pupil_uv"]) != uv or not ray["inside_system_aperture"]:
                raise ValueError(f"Unexpected pupil sample {item}")
            termination = path["termination"], path["termination_surface_id"]
            if termination == ("CLIPPED", STOP) and not ray["observations"]:
                clipped.append({**item, "surface_id": STOP})
                continue
            if termination != ("DETECTED", IMAGE):
                raise ValueError(f"Unexpected termination {termination}")
            (crossing,) = ray["observations"]
            leg = path["segments"][-1]
            if (
                crossing["path_id"] != item["path_id"]
                or leg["medium_id"] != "air"
                or leg["end_surface_id"] != IMAGE
                or path["lineage"][-2] != "prescription/L4-S2:refract"
                or sum(step.endswith(":refract") for step in path["lineage"]) != 10
                or f"{STOP}:aperture_stop" not in path["lineage"]
            ):
                raise ValueError(f"Unexpected path {item}")
            lineage = lineage or path["lineage"]
            if lineage != path["lineage"]:
                raise ValueError("Unexpected alternate route")
            segments.append({**item, "start_mm": at_z(leg, 40), "end_mm": at_z(leg, 68)})
    if (len(segments), len(clipped)) != (33, 6):
        raise ValueError("Unexpected number of transmitted or clipped samples")
    return {
        "units": "mm",
        "frame": "Right-handed XYZ, first lens vertex at the origin, optical axis +Z, positive field toward +X.",
        "source": {
            "repository": "https://github.com/JunLin615/os-optics",
            "reference_commit": COMMIT,
            "engine_version": os_optics.ENGINE_VERSION,
            "schema_version": os_optics.SCHEMA_VERSION,
            "fixture": CSV,
            "fixture_sha256_lf": DIGEST,
            "trace": "os_optics.local.trace_system_pupil",
            "vacuum_wavelength_nm": WAVE,
            "temperature_c": 20,
            "pressure_pa": 101325,
            "entrance_pupil_z_mm": round(trace["entrance_pupil_z_mm"], 12),
            "entrance_pupil_radius_mm": round(trace["entrance_pupil_radius_mm"], 12),
            "image_z_mm": image_z,
            "transmitted_lineage": lineage,
            "warnings": sorted(warnings),
        },
        "launched": len(FIELDS) * len(PUPIL),
        "optical_clips": clipped,
        "segments": segments,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--write", action="store_true", help="Replace the JSON example beside this script."
    )
    args = parser.parse_args()
    result = generate()
    payload = json.dumps(result, indent=2, allow_nan=False) + "\n"
    if args.write:
        OUTPUT.write_text(payload, encoding="utf-8", newline="\n")
    elif OUTPUT.read_text(encoding="utf-8") != payload:
        raise SystemExit("The regenerated rays differ from the example")
    print(f"{len(result['segments'])} air segments, {len(result['optical_clips'])} optical clips")
    print(f"SHA-256 (LF) {hashlib.sha256(payload.encode()).hexdigest()}")


if __name__ == "__main__":
    main()
