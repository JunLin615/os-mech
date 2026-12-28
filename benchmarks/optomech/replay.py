"""Optional optical replay of the finite benchmark paths. Requires OS Optics and OS Optics Kit."""

from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from copy import deepcopy
from pathlib import Path

TOLERANCE_MM = 1e-7
DESIGN = {"origin": [0, 0, 0], "x": [1, 0, 0], "z": [0, 0, 1]}
CASES = ("lens", "published", "zoom", "sheet", "interferometer", "spectrograph")


def read(path):
    return json.loads(path.read_bytes())


def deviation(a, b):
    """Maximum Euclidean distance between corresponding DESIGN vertices in mm."""
    maximum = 0.0
    if len(a) < 2 or len(a) != len(b):
        raise ValueError(f"vertex count mismatch or empty path: {len(a)} vs {len(b)}")
    for p, q in zip(a, b, strict=True):
        if len(p) != 3 or len(q) != 3 or not math.isfinite(error := math.dist(p, q)):
            raise ValueError("expected finite XYZ vertices")
        maximum = max(maximum, error)
    return maximum


def _ray_data(project, recipe, options, packets):
    from os_optics.local import run_optical_project
    from os_optics.results import load_run
    from os_optics_kit.optical_paths import optical_paths

    data = load_run(run_optical_project(project)).ray_data
    packet = optical_paths(data, **options, project=project, **recipe["selection"])
    packets.append(packet)
    rays = packet["metadata"]["rays"]
    selected = set(recipe["ids"])
    for path in packet["paths"]:
        ray = rays[path["id"]]
        path_id, index = ray["path_id"], ray["ray_index"]
        # Chief-only grating paths historically used the native path id alone.
        key = path_id if index == 0 and path_id in selected else f"{path_id}/{index or 'chief'}"
        if key in selected:
            yield key, path["vertices_mm"]


def _batch(project, recipe, batch, session, options, packets):
    from os_optics.local import trace_system_pupil
    from os_optics_kit.optical_paths import optical_paths

    request = batch.copy()
    ids = request.pop("ids")
    options = dict(
        options,
        expected_surfaces=recipe["expected_surfaces"],
        observation_id=recipe["observation_id"],
    )
    if recipe["mode"] == "sequential":
        request["observation_id"] = recipe["observation_id"]
        packet = optical_paths(project, sequential=request, **options)
        copies = 1
    else:
        if "angle_deg" in request:
            # The witness field changes only the EDGE launch attitude on a private Project copy.
            project = deepcopy(project)
            src = next(c for c in project["components"] if c["instance_id"] == request["source_id"])
            half = math.radians(request.pop("angle_deg")) / 2
            src["nominal_pose"]["quaternion_wxyz"] = [math.cos(half), -math.sin(half), 0, 0]
        record = trace_system_pupil(project, session=session, **request)
        packet = optical_paths(record, project=project, **options)
        copies = 2
    packets.append(packet)
    rows = defaultdict(list)
    for path in packet["paths"]:
        ray = packet["metadata"]["rays"][path["id"]]
        rows[ray["sample_index"]].append(path["vertices_mm"])
    if packet["metadata"]["excluded"] or set(rows) != set(range(len(ids))):
        raise ValueError("excluded, extra or missing launch in optical replay")
    for j, key in enumerate(ids):
        paths = rows[j]
        # Both unpolarized branches must reach the image through the complete requested train.
        if len(paths) != copies or deviation(paths[0], paths[-1]) > TOLERANCE_MM:
            raise ValueError(f"inconsistent branch count or geometry for {key}")
        yield key, paths[0]


def retrace(project, recipe, *, state, targets=False, packets=None):
    """Return {historical_id: vertices_mm} from new engine runs. No expected vertices are inputs."""
    from os_optics.local import EvaluationSession

    group = "targets" if targets else "batches"
    if packets is None:
        packets = []
    options = dict(source="replay/" + state + "/" + group, state=state, frame=DESIGN)
    if recipe["mode"] == "ray_data" and not targets:
        ids = recipe["ids"]
        rows = list(_ray_data(project, recipe, options, packets))
    elif recipe["mode"] in ("sequential", "pupil"):
        session = EvaluationSession()
        ids = [key for b in recipe[group] for key in b["ids"]]
        rows = [
            row
            for b in recipe[group]
            for row in _batch(project, recipe, b, session, options, packets)
        ]
    else:
        raise ValueError("unexpected replay mode")
    paths = dict(rows)
    if not ids or len(rows) != len(paths) or len(paths) != len(ids) or set(paths) != set(ids):
        raise ValueError(f"duplicate or missing paths in {state}/{group}")
    return paths


def compare(actual, expected):
    """Check exact path identity, vertex counts and corresponding coordinates."""
    ids = [p["id"] for p in expected["paths"]]
    if (
        not ids
        or expected["units"] != "mm"
        or expected["frame"] != DESIGN
        or ids != expected["path_ids"]
        or len(ids) != len(actual)
        or set(ids) != set(actual)
    ):
        raise ValueError("frame, units or path id mismatch")
    errors = {p["id"]: deviation(actual[p["id"]], p["vertices_mm"]) for p in expected["paths"]}
    worst = max(errors, key=errors.get)
    if errors[worst] > TOLERANCE_MM:
        raise ValueError(f"{worst} differs by {errors[worst]} mm")
    return dict(
        paths=len(ids),
        vertices=sum(map(len, actual.values())),
        max_error_mm=errors[worst],
        worst_path=worst if errors[worst] else None,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cases", type=Path, default=Path(__file__).with_name("cases"))
    parser.add_argument(
        "--launches", type=Path, help="parallel cases root if launch fixtures are stored separately"
    )
    parser.add_argument("--only", nargs="+", choices=CASES, help="case names to run")
    args = parser.parse_args()
    for case in args.only or CASES:
        for pose in ("Wide", "Middle", "Tele") if case == "zoom" else ("nominal",):
            relative = Path(case, "poses", pose)
            project = read(args.cases / relative / "project.json")
            recipe = read((args.launches or args.cases) / relative / "launches.json")
            state = case + "/" + pose
            for name in ("paths", "targets") if case == "zoom" else ("paths",):
                paths = retrace(project, recipe, state=state, targets=name == "targets")
                summary = compare(paths, read(args.cases / relative / (name + ".json")))
                print(json.dumps(dict(state=state, packet=name, **summary)), flush=True)


if __name__ == "__main__":
    main()
