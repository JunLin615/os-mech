"""Light checks on the six flight manifests. No CAD builds or ray traces here."""

import json
from collections import Counter
from pathlib import Path
from runpy import run_path

import pytest

ROOT = Path(__file__).resolve().parents[1] / "benchmarks" / "optomech"


def read(path):
    return json.loads(path.read_bytes())


def test_each_pose_has_the_original_inventory_and_discriminating_controls():
    evidence = run_path(str(ROOT / "evidence.py"))
    assert len(evidence["verify_inputs"]()) == 64
    counts = Counter()
    for case in evidence["CASES"]:
        folder = ROOT / "cases" / case
        ref = read(folder / "reference.json")
        doc = read(folder / "assembly.json")
        assert read(folder / "roles.json").keys() == {n["id"] for n in doc["instances"]}
        assert len(doc["instances"]) == ref["instances"]
        assert doc["parts"].keys() == ref["volume_mm3"].keys()
        counts.update(instances=ref["instances"], pairs=ref["pairs"], contacts=len(ref["contacts"]))
        counts["profiles"] += len(ref["axial_intervals_mm"])
        for pose, criteria in ref["poses"].items():
            base = folder / "poses" / pose
            recipe = read(base / "launches.json")
            assert (base / "project.json").is_file()
            for name in ("paths", "targets") if case == "zoom" else ("paths",):
                packet = read(base / f"{name}.json")
                ids = packet["path_ids"]
                assert packet["metadata"]["state"] == pose and packet["metadata"]["case"] == case
                assert ids == [r["id"] for r in packet["paths"]]
                assert len(ids) == len(set(ids))
                if recipe["mode"] == "ray_data":
                    launches = recipe["ids"]
                else:
                    key = "targets" if name == "targets" else "batches"
                    launches = [i for batch in recipe[key] for i in batch["ids"]]
                assert sorted(launches) == sorted(ids)
                if case != "zoom" or name == "targets":
                    assert criteria["blocked"] and criteria["blocked"].keys() <= set(ids)
                    counts["controls"] += len(criteria["blocked"])
                counts[name] += len(ids)
                counts["segments"] += sum(len(r["vertices_mm"]) - 1 for r in packet["paths"])
    assert counts == dict(
        instances=343,
        pairs=14278,
        contacts=406,
        profiles=42,
        paths=1448,
        targets=11,
        controls=222,
        segments=33145,
    )


def test_live_check_cannot_lose_or_move_a_sample():
    compare = run_path(str(ROOT / "replay.py"))["compare"]
    packet = read(ROOT / "cases" / "zoom" / "poses" / "Tele" / "targets.json")
    actual = {p["id"]: p["vertices_mm"] for p in packet["paths"]}
    assert compare(actual, packet)["max_error_mm"] == 0
    first = packet["path_ids"][0]
    with pytest.raises(ValueError, match="path id"):
        compare({k: v for k, v in actual.items() if k != first}, packet)
    actual[first] = [*actual[first][:-1], [0.0, 0.0, 0.0]]
    with pytest.raises(ValueError, match="differs"):
        compare(actual, packet)
