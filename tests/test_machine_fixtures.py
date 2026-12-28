"""Check the manual suite registry and reference integrity without rebuilding any machine."""

import importlib.util
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1] / "benchmarks" / "machines"


def load(name):
    spec = importlib.util.spec_from_file_location("machine_" + name, ROOT / (name + ".py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_complete_machine_fixture_registry():
    runner = load("flight")
    registry = runner.manifest()["cases"]
    assert len(runner.ORIGINALS) == 7 and len(runner.FOLLOW_UPS) == 3
    assert set(registry) == {d.name for d in (ROOT / "inputs").iterdir() if d.is_dir()}
    assert sum(e["occurrences"] for e in registry.values()) == 224
    assert sum(e["definitions"] for e in registry.values()) == 121
    assert sum(e["contacts"] for e in registry.values()) == 223
    assert sum(math.comb(e["occurrences"], 2) for e in registry.values()) == 3893
    assert sum(len(e["sha256"]) for e in registry.values()) == 55
    for key, entry in registry.items():
        data = runner.load_case(key, entry)
        original = data["assembly.json"]
        ref = data["reference.json"]
        assert original["schema"] == "os-mech/assembly/1"
        assert {k: r["part"] for k, r in ref["bom"].items()} == {
            n["id"]: n["part"] for n in original["instances"]
        }
        checked = ref["contacts"] + [g["pair"] for g in ref["clearances"]]
        assert all(len(set(pair)) == 2 and set(pair) <= ref["bom"].keys() for pair in checked)
        assert len({tuple(sorted(pair)) for pair in checked}) == len(checked)
        assert all((ROOT / f"{name}.py").is_file() for name in runner.CASES[key])
        assert ("land_checks" in runner.CASES[key]) == (key in runner.ORIGINALS)


def test_fixture_compare_rejects_digest_or_missing_controls():
    runner = load("flight")
    key = "reducer"
    row = runner.manifest()["cases"][key]
    row["sha256"]["assembly.json"] = "0" * 64
    with pytest.raises(ValueError, match="Changed fixture"):
        runner.load_case(key, row)
    del row["sha256"]["lands.json"]
    with pytest.raises(ValueError, match="Fixture set"):
        runner.load_case(key, row)


def test_bom_check_catches_a_wrong_pose_without_the_cad_backend():
    compare = load("handoff")._inventory
    pose = dict(origin=[0, 0, 0], x=[1, 0, 0], z=[0, 0, 1])
    expected = {"cap": dict(part="screw", quantity=1, frame=pose)}
    row = dict(id="cap", part="screw", frame=pose, identity="source")
    compare(expected, [row], exchange=True)
    with pytest.raises(ValueError, match="moved"):
        compare(expected, [dict(row, frame={**pose, "origin": [0.01, 0, 0]})], exchange=True)
    with pytest.raises(ValueError, match="identity"):
        compare(expected, [dict(row, identity="generated")], exchange=True)
