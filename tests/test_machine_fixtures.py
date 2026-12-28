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


def test_release_inventory_cannot_drop_clear_or_touch_rows():
    verify = load("release_checks")._gauge_report
    request = [
        dict(id="approach", instances=["base", "lid"], minimum_mm=0),
        dict(id="touch", instances=["lid"], minimum_mm=0),
    ]
    clear = dict(
        instance="base", method="aabb", status="pass", reason="separated_bounds", lower_bound_mm=1.0
    )
    touch = dict(
        instance="lid",
        method="exact",
        status="unknown",
        reason="unresolved_contact",
        gap_mm=0,
        interference_mm3=0,
    )
    approach = dict(id="approach", instances=[clear, dict(clear, instance="lid")])
    checks = [approach, dict(id="touch", instances=[touch])]
    result = dict(pair_count=3, narrow_count=1, culled_count=2, unresolved_count=1, checks=checks)

    class Scene:
        def check_gauges(self, requests):
            return result

    scene = Scene()
    verify(scene, request)
    result["checks"] = checks[:1]
    with pytest.raises(ValueError, match="inventory"):
        verify(scene, request)
    result["checks"] = checks
    approach["instances"].pop()
    with pytest.raises(ValueError, match="targets"):
        verify(scene, request)
    approach["instances"].append(dict(clear, instance="lid"))
    touch["status"] = "pass"
    with pytest.raises(ValueError, match="unresolved"):
        verify(scene, request)


def test_required_contact_inventory_needs_every_measurement():
    verify = load("handoff")._contacts
    rule = dict(left="base", right="lid", maximum_gap_mm=2e-6)
    measurement = dict(left="base", right="lid", status="pass", gap_mm=0, interference_mm3=0)
    proximity = dict(status="pass", reason="within_gap_limit", gap_mm=0)
    row = dict(
        rule, measurement=measurement, proximity=proximity, status="pass", reason="within_gap_limit"
    )
    report = dict(pair_count=1, pairs=[row])
    verify([rule], report)
    with pytest.raises(ValueError, match="omitted"):
        verify([rule], dict(report, pairs=[]))
    for damage in (
        dict(left="other"),
        dict(interference_mm3=0.001),
        dict(gap_mm=0.05),
        dict(status="unknown"),
    ):
        row["measurement"] = {**measurement, **damage}
        with pytest.raises(ValueError, match="inconsistent"):
            verify([rule], report)


def test_correct_contact_total_cannot_hide_broad_phase_omissions():
    compare = load("handoff")._static_contacts
    measurement = dict(left="A", right="B", reason="nominal_contact_allowed", gap_mm=0)
    pair = {"measurement": measurement}
    support = {"pairs": [pair]}
    static = dict(pair_count=3, narrow_count=2, culled_count=1, witnesses=[measurement])
    compare(static, support)
    for damage in [
        dict(narrow_count=0, culled_count=3, witnesses=[]),
        dict(culled_count=2),
        dict(witnesses=[]),
        dict(witnesses=[dict(measurement, gap_mm=0.05)]),
    ]:
        with pytest.raises(ValueError, match="Static"):
            compare({**static, **damage}, support)


def test_station_coverage_checks_each_family_and_current_pose(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT))
    verify = load("station_checks")._measurements
    rule = dict(id="gap", kind="clearance", left="A", right="B", minimum_mm=0.05)
    source = dict(id="home", checks={"requirements": {"checks": [rule]}})
    pose = dict(pose_id="home", assembly_id="assembly", positions={"slide": 0})
    row = dict(rule, status="pass", gap_mm=0.1, interference_mm3=0)
    report = dict(pose, status="pass", checks=[row])
    group = dict(kind="requirements", source="station", status="pass", report=report)
    station = dict(pose, status="pass", checks=[group])
    verify(source, station)
    with pytest.raises(ValueError, match="Missing checks"):
        verify(source, dict(station, checks=[]))
    with pytest.raises(ValueError, match="Stale"):
        verify(source, dict(station, pose_id="away"))
    report["checks"] = []
    with pytest.raises(ValueError, match="Incomplete"):
        verify(source, station)
