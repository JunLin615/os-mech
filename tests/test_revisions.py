"""Local changes, dependency propagation and recovery after rejected edits."""

import json
import math
from copy import deepcopy
from dataclasses import FrozenInstanceError
from pathlib import Path

import pytest

from os_mech import KernelError, ModelError, Part, build, loads
from os_mech.revisions import _features, compare, revision


def example(name):
    path = Path(__file__).resolve().parents[1] / "examples" / f"{name}.json"
    return loads(path.read_text(encoding="utf-8"))


def test_bore_change_reports_the_entire_dependency_chain_and_new_verdict():
    plate, shaft = example("plate"), example("shaft")
    before = build(plate, overrides={"bore": 10})
    after = build(plate)
    diff = compare(before, after, shaft)
    assert diff["schema"] == "os-mech/diff/1"
    assert diff["before_id"] == before.report()["design_id"]
    assert diff["after_id"] == after.report()["design_id"]
    assert diff["requirements_id"] == after.report(shaft)["requirements_id"]
    assert (diff["before_status"], diff["status"]) == ("fail", "pass")
    assert diff["checks"]["shaft"]["before"]["reason"] == "interference"
    assert diff["checks"]["shaft"]["after"]["status"] == "pass"
    assert diff["parameters"] == {"bore": {"before": 10, "after": 11}}
    assert diff["features"]["changed"] == {"tool": {"radius": diff["parameters"]["bore"]}}
    assert diff["affected_features"] == ["tool", "bored", "mount1", "mount2", "mount3", "mount4"]
    removed = 6 * math.pi * (11**2 - 10**2)
    assert diff["volume_mm3"]["delta"] == pytest.approx(-removed)
    assert diff["volume_mm3"]["removed"] == pytest.approx(removed)
    assert diff["material"]["added"] == []
    assert len(diff["material"]["removed"]) == 1
    assert diff["material"]["removed"][0]["bounds_mm"]["max"] == pytest.approx([11, 11, 6])
    json.dumps(diff, allow_nan=False)


def test_moving_two_mounts_keeps_volume_but_changes_four_local_regions():
    plate = example("plate")
    before = build(plate)
    plate["features"][3]["origin"][0] = -19
    plate["features"][5]["origin"][0] = 19
    after = build(plate)
    diff = compare(before, after)
    assert diff["status"] == "not_run"
    assert diff["volume_mm3"]["delta"] == pytest.approx(0, abs=1e-8)
    assert diff["parameters"] == {}
    volume = 6 * math.pi * 1.7**2
    for direction, xs in (("added", [-26, 26]), ("removed", [-19, 19])):
        pieces = diff["material"][direction]
        assert diff["volume_mm3"][direction] == pytest.approx(2 * volume)
        for piece, x in zip(pieces, xs, strict=True):
            assert piece["volume_mm3"] == pytest.approx(volume)
            assert piece["bounds_mm"]["min"] == pytest.approx([x - 1.7, -15.7, 0])
            assert piece["bounds_mm"]["max"] == pytest.approx([x + 1.7, -12.3, 6])
    diff["features"]["changed"]["drill1"]["origin"]["before"].clear()
    assert before.report()["design_id"] == diff["before_id"]


def test_renaming_a_tool_and_rewiring_operands_leaves_material_unchanged():
    plate = example("plate")
    before = build(plate)
    plate["parameters"]["unused"] = 3
    plate["features"][1]["id"] = "reamer"
    plate["features"][2]["right"] = "reamer"
    diff = compare(before, build(plate))
    assert diff["before_id"] != diff["after_id"]
    assert diff["parameters"] == {"unused": {"before": None, "after": 3}}
    assert diff["features"] == {
        "added": ["reamer"],
        "removed": ["tool"],
        "changed": {"bored": {"right": {"before": "tool", "after": "reamer"}}},
    }
    assert diff["material"] == {"added": [], "removed": []}
    assert {"tool", "reamer", "bored", "mount4"} <= set(diff["affected_features"])


def test_dependency_walk_follows_transform_sources_and_reordered_independent_tools():
    old = [
        {"id": "stock", "op": "box"},
        {"id": "tool", "op": "cylinder", "radius": 1},
        {"id": "moved", "op": "transform", "source": "tool"},
        {"id": "cut", "op": "cut", "left": "stock", "right": "moved"},
        {"id": "result", "op": "transform", "source": "cut"},
    ]
    new = deepcopy(old)
    new[1]["radius"] = 2
    new[0], new[1] = new[1], new[0]
    changes, affected = _features(old, new)
    assert changes["order"]["after"][:2] == ["tool", "stock"]
    assert affected == ["tool", "moved", "cut", "result"]


def test_edit_preserves_source_bindings_criteria_and_the_last_accepted_part():
    plate, shaft = example("plate"), example("shaft")
    base = revision(plate, shaft)
    assert base.accepted
    shaft["checks"][0]["minimum_mm"] = 0
    plate["features"].clear()
    failed = base.edit(overrides={"bore": 10.8})
    assert not failed.accepted
    assert failed.error["code"] == "verification_failed"
    assert failed.part is base.part
    assert failed.report == base.report
    assert failed.candidate_report["checks"][0]["reason"] == "insufficient_gap"
    assert failed.diff["requirements_id"] == base.report["requirements_id"]
    assert failed.diff["status"] == "fail"
    failed.error.clear()
    failed.candidate_report["checks"].clear()
    failed.diff.clear()
    failed.report.clear()
    failed.design["features"].clear()
    with pytest.raises(FrozenInstanceError):
        failed.part = None
    assert failed.error and failed.candidate_report["checks"] and failed.diff
    recovered = failed.edit(overrides={"bore": 12})
    assert recovered.accepted and recovered.error is None
    assert recovered.diff["before_id"] == base.report["design_id"]
    assert recovered.report == recovered.candidate_report
    assert recovered.design["parameters"]["bore"] == 12
    assert recovered.design["features"][1]["radius"] == "$bore"
    assert base.design["parameters"]["bore"] == 11
    assert recovered.edit().diff["affected_features"] == []
    assert recovered.edit(overrides={"bore": 11}).report == base.report


def test_initial_rejection_can_be_repaired_without_treating_it_as_a_baseline():
    plate = example("plate")
    with pytest.raises(ModelError):
        revision(plate, {})
    first = revision(plate, example("shaft"), overrides={"bore": 10})
    assert not first.accepted and first.part is first.report is None
    assert first.candidate_report["status"] == "fail"
    repaired = first.edit(overrides={"bore": 11})
    assert repaired.accepted and repaired.diff is None


def test_edit_recovers_from_bad_inputs_invalid_solids_and_unknown_checks():
    shaft = example("shaft")
    shaft["checks"][0]["minimum_mm"] = 0
    base = revision(example("plate"), shaft)
    bad_input = base.edit(overrides={"missing": 1})
    assert bad_input.error["path"] == "overrides.missing"
    invalid = bad_input.edit(overrides={"bore": 100})
    assert invalid.error["code"] == "solid_count"
    assert invalid.error["feature"] == "bored"
    assert invalid.candidate_report is invalid.diff is None
    contact = invalid.edit(overrides={"bore": 10.5})
    assert contact.error["code"] == "verification_unknown"
    assert contact.diff["checks"]["shaft"]["after"]["status"] == "unknown"
    assert contact.part is base.part
    replacement = example("sleeve")
    repaired = contact.edit(replacement)
    replacement["features"].clear()
    assert repaired.accepted
    assert repaired.design == example("sleeve")
    assert repaired.diff["result"] == {"before": "mount4", "after": "sleeve"}
    assert repaired.report["requirements_id"] == base.report["requirements_id"]


@pytest.mark.parametrize("failure", ["ambiguous", "not_found", "unknown"])
def test_unresolved_datum_alone_rejects_an_edit(monkeypatch, failure):
    original_report = Part.report

    def inspection(part, requirements=None):
        report = original_report(part, requirements)
        status = "resolved" if report["parameters"]["outer"] == 16 else failure
        return {**report, "datums": {"seat": {"status": status}}}

    monkeypatch.setattr(Part, "report", inspection)
    base = revision(example("sleeve"))
    failed = base.edit(overrides={"outer": 17})
    assert base.accepted and not failed.accepted
    assert failed.report["datums"]["seat"]["status"] == "resolved"
    assert failed.error["datums"] == {"seat": failure}
    assert failed.diff["datums"]["seat"]["after"]["status"] == failure
    assert failed.part is base.part


def test_failed_local_measurement_cannot_publish_a_candidate(monkeypatch):
    from os_mech import _changes

    def broken_bounds(_shape):
        raise RuntimeError("native failure")

    base = revision(example("sleeve"))
    monkeypatch.setattr(_changes, "bounds", broken_bounds)
    edit = base.edit(overrides={"outer": 17})
    assert edit.part is base.part and not edit.accepted
    assert edit.error["code"] == "difference_failed"
    assert edit.candidate_report["parameters"]["outer"] == 17
    assert edit.diff is None


def test_lost_equal_volume_regions_cannot_pass_the_partition_check(monkeypatch):
    from os_mech import _changes

    plate = example("plate")
    base = build(plate)
    plate["features"][3]["origin"][0] = -19
    moved = build(plate)
    assert moved.volume_mm3 == pytest.approx(base.volume_mm3)
    monkeypatch.setattr(_changes, "_pieces", lambda a, b: [])
    with pytest.raises(KernelError) as caught:
        compare(base, moved)
    assert caught.value.code == "inconsistent_difference"
