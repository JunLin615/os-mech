"""Nominal geometry, parameter changes and checks against independent requirements."""

import math
from copy import deepcopy
from pathlib import Path

import pytest

from os_mech import KernelError, ModelError, build, capabilities, loads

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def example(name):
    return loads((EXAMPLES / f"{name}.json").read_text(encoding="utf-8"))


def test_candidate_loop_keeps_the_same_requirement_and_original_design():
    plate = example("plate")
    shaft = example("shaft")
    reports = []
    for radius, expected in [(10, "interference"), (10.8, "insufficient_gap"), (11, "clear")]:
        part = build(plate, overrides={"bore": radius})
        report = part.report(shaft)
        reports.append(report)
        assert report["volume_mm3"] == pytest.approx(
            6 * (64 * 40 - math.pi * (radius**2 + 4 * 1.7**2)), rel=1e-8
        )
        check = report["checks"][0]
        assert check["reason"] == expected
        assert check["gap_mm"] == pytest.approx(max(0, radius - 10.5))
        assert check["interference_mm3"] == pytest.approx(
            6 * math.pi * max(0, 10.5**2 - radius**2), abs=1e-7
        )
        if radius > 10.5:
            assert math.dist(*check["nearest_mm"]) == pytest.approx(check["gap_mm"])
    assert [r["status"] for r in reports] == ["fail", "fail", "pass"]
    assert len({r["design_id"] for r in reports}) == 3
    assert len({r["requirements_id"] for r in reports}) == 1
    assert plate == example("plate")
    assert shaft == example("shaft")
    assert reports[-1]["design_id"] == build(plate).report()["design_id"]


def test_revolved_sleeve_without_checks_is_not_verified():
    sleeve = example("sleeve")
    part = build(sleeve)
    sleeve["features"].clear()
    sleeve["parameters"]["outer"] = 99
    report = part.report()
    assert report["parameters"]["outer"] == 16
    assert report["status"] == "not_run"
    assert report["checks"] == []
    assert report["requirements_id"] is None
    assert part.volume_mm3 == pytest.approx(
        math.pi * (2 * (16**2 - 11**2) + 6 * (16**2 - 11.5**2) + 4 * (16**2 - 14**2))
    )


def test_ambiguous_check_does_not_erase_other_evidence():
    part = build(example("sleeve"))
    req = example("shaft")
    bad = deepcopy(req["checks"][0])
    bad["id"] = "empty"
    bad["against"]["features"].append(
        {"id": "void", "op": "cut", "left": "swept", "right": "swept"}
    )
    bad["against"]["result"] = "void"
    req["checks"].append(bad)
    report = part.report(req)
    assert report["status"] == "unknown"
    good, unknown = report["checks"]
    assert good["status"] == "pass"
    assert unknown["status"] == "unknown"
    assert unknown["error"]["feature"] == "void"
    assert "gap_mm" not in unknown
    req["checks"][0]["minimum_mm"] = 1
    report = part.report(req)
    assert report["status"] == "fail"
    assert [c["status"] for c in report["checks"]] == ["fail", "unknown"]


def test_zero_threshold_withholds_unresolved_contact_and_fails_positive_overlap():
    shaft = example("shaft")
    shaft["checks"][0]["minimum_mm"] = 0
    plate = example("plate")
    contact = build(plate, overrides={"bore": 10.5}).report(shaft)
    assert contact["status"] == "unknown"
    assert contact["checks"][0]["reason"] == "unresolved_contact"
    assert build(plate).report(shaft)["status"] == "pass"
    assert build(plate, overrides={"bore": 10}).report(shaft)["status"] == "fail"


def test_inputs_and_errors_are_separate():
    with pytest.raises(ModelError):
        build(example("plate"), overrides={"minimum_mm": 0})
    with pytest.raises(KernelError):
        build(example("plate"), overrides={"bore": 100})
    assert "revolve" in capabilities()["operations"]
