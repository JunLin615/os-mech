"""Independent moving cubes with analytically known gaps, overlaps and displacements."""

import json
import math
from copy import deepcopy
from itertools import pairwise

import pytest

from os_mech import KernelError, ModelError, _kernel, _placement, model, motion
from os_mech.frames import Frame


class Rail:
    """Two 2 mm cubes. Joint lift shifts the first cube perpendicular to the rail."""

    instances = {"a": {}, "b": {}, "lift": {}}

    def __init__(self):
        box = {"id": "cube", "op": "box", "origin": [-1, -1, -1], "size": [2, 2, 2]}
        self.cube = _kernel.build({"features": [box], "result": "cube"})

    def positions(self, overrides=None, path="positions"):
        values = {"a": -5.0, "b": 0.0, "lift": 0.0}
        for key, raw in (overrides or {}).items():
            if key not in values:
                raise ModelError("unknown_joint", f"{path}.{key}", "No joint")
            value = model._literal(raw, f"{path}.{key}")
            if abs(value) > 100:
                raise ModelError("joint_limit", f"{path}.{key}", "Outside range")
            values[key] = value
        return values

    def _shape_at(self, instance, pose):
        y = pose["lift"] if instance == "a" else 0
        return _placement.place(self.cube, Frame(origin=(pose[instance], y, 0)).to_dict())

    def motion_bound(self, instance, start, end):
        dy = end["lift"] - start["lift"] if instance == "a" else 0
        return math.hypot(end[instance] - start[instance], dy)

    def _pose_noise(self, instance, pose):
        return 0


@pytest.fixture
def rail():
    return Rail()


def _static(**fields):
    return {
        "id": "gap",
        "kind": "clearance",
        "left": "a",
        "right": "b",
        "minimum_mm": 0.5,
        **fields,
    }


def _path(**fields):
    return {
        **_static(id="stroke", kind="path"),
        "start": {"a": -5},
        "end": {"a": 5},
        "segments": 1,
        **fields,
    }


def _requirements(*checks):
    return {"schema": "os-mech/assembly-requirements/1", "units": "mm", "checks": list(checks)}


def _result(rail, check, positions=None):
    report = motion.evaluate(rail, _requirements(check), positions)
    json.dumps(report, allow_nan=False)
    (result,) = report["checks"]
    assert result["status"] == report["status"]
    if check["kind"] == "path":
        times = [s["t"] for s in result["samples"]]
        assert times == sorted(set(times))
        assert (times[0], times[-1]) == (0, 1)
        assert [(i["t0"], i["t1"]) for i in result["intervals"]] == list(pairwise(times))
    return result


def test_static_reuses_contact_guard_and_failure_precedence(rail):
    assert motion.evaluate(rail, None) == {
        "checks": [],
        "status": "not_run",
        "requirements_id": None,
    }
    check = _result(rail, _static())
    assert check["status"] == "pass"
    assert check["gap_mm"] == pytest.approx(3)
    assert math.dist(*check["nearest_mm"]) == pytest.approx(3)
    zero = _static(id="zero", minimum_mm=0)
    report = motion.evaluate(rail, _requirements(zero, _static()), {"a": -2})
    assert report["status"] == "fail"
    assert [c["reason"] for c in report["checks"]] == ["unresolved_contact", "insufficient_gap"]


@pytest.mark.parametrize("minimum", [0, 0.5])
def test_two_passing_poses_cannot_certify_a_collision(rail, minimum):
    coarse = _result(rail, _path(minimum_mm=minimum))
    assert coarse["sampled_status"] == "pass"
    assert coarse["status"] == "unknown"
    assert coarse["coverage"] == "partial"
    assert coarse["intervals"][0]["lower_bound_mm"] == 0
    fine = _result(rail, _path(minimum_mm=minimum, refine=1))
    assert fine["status"] == fine["sampled_status"] == "fail"
    assert fine["reason"] == "interference"
    assert fine["witness"]["t"] == 0.5
    assert fine["witness"]["positions"]["a"] == 0
    assert fine["witness"]["interference_mm3"] == pytest.approx(8)
    assert fine["witness"]["nearest_mm"] is None


def test_sum_both_displacements_when_bodies_exchange_places(rail):
    exchange = _path(start={"a": -4, "b": 4}, end={"b": -4, "a": 4})
    result = _result(rail, exchange)
    assert [sample["gap_mm"] for sample in result["samples"]] == pytest.approx([6, 6])
    assert result["intervals"][0]["half_motion_mm"] == [8, 8]
    assert result["status"] == "unknown"
    assert _result(rail, {**exchange, "refine": 1})["status"] == "fail"


def test_path_bound_can_cover_the_full_trajectory_after_refinement(rail):
    check = _path(end={"a": -11})
    assert _result(rail, check)["status"] == "unknown"
    fine = _result(rail, {**check, "refine": 4})
    assert fine["status"] == fine["sampled_status"] == "pass"
    assert fine["coverage"] == "complete"
    assert [sample["t"] for sample in fine["samples"]] == [0, 0.5, 1]
    assert [item["lower_bound_mm"] for item in fine["intervals"]] == pytest.approx([1.5, 4.5])
    assert all(item["status"] == "bounded" for item in fine["intervals"])


def test_grid_miss_retains_samples_and_unexamined_intervals(rail):
    path = _path(start={"a": -9}, end={"a": 15}, segments=4)
    coarse = _result(rail, path)
    assert coarse["status"] == "unknown"
    assert [s["gap_mm"] for s in coarse["samples"]] == pytest.approx([7, 1, 1, 7, 13])
    fine = _result(rail, {**path, "refine": 1})
    assert fine["status"] == "fail"
    assert fine["witness"]["t"] == 0.375
    assert {0, 0.25, 0.5, 0.75, 1} <= {s["t"] for s in fine["samples"]}
    assert any(i.get("stop") == "witness_found" for i in fine["intervals"])


def test_inherited_coordinates_are_separate_from_fixed_criteria(rail):
    source = _requirements(_path())
    saved = deepcopy(source)
    current = {"lift": 10, "a": 12}
    above = motion.evaluate(rail, source, current)
    through = motion.evaluate(rail, _requirements(_path(refine=0)))
    assert above["requirements_id"] == through["requirements_id"]
    assert above["status"] == "pass"
    assert through["status"] == "unknown"
    samples = above["checks"][0]["samples"]
    assert [s["positions"]["a"] for s in samples] == [-5, 5]
    assert [s["positions"]["lift"] for s in samples] == [10, 10]
    samples[0]["positions"]["lift"] = 3
    above["checks"][0]["start"]["a"] = 42
    assert current == {"lift": 10, "a": 12}
    assert source == saved


def test_zero_minimum_still_needs_a_bound_above_the_guard(rail):
    path = _path(start={"a": -1}, end={"a": 1}, minimum_mm=0)
    near = _result(rail, path, {"lift": 3.0000005})
    assert near["status"] == "unknown"
    assert near["sampled_status"] == "pass"
    assert 0 < near["intervals"][0]["lower_bound_mm"] <= 1e-6
    assert _result(rail, path, {"lift": 3.1})["status"] == "pass"
    tangent = _result(rail, path, {"lift": 2})
    assert (tangent["status"], tangent["reason"]) == ("unknown", "unresolved_contact")


def test_sample_budget_stops_without_conferring_success(rail, monkeypatch):
    monkeypatch.setattr(motion, "MAX_SAMPLES", 5)
    path = _path(start={"a": -1}, end={"a": 1}, refine=motion.MAX_REFINE)
    result = _result(rail, path, {"lift": 2.5})
    assert result["sampled_status"] == "pass"
    assert (result["status"], result["reason"]) == ("unknown", "sample_limit")
    assert len(result["samples"]) == result["sample_limit"] == 5
    assert all(i["stop"] == "sample_limit" for i in result["intervals"])


@pytest.mark.parametrize("bound", [math.inf, math.nan, -1])
def test_invalid_motion_bound_is_unresolved(rail, monkeypatch, bound):
    monkeypatch.setattr(rail, "motion_bound", lambda *args: bound)
    result = _result(rail, _path())
    assert result["status"] == "unknown"
    assert result["intervals"][0]["error"]["code"] == "motion_bound_failed"


def test_measurement_problem_is_unknown_even_if_another_pair_passes(rail, monkeypatch):
    real_shape = rail._shape_at

    def failing(instance, pose):
        if pose["a"] == 5:
            raise KernelError("placement_failed", "No placement")
        return real_shape(instance, pose)

    monkeypatch.setattr(rail, "_shape_at", failing)
    report = motion.evaluate(rail, _requirements(_static(), _path()))
    assert report["status"] == "unknown"
    good, bad = report["checks"]
    assert good["status"] == "pass"
    assert bad["sampled_status"] == "unknown"
    assert bad["samples"][1]["error"]["code"] == "placement_failed"


@pytest.mark.parametrize(
    ("check", "code", "field"),
    [
        (_path(id="gap"), "duplicate_id", "id"),
        (_path(kind="sweep"), "unsupported_check", "kind"),
        (_path(left="unknown"), "unknown_instance", "left"),
        (_path(right="a"), "invalid_pair", "right"),
        (_path(minimum_mm=True), "invalid_number", "minimum_mm"),
        (_path(minimum_mm=-1), "invalid_number", "minimum_mm"),
        (_path(start={}), "path_joints", "start"),
        (_path(start={"b": 0}), "path_joints", "end"),
        (_path(end={"x": 4}), "unknown_joint", "end.x"),
        (_path(start={"a": -101}), "joint_limit", "start.a"),
        (_path(end={"a": "$target"}), "invalid_number", "end.a"),
        (_path(segments=0), "invalid_number", "segments"),
        (_path(segments=True), "invalid_number", "segments"),
        (_path(segments=10**80), "resource_limit", "segments"),
        (_path(refine=0.5), "invalid_number", "refine"),
        (_path(refine=-1), "invalid_number", "refine"),
        (_path(refine=10**80), "resource_limit", "refine"),
        (_static(id="extra", refine=3), "unknown_field", "refine"),
    ],
)
def test_all_criteria_are_validated_before_geometry(rail, monkeypatch, check, code, field):
    monkeypatch.setattr(rail, "_shape_at", lambda *args: pytest.fail("premature geometry query"))
    with pytest.raises(ModelError) as caught:
        motion.evaluate(rail, _requirements(_static(), check))
    assert (caught.value.code, caught.value.path) == (code, f"checks[1].{field}")
