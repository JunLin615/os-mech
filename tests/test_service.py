"""Service plans only change the present inventory after verified moves."""

from copy import deepcopy

import pytest

from os_mech import Assembly, ModelError, check_service, example, run_task


@pytest.fixture
def demo():
    value = example("check_service")["args"]
    return Assembly(value["subject"]), value["plan"]


def test_replay_inventory_without_mutating_input(demo):
    scene, plan = demo
    original = deepcopy(plan)
    report = scene.check_service(plan)
    assert report == run_task(example("check_service"))
    assert report["pose_id"] == scene.report()["pose_id"]
    assert report["status"] == "pass" and report["pair_count"] == 8
    assert report["completed_steps"] == 2 and report["first_problem"] is None
    lift, replace = report["steps"]
    assert lift["motion"]["end_frames"] == replace["motion"]["start_frames"]
    assert lift["removed_after"] == replace["removed_before"] == ["clamp", "grip", "lid"]
    assert replace["motion"]["fixed"] == ["base", "rail"]
    assert replace["removed_after"] == report["final_removed"] == ["clamp"]
    assert plan == original
    plan["target_removed"] = []
    assert check_service(scene, plan)["reason"] == "target_inventory_mismatch"


def test_retained_fastener_stops_reassembly(demo):
    scene, plan = demo
    plan["removed"] = []
    record = scene.check_service(plan)
    assert record["status"] == "fail" and record["final_removed"] == []
    assert record["completed_steps"] == 0
    hit = record["first_problem"]["obstruction"]
    assert hit["fixed"] == "clamp" and hit["moving"] == "grip"
    assert 0 <= hit["possible_from_t"] <= hit["witness_t"] <= 1
    assert record["steps"][1]["status"] == "not_run"
    assert record["steps"][1]["blocked_by"] == "lift"
    plan["steps"][0]["requires"] = dict(removed=["clamp"])
    result = scene.check_service(plan)
    assert result["steps"][0]["missing"]["removed"] == ["clamp"]
    assert result["pair_count"] == 0


def test_real_removal_updates_fixed_set(demo):
    scene, plan = demo
    plan["removed"] = []
    plan["steps"].insert(
        0, dict(id="free", moving=["clamp"], direction="removal", approach=[0, 0, 4])
    )
    plan["steps"][1]["requires"] = {
        "completed": ["free"],
        "removed": ["clamp"],
        "present": ["grip"],
    }
    result = scene.check_service(plan)
    assert result["status"] == "pass" and result["completed_steps"] == 3
    assert result["steps"][0]["motion"]["fixed"] == ["base", "grip", "lid", "rail"]
    assert result["steps"][1]["motion"]["fixed"] == ["base", "rail"]
    assert result["steps"][1]["motion"]["removed"] == ["clamp"]
    plan["steps"][2]["direction"] = "removal"
    bad = scene.check_service(plan)
    assert bad["status"] == "fail" and bad["final_removed"] == ["clamp", "grip", "lid"]
    assert bad["steps"][-1]["missing"]["present"] == ["grip", "lid"]


def test_incomplete_unknown_or_early_failure_never_updates_inventory(demo, monkeypatch):
    scene, plan = demo
    first = plan["steps"][0]
    first.pop("seats")
    result = scene.check_service(plan)
    assert result["status"] == "unknown"
    assert result["completed_steps"] == 0 and result["final_removed"] == ["clamp"]
    assert result["steps"][1]["status"] == "not_run"
    plan["removed"] = ["base", "rail", "clamp"]
    assert scene.check_service(plan)["reason"] == "no_external_pairs"
    plan["removed"] = ["clamp"]
    monkeypatch.setattr("os_mech.service.MAX_PAIRS", 2)
    assert scene.check_service(plan)["reason"] == "pair_budget"


def test_service_uses_pose_and_accepts_interval_task():
    args = example("check_service")["args"]
    shifted = check_service(**args, positions={"lid": 2.1})
    assert shifted["status"] == "fail" and shifted["reason"] == "missing_contact"
    task = example("analyze_intervals")
    expected = run_task(task)
    assert expected["status"] == "pass"
    args = task["args"]
    assert Assembly(args["assembly"]).analyze_intervals(args["request"]) == expected


@pytest.mark.parametrize(
    "change",
    [
        {"requires": {"completed": ["replace"]}},
        {"moving": ["lid", "lid"]},
        {"removed": ["grip"]},
        {"requires": {"removed": ["lid"], "present": ["lid"]}},
        {"direction": "park"},
        {"moving": ["absent"]},
        {"descendants": 1},
        {"id": "replace"},
        {"fixed": []},
        {"extra": True},
    ],
)
def test_inconsistent_plan(demo, change):
    scene, plan = demo
    plan["steps"][0].update(change)
    with pytest.raises(ModelError):
        scene.check_service(plan)
