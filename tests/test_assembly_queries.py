"""Check every surface that a headless caller can use to run an assembly query."""

import json
from pathlib import Path

import pytest

from os_mech import Assembly, example, isolated_task, run_task
from os_mech.cli import main
from os_mech.tasks import verdict

DATA = Path(__file__).resolve().parents[1] / "examples"


def invoke(capsys, code, *args):
    assert main(list(map(str, args))) == code
    return json.loads(capsys.readouterr().out)


@pytest.mark.parametrize(
    ("operation", "command", "files"),
    [
        (
            "check_paths",
            "paths",
            ["barrel.json", "probes/paths.json", "--roles", "probes/roles.json"],
        ),
        ("probe_segments", "probes", ["barrel.json", "probes/segments.json"]),
        ("check_gauges", "gauges", ["barrel.json", "gauges.json"]),
        (
            "check_group_motion",
            "group-motion",
            ["group-motion/assembly.json", "group-motion/request.json"],
        ),
    ],
)
def test_replay_across_surfaces(operation, command, files, capsys):
    task = example(operation)
    result = run_task(task)
    args = task["args"].copy()
    scene = Assembly(args.pop("subject" if operation == "check_group_motion" else "assembly"))
    assert verdict(result) == "pass"
    assert getattr(scene, operation)(**args) == result == isolated_task(task)
    paths = [DATA / f if f.endswith(".json") else f for f in files]
    assert invoke(capsys, 0, command, *paths) == result


def test_axial_measurement_task_is_replayable(capsys):
    task = example("axial_profile")
    profile = invoke(capsys, 0, "axial-profile", DATA / "axial-profile.json")
    assert run_task(task) == isolated_task(task) == profile
    assert profile["fit"]["center_thickness_mm"] == pytest.approx(20)
    invoke(capsys, 2, "axial-profile", DATA / "axial-profile.json", "--radius-mm", -1)


def test_gauge_failures_reach_cli(capsys):
    args = "gauges", DATA / "barrel.json"
    output = invoke(
        capsys, 1, *args, DATA / "gauges.json", "--position", "ring=2", "--no-accelerate"
    )
    assert output["status"] == "fail" and output["culled_count"] == 0
    invoke(capsys, 2, *args, DATA / "probes/segments.json")


def test_world_probe_selects_only_requested_instances(capsys):
    cmd = ("probes", DATA / "barrel.json", DATA / "probes/segments.json", "--position", "ring=4")
    blocked = invoke(capsys, 1, *cmd, "--instance", "ring", "--no-accelerate")
    assert blocked["instances"] == ["ring"] and not blocked["accelerate"]
    assert blocked["paths"][1]["events"][0]["instance"] == "ring"
    assert invoke(capsys, 0, *cmd, "--instance", "housing")["status"] == "clear"
    invoke(capsys, 2, *cmd, "--instance", "ring", "--instance", "ring")
    invoke(capsys, 2, "probes", DATA / "barrel.json", DATA / "probes/paths.json")
    invoke(capsys, 2, "paths", DATA / "barrel.json", "-", "--roles", "-")


def test_saved_hit_stays_failure_and_cannot_overwrite(tmp_path, capsys):
    path = tmp_path / "blocked.json"
    cmd = (
        "paths",
        DATA / "barrel.json",
        DATA / "probes/paths.json",
        "--roles",
        DATA / "probes/roles.json",
        "--position",
        "ring=20",
        "--out",
        path,
    )
    saved = invoke(capsys, 1, *cmd)
    assert (saved["status"], saved["result_status"]) == ("fail", "blocked")
    original = path.read_bytes()
    assert json.loads(original)["by_path"] == {"blocked": 1, "clear": 1, "unknown": 0}
    assert invoke(capsys, 2, *cmd)["status"] == "error"
    assert path.read_bytes() == original


def test_path_workflow_preserves_raw_status_and_stops_at_obstruction():
    first = example("check_paths")["args"]
    moved = dict(first, positions={"ring": 20})
    steps = [
        {"id": key, "op": "check_paths", "args": args}
        for key, args in (("rest", first), ("shift", moved), ("after", first))
    ]
    flow = {"schema": "os-mech/workflow/1", "units": "mm", "steps": steps}
    result = run_task(flow)
    assert result["status"] == "fail" and result["stopped_at"] == "shift"
    assert [(s["status"], s["result_status"]) for s in result["steps"]] == [
        ("pass", "clear"),
        ("fail", "blocked"),
    ]
    assert verdict({"schema": "other", "status": "clear"}) == "unknown"
