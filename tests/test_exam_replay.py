"""Check the archive and replay safeguards without running any CAD submissions."""

import json
import runpy
import subprocess
import sys
from hashlib import sha256
from pathlib import Path

import pytest

EXAM = Path(__file__).resolve().parents[1] / "benchmarks" / "agent_exam"
REPLAY = runpy.run_path(str(EXAM / "replay.py"))
HISTORY = REPLAY["HISTORY"]
TASKS = {task["id"]: task for task in json.loads((EXAM / "tasks.json").read_bytes())["tasks"]}


def brief(name):
    return (json.dumps(TASKS[name], ensure_ascii=False, indent=2) + "\n").encode()


def test_text_budget_is_bound_to_published_artifacts_and_distinct_from_inference():
    meter = runpy.run_path(str(EXAM / "text_budget.py"))
    report = json.loads((EXAM / "text_sizes.json").read_bytes())
    assert report["reported_inference_usage"] is None
    assert report["cases"].keys() == TASKS.keys()
    for key in meter["FILES"]:
        assert report["artifact_token_totals"][key] == sum(
            row[key]["tokens"] for row in report["cases"].values()
        )
        for name, row in report["cases"].items():
            raw = (
                brief(name)
                if key == "brief.json"
                else (EXAM / "submissions" / name / key).read_bytes()
            )
            assert sha256(raw).hexdigest() == row[key]["sha256"]
            assert len(raw) == row[key]["bytes"]
    log = {name: {"input_tokens": 7, "output_tokens": 5} for name in TASKS}
    assert meter["_usage"](log, TASKS)["totals"] == {"input_tokens": 49, "output_tokens": 35}
    assert meter["_usage"](None, TASKS) is None
    for broken in [
        {},
        {**log, "step-rework": dict(input_tokens=-1, output_tokens=0)},
        {**log, "tilt-cell": dict(input_tokens=True, output_tokens=0)},
    ]:
        with pytest.raises(ValueError):
            meter["_usage"](broken, TASKS)


def test_original_records_and_published_scripts():
    assert len(HISTORY) == 7 and HISTORY.keys() == TASKS.keys()
    assert {p.parent.name for p in (EXAM / "submissions").glob("*/solve.py")} == TASKS.keys()
    for name, record in HISTORY.items():
        path = EXAM / "submissions" / name
        assert (path / "SOLUTION.md").read_bytes()
        assert (
            sha256((path / "solve.py").read_bytes()).hexdigest()
            == record["published_solver_sha256"]
        )
        assert sha256(brief(name)).hexdigest() == record["brief_sha256"]
        assert len(brief(name)) == record["bytes"]["brief.json"]
        for key in ("solver_sha256", "design_sha256", "first_step_sha256"):
            assert len(bytes.fromhex(record[key])) == 32
        assert record["first_design_status"] == record["independent_grade"]["status"] == "pass"
        assert record["independent_grade"]["rejected"] and record["design_repair_iterations"] == 0
        assert record["wall_seconds"]["first_design"] > 0
    assert HISTORY["fixture-bridge"]["first_invocation_status"] == "error"
    assert HISTORY["fixture-bridge"]["python_errors"] == 1
    assert HISTORY["tilt-cell"]["api_errors"] == HISTORY["parallel-grip"]["api_errors"] == 1


@pytest.mark.parametrize("mode", ["ok", "before", "after", "extra", "script", "exit"])
def test_pinned_solver_and_packet_integrity(mode, tmp_path, monkeypatch):
    name = "step-rework"
    packet = tmp_path / "packet"
    packet.mkdir()
    (tmp_path / "logs").mkdir()
    files = {"brief.json": brief(name), "donor.step": b"local stock"}
    issued = {key: {"sha256": sha256(data).hexdigest()} for key, data in files.items()}
    for key, data in files.items():
        (packet / key).write_bytes(data)
    if mode == "before":
        (packet / "donor.step").write_bytes(b"changed")
    elif mode == "extra":
        (packet / "solve.py").touch()
    elif mode == "script":
        monkeypatch.setitem(HISTORY[name], "published_solver_sha256", "0" * 64)

    def launch(args, *, cwd, stdout, **kwargs):
        assert mode in ("ok", "after", "exit")
        assert args == [
            sys.executable,
            "-I",
            "-B",
            "solve.py",
            "--out",
            tmp_path / "results" / name,
        ]
        assert cwd == packet
        assert {p.name for p in cwd.iterdir()} == {"solve.py", "SOLUTION.md", *files}
        assert (cwd / "solve.py").read_bytes() == (
            EXAM / "submissions" / name / "solve.py"
        ).read_bytes()
        if mode == "after":
            (cwd / "brief.json").write_bytes(b"changed")
        stdout.write(b"diagnostics")
        return subprocess.CompletedProcess(args, 3 if mode == "exit" else 0)

    monkeypatch.setattr(subprocess, "run", launch)
    run = REPLAY["solve"](name, packet, issued, tmp_path)
    assert run["inputs_verified"] == (mode in ("ok", "exit"))
    assert ("error" in run) == (mode != "ok")
    if mode in ("before", "extra", "script"):
        assert run["returncode"] is None and run["wall_seconds"] is None
    else:
        assert run["returncode"] == (3 if mode == "exit" else 0)
        assert run["wall_seconds"] >= 0
        assert (tmp_path / "logs" / f"{name}.log").read_bytes() == b"diagnostics"


@pytest.mark.parametrize("mode", ["ok", "failed", "unresolved", "missed", "solver"])
def test_replay_requires_both_solver_and_grade(mode):
    name = "tilt-cell"
    run = {"error": "solver exit"} if mode == "solver" else {}
    item = {
        "status": {"failed": "fail", "unresolved": "unresolved"}.get(mode, "pass"),
        "control": {"mutation": "smaller_deck", "rejected": mode != "missed"},
        "hashes": {"design.json": HISTORY[name]["design_sha256"]},
    }
    grade = {"passed": mode in ("solver", "ok"), "summary": {}, "cases": {name: item}}
    result = REPLAY["report"]({name: run}, grade)
    assert result["passed"] == (mode == "ok")
    assert result["cases"][name]["control_rejected"] == (mode != "missed")
    assert ("error" in run) == (mode != "ok")


def test_cli_rejects_overwrite_and_unknown_case(tmp_path):
    args = [sys.executable, "-I", "-B", EXAM / "replay.py", "--out"]
    result = subprocess.run([*args, tmp_path], capture_output=True)
    assert result.returncode == 2 and b"new output directory" in result.stderr
    result = subprocess.run([*args, tmp_path / "new", "--case", "../other"], capture_output=True)
    assert result.returncode == 2 and not list(tmp_path.iterdir())
