"""Examples served to agents must be usable outside a source checkout."""

import json
import subprocess
import sys
from pathlib import Path

import pytest

from os_mech import (
    ModelError,
    capabilities,
    cli,
    describe_feature,
    describe_task,
    example,
    run_task,
)
from os_mech.tasks import TASK, WORKFLOW, verdict

INFO = capabilities()


def test_examples_are_detached_curated_and_do_not_load_the_kernel():
    documents = INFO["examples"]["documents"]
    root = Path(__file__).resolve().parents[1] / "examples"
    assert documents == sorted(p.relative_to(root).as_posix() for p in root.rglob("*.json"))
    for name in documents:
        first = example(name)
        assert first == json.loads((root / name).read_bytes())
        first.clear()
        assert example(name)
    for name in INFO["operations"]:
        if name != "brep":
            assert example(name) == describe_feature(name)["example"]
    subprocess.run(
        [
            sys.executable,
            "-I",
            "-B",
            "-c",
            "import os_mech as m, sys; v=m.capabilities(); "
            "assert all(m.example(k) for k in v['tasks']['operations']); "
            "assert 'OCP' not in sys.modules",
        ],
        check=True,
    )


@pytest.mark.parametrize("name", INFO["tasks"]["operations"])
def test_each_discovered_task_runs_an_example(name):
    assert describe_task(name)["example_command"] == "os-mech example " + name
    job = example(name)
    if job["schema"] == TASK:
        assert job["op"] == name
    else:
        assert job["schema"] == WORKFLOW and job["steps"][-1]["op"] == name
    reply = run_task(json.loads(json.dumps(job, allow_nan=False)))
    assert not reply.get("stopped_at")
    if name in ("diagnose", "tolerance_report"):
        assert verdict(reply) == "fail"
    else:
        assert verdict(reply) in ("ok", "pass"), reply.get("error")
    if name == "repair":
        assert reply["best"]["overrides"] == {"bore": 11}
    if name == "merge_designs":
        assert reply["outputs"]["result"]["accepted"]


@pytest.mark.parametrize(
    "name", ["brep", "missing", "../plate.json", "/plate.json", "rules/../plate.json", ""]
)
def test_unknown_name_or_missing_stock_is_explicit(name):
    with pytest.raises(ModelError):
        example(name)


def test_cli_preserves_files_and_resolved_cad_comparisons(tmp_path, capsys):
    p = tmp_path / "trial.json"
    assert cli.main(["example", "compare_cad", "--out", str(p)]) == 0
    saved = json.loads(capsys.readouterr().out)
    assert saved["result_schema"] == TASK
    assert cli.main(["example", "plate.json", "--out", str(p)]) == 2
    capsys.readouterr()
    assert cli.main(["task", str(p), "--in-process"]) == 0
    assert json.loads(capsys.readouterr().out)["status"] == "changed"
    result_path = tmp_path / "comparison.json"
    assert cli.main(["task", str(p), "--in-process", "--out", str(result_path)]) == 0
    summary = json.loads(capsys.readouterr().out)
    assert summary["status"] == "ok" and summary["result_status"] == "changed"
    assert summary["result_status"] == json.loads(result_path.read_bytes())["status"]
    job = example("compare_cad")
    job["args"]["after"] = job["args"]["before"]
    replay = run_task(
        {
            "schema": WORKFLOW,
            "units": "mm",
            "steps": [
                dict(id="same", op="compare_cad", args=job["args"]),
                dict(id="observe", op="inspect", args={"document": job["args"]["after"]}),
            ],
        }
    )
    assert replay["outputs"]["same"]["status"] == "unchanged"
    assert replay["steps"][0]["result_status"] == "unchanged"
    assert replay["status"] == "ok" and replay["stopped_at"] is None
