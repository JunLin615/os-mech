"""Data-only workflow, discovery, failure and external process contracts."""

import json
import subprocess
import sys
from copy import deepcopy
from math import pi
from pathlib import Path

import pytest

from os_mech import (
    ModelError,
    WorkerError,
    build,
    capabilities,
    cli,
    describe_task,
    guide,
    isolated_task,
    loads,
    run_task,
)

EXAMPLES = Path(__file__).parents[1] / "examples"


def request(op, **kwargs):
    return dict(schema="os-mech/task/1", units="mm", op=op, args=kwargs)


def read(name):
    return loads((EXAMPLES / (name + ".json")).read_text(encoding="utf8"))


def test_guides_resolve_to_offline_examples_and_mark_source_only_links():
    docs = EXAMPLES.parent / "docs"
    topics = capabilities()["tasks"]["guides"]
    assert set(topics) == {p.stem for p in docs.glob("*.md")}
    for topic in topics:
        page = guide(topic)
        for path, link in page["links"].items():
            assert (docs / path).exists()
            if path.startswith("../examples/") and path.endswith(".json"):
                assert link == {"example": path.removeprefix("../examples/")}
            elif "/" not in path and path.endswith(".md"):
                assert link == {"guide": path[:-3]}
            else:
                assert link == {"source": path}
    assert guide("tasks")["links"]["../examples/agent-workflow.json"] == {
        "example": "agent-workflow.json"
    }
    assert guide("tasks")["links"]["audit.md"] == {"guide": "audit"}
    assert "source" in guide("mesh-client")["links"]["../examples/mesh_client.py"]


def test_discovery_json_and_every_task_is_described():
    info = capabilities()
    tasks = info["tasks"]
    assert info["optional_fields"]["thread"] == ["hand"]
    assert "audit" in tasks["operations"] and "resolve_reference" in tasks["operations"]
    for name, entry in tasks["operations"].items():
        description = describe_task(name)
        assert entry["guide"] in tasks["guides"]
        assert entry["required"] == list(description["template"]["args"])
        json.dumps(description, allow_nan=False)
    assert "os-mech/workflow/1" in guide("tasks")["text"]
    with pytest.raises(ModelError):
        guide("../README")
    proc = subprocess.run(
        [
            sys.executable,
            "-I",
            "-B",
            "-c",
            "import os_mech,sys; os_mech.capabilities(); assert 'OCP' not in sys.modules",
        ],
        check=False,
    )
    assert proc.returncode == 0


def test_single_reports_and_replay():
    part = read("plate")
    raw = request("evaluate", document=part, requirements=read("shaft"))
    result = run_task(raw)
    assert result["status"] == "pass" and result == isolated_task(raw)
    assert run_task(request("inspect", document=part))["volume_mm3"] == pytest.approx(
        result["volume_mm3"]
    )
    packet = run_task(request("observe", document=part))
    hit = run_task(
        request("pick", document=part, packet=packet, triangle=1, weights=[0.3, 0.3, 0.4])
    )
    assert hit["schema"] == "os-mech/pick/1"
    assert run_task(request("recognize", subject=part))["features"]
    assert run_task(request("array_frames", count=2))["value"][1]["origin"] == [0, 0, 0]
    assert run_task(request("resolve_parameters", raw={"status": 2}))["values"] == {"status": 2}


def test_workflow_validation_and_replay():
    flow = read("agent-workflow")
    original = deepcopy(flow)
    out = run_task(flow)
    assert flow == original
    assert out["status"] == "pass" and out["outputs"]["acceptance"] == "pass"
    assert out["outputs"]["wall_mm"] == pytest.approx(1.5)
    assert out["outputs"]["gap_mm"] == pytest.approx(0.2)
    assert out["outputs"]["volume_mm3"] == pytest.approx(pi * 8 * (4.7**2 - 3.2**2))
    assert isolated_task(flow) == out
    # Keep a valid sleeve but violate the independent mandrel clearance.
    flow["steps"][1]["args"]["edits"][0].update(path=["parameters", "bore"], value=3.05)
    failed = run_task(flow)
    assert failed["status"] == "fail" and failed["stopped_at"] == "edit"
    assert failed["outputs"]["edit"]["snapshot"] == failed["outputs"]["base"]
    flow["steps"][1]["on_failure"] = "continue"
    diag = run_task(flow)
    assert diag["status"] == "fail" and diag["stopped_at"] is None
    assert diag["outputs"]["wall_mm"] == pytest.approx(1.8)


def test_projection_preserves_empty_unchecked_and_checked_decisions():
    part = read("plate")
    steps = [
        {"id": "gap", "op": "evaluate", "args": {"document": part, "requirements": read("shaft")}},
        {"id": "blank", "op": "evaluate", "args": {"document": part}},
        {
            "id": "miss",
            "op": "probe",
            "args": {"document": part, "start": [0, 0, -1], "end": [0, 0, 7]},
        },
        {"id": "numbers", "op": "resolve_parameters", "args": {"raw": {"a": 2}}},
    ]
    flow = {"schema": "os-mech/workflow/1", "units": "mm", "steps": steps}
    full = run_task(flow)
    compact = run_task({**flow, "outputs": {"a": {"$from": ["numbers", "values", "a"]}}})
    assert compact["outputs"] == {"a": 2} and compact["stopped_at"] is None
    assert compact["steps"] == full["steps"]
    assert [(s["status"], s["result_status"]) for s in compact["steps"]] == [
        ("pass", "pass"),
        ("ok", "not_run"),
        ("ok", "empty"),
        ("ok", None),
    ]
    for s in compact["steps"]:
        assert s["result_schema"] == full["outputs"][s["id"]]["schema"]


def test_bounded_workflow_errors_do_not_invoke_unknown_functions(monkeypatch):
    from os_mech import tasks

    job = read("agent-workflow")
    job["steps"][0]["args"]["document"] = {"$from": ["edit", "document"]}
    outcome = run_task(job)
    assert outcome["status"] == "error" and outcome["stopped_at"] == "base"
    assert outcome["steps"][0]["error"]["code"] == "unknown_path"
    job["steps"][2]["op"] = "__import__"
    with pytest.raises(ModelError):
        run_task(job)
    job = read("agent-workflow")
    job["steps"][0]["id"] = "inputs"
    with pytest.raises(ModelError):
        run_task(job)
    monkeypatch.setattr(tasks, "MAX_BYTES", 10)
    with pytest.raises(ModelError, match="budget"):
        run_task(read("agent-workflow"))


@pytest.mark.parametrize(
    "item",
    [
        request("evaluate", file="p.json"),
        request("inspect"),
        request("bad"),
        request("__dict__"),
        request("audit", subject=None),
        request("resolve_parameters", raw={"x": float("nan")}),
        {**request("array_frames", count=1), "file": "out.json"},
        {"schema": "os-mech/workflow/1", "units": "mm", "steps": []},
    ],
)
def test_unroutable(item):
    with pytest.raises(ModelError):
        run_task(item)


def test_isolated_errors_limits_and_next_job():
    job = request("helix_point", radius=2, pitch=3, turn=4)
    with pytest.raises(WorkerError) as e:
        isolated_task(job, max_output_bytes=20)
    assert e.value.code == "worker_output_limit"
    with pytest.raises(WorkerError) as e:
        isolated_task(job, timeout_s=1e-9)
    assert e.value.code == "worker_timeout"
    with pytest.raises(ModelError):
        isolated_task(job, timeout_s=-1)
    with pytest.raises(ModelError):
        isolated_task(request("not_a_task"))
    assert isolated_task(job)["value"] == pytest.approx([2, 0, 12])


def test_cli_import_compile_run_audit_and_never_overwrite(tmp_path, capsys):
    def call(*args, code=0):
        assert cli.main([str(v) for v in args]) == code
        return json.loads(capsys.readouterr().out)

    shape = tmp_path / "record.step"
    shape.write_bytes(build(read("plate")).step_bytes())
    path = tmp_path / "model.json"
    result = call("import", shape, "--out", path)
    assert result["source"]["format"] == "step"
    assert result["document_schema"] == "os-mech/design/1"
    contents = path.read_bytes()
    assert call("audit", path)["status"] == "pass"
    assert call("import", shape, "--out", path, code=2)["status"] == "error"
    assert path.read_bytes() == contents
    job = tmp_path / "project.json"
    plate = read("plate")
    plate["parameters"]["bore"] = {"$": "shared"}
    job.write_text(
        json.dumps(
            dict(schema="os-mech/project/1", units="mm", parameters={"shared": 11}, model=plate)
        )
    )
    output = tmp_path / "compiled.json"
    compiled = call("compile", job, "--out", output, "--set", "shared=11.5")
    assert compiled["context"]["parameters"] == {"shared": 11.5}
    run = call("run", output, "--step", tmp_path / "output.step")
    assert run["design_id"] == call("run", job, "--set", "shared=11.5")["design_id"]
    assert call("explain", job)["adjustable"] == ["shared"]
    assert call("describe", "audit")["required"] == ["subject"]
    assert call("guide", "exchange")["text"].startswith("#")
    saved = tmp_path / "workflow.json"
    result = call("task", EXAMPLES / "agent-workflow.json", "--out", saved)
    assert result["status"] == "pass" and json.loads(saved.read_text())["status"] == "pass"
    assert (
        call("task", EXAMPLES / "agent-workflow.json", "--in-process", "--timeout-s", "1", code=2)[
            "status"
        ]
        == "error"
    )
    error = call("task", EXAMPLES / "agent-workflow.json", "--max-output-bytes", "20", code=3)
    assert error["error"]["code"] == "worker_output_limit"
