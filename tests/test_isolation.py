"""Exercise real pipes, stalled writes, truncated responses and process replacement."""

import gc
import json
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

from os_mech import KernelError, ModelError, build, engine, isolation, loads, model
from os_mech.isolation import IsolatedWorker, WorkerError

DESIGN = {
    "schema": "os-mech/design/1",
    "units": "mm",
    "features": [{"id": "body", "op": "box", "origin": [0, 0, 0], "size": [1, 1, 1]}],
    "result": "body",
}
REPLY = {
    "id": 1,
    "report": {
        "schema": "os-mech/report/1",
        "design_id": engine._identity(model.resolve(DESIGN)),
        "requirements_id": None,
        "versions": engine._versions(),
        "result": "body",
        "parameters": {},
        "volume_mm3": 1.0,
        "checks": [],
        "status": "not_run",
    },
    "stats": {"built": ["body"], "reused": [], "entries": 1},
}
GOOD = f"""
reply = {REPLY!r}
for line in sys.stdin.buffer:
    request = json.loads(line)
    reply["id"] = request["id"]
    sys.stdout.buffer.write(json.dumps(reply).encode() + b"\\n")
"""
READ = "line = sys.stdin.buffer.readline()\n"


def _workers(monkeypatch, *scripts):
    scripts = iter(scripts)
    processes = []

    def spawn(limit):
        program = "import sys, json, time\n" + next(scripts)
        child = subprocess.Popen(
            [sys.executable, "-I", "-u", "-c", program],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        processes.append(child)
        return child

    monkeypatch.setattr(isolation, "_spawn", spawn)
    return processes


def _closed(process):
    assert process.returncode is not None
    assert process.stdin.closed and process.stdout.closed


@pytest.mark.parametrize(
    ("script", "code"),
    [
        ("sys.exit(3)", "worker_crash"),
        ("sys.stdout.write('{')", "worker_protocol"),
        ("sys.stdout.buffer.write(b'\\xff\\n')", "worker_protocol"),
        ("print('not JSON')", "worker_protocol"),
        ("print('{\"id\":NaN}')", "worker_protocol"),
        ('print(\'{"id":1,"id":1}\')', "worker_protocol"),
        ('print(\'{"id":1,"report":{},"stats":{}}\')', "worker_protocol"),
        ('print(\'{"id":1,"error":{"message":"incomplete"}}\')', "worker_protocol"),
        (f"print(json.dumps({dict(REPLY, id=2)!r}))", "worker_protocol"),
        ("sys.stdout.write('x' * 1000000)", "worker_output_limit"),
    ],
)
def test_failure_reaps_the_process_and_the_next_candidate_can_run(monkeypatch, script, code):
    children = _workers(monkeypatch, READ + script, GOOD)
    with IsolatedWorker(timeout_s=5, max_output_bytes=2048) as worker:
        with pytest.raises(WorkerError) as error:
            worker.evaluate(DESIGN)
        assert error.value.code == code
        _closed(children[0])
        assert worker.evaluate(DESIGN) == (REPLY["report"], REPLY["stats"])
    _closed(children[1])


@pytest.mark.parametrize(
    "script",
    [
        "time.sleep(30)",  # A request larger than the pipe capacity blocks the write.
        READ + "sys.stdout.write('{'); time.sleep(30)",  # Partial response, no newline.
    ],
)
def test_both_pipe_directions_have_deadlines_without_leaked_threads(monkeypatch, script):
    children = _workers(monkeypatch, script, GOOD)
    initial = set(threading.enumerate())
    with IsolatedWorker(timeout_s=1) as worker:
        started = time.monotonic()
        with pytest.raises(WorkerError) as error:
            worker.evaluate({**DESIGN, "padding": "x" * 2_000_000})
        assert error.value.code == "worker_timeout"
        assert time.monotonic() - started < 8
        _closed(children[0])
        assert worker.evaluate(DESIGN)[0] == REPLY["report"]
    _closed(children[1])
    assert not any(isinstance(t, threading.Timer) for t in set(threading.enumerate()) - initial)


def test_exact_output_budget_idle_death_and_idempotent_shutdown(monkeypatch):
    children = _workers(monkeypatch, GOOD, GOOD)
    limit = len(json.dumps(REPLY).encode())
    with IsolatedWorker(max_output_bytes=limit) as worker:
        assert not children
        worker.evaluate(DESIGN)
        children[0].kill()
        children[0].wait(timeout=5)
        worker.evaluate(DESIGN)
        _closed(children[0])
    _closed(children[1])
    worker.close()
    with pytest.raises(WorkerError) as error:
        worker.evaluate(DESIGN)
    assert error.value.code == "worker_closed"


def test_a_stale_second_reply_cannot_be_used_for_another_candidate(monkeypatch):
    script = READ + f"print(json.dumps({REPLY!r}))\n" * 2 + "time.sleep(30)"
    children = _workers(monkeypatch, script, GOOD)
    with IsolatedWorker() as worker:
        assert worker.evaluate(DESIGN)[0] == REPLY["report"]
        with pytest.raises(WorkerError) as invalid:
            worker.evaluate(DESIGN)
        assert invalid.value.code == "worker_protocol"
        _closed(children[0])
        assert worker.evaluate(DESIGN)[0] == REPLY["report"]


def test_a_worker_cannot_silently_omit_requested_checks(monkeypatch):
    children = _workers(monkeypatch, GOOD)
    with IsolatedWorker() as worker, pytest.raises(WorkerError) as invalid:
        worker.evaluate(DESIGN, requirements={"checks": [{"id": "required"}]})
    assert invalid.value.code == "worker_protocol"
    _closed(children[0])


@pytest.mark.parametrize(
    "section,changes",
    [
        ("report", {"design_id": "stale"}),
        ("report", {"parameters": {"offset": 23}}),
        ("report", {"versions": {}}),
        ("stats", {"built": []}),
        ("stats", {"reused": ["body"]}),
    ],
)
def test_reply_is_bound_to_requested_inputs_and_feature_set(monkeypatch, section, changes):
    reply = {**REPLY, section: {**REPLY[section], **changes}}
    children = _workers(monkeypatch, READ + f"print(json.dumps({reply!r}))")
    with IsolatedWorker() as worker, pytest.raises(WorkerError) as invalid:
        worker.evaluate(DESIGN)
    assert invalid.value.code == "worker_protocol"
    _closed(children[0])


def test_incomplete_or_misidentified_check_results_cannot_pass(monkeypatch):
    report = {
        **REPLY["report"],
        "status": "pass",
        "requirements_id": "criteria",
        "checks": [{"id": "clear", "status": "pass"}],
    }
    response = {**REPLY, "report": report}
    for required in (["clear", "missing"], ["different"]):
        children = _workers(monkeypatch, READ + f"print(json.dumps({response!r}))")
        with IsolatedWorker() as worker, pytest.raises(WorkerError) as invalid:
            worker.evaluate(DESIGN, requirements={"checks": [{"id": k} for k in required]})
        assert invalid.value.code == "worker_protocol"
        _closed(children[0])


def test_large_request_to_a_dead_worker_cannot_leave_a_blocked_pipe(monkeypatch):
    children = _workers(monkeypatch, "sys.exit(1)", GOOD)
    with IsolatedWorker(timeout_s=5) as worker:
        with pytest.raises(WorkerError) as error:
            worker.evaluate({**DESIGN, "payload": "x" * 2_000_000})
        assert error.value.code == "worker_crash"
        _closed(children[0])
        assert worker.evaluate(DESIGN)[0] == REPLY["report"]


def test_finalizer_reaps_an_abandoned_idle_worker(monkeypatch):
    children = _workers(monkeypatch, GOOD)
    worker = IsolatedWorker()
    worker.evaluate(DESIGN)
    del worker
    gc.collect()
    _closed(children[0])


def test_startup_failures_are_worker_errors(monkeypatch):
    def unavailable(limit):
        raise OSError("cannot launch")

    monkeypatch.setattr(isolation, "_spawn", unavailable)
    with IsolatedWorker() as worker, pytest.raises(WorkerError) as error:
        worker.evaluate(DESIGN)
    assert error.value.code == "worker_start"


@pytest.mark.parametrize(
    "kwargs",
    [
        {"timeout_s": True},
        {"timeout_s": 0},
        {"timeout_s": float("inf")},
        {"timeout_s": 1e100},
        {"max_output_bytes": False},
        {"max_output_bytes": 0},
        {"max_output_bytes": sys.maxsize},
        {"max_features": -1},
        {"max_features": 1.0},
    ],
)
def test_invalid_budgets_have_paths(kwargs):
    with pytest.raises(ModelError) as invalid:
        IsolatedWorker(**kwargs)
    assert invalid.value.path == next(iter(kwargs))


def test_non_json_values_and_document_paths_never_start_a_worker(monkeypatch):
    children = _workers(monkeypatch)
    cycle = {}
    cycle["self"] = cycle
    with IsolatedWorker() as worker:
        for value in ("file.json", Path("file.json"), {1: "a"}, {"v": {1}}, cycle):
            with pytest.raises(ModelError):
                worker.evaluate(value)
        with pytest.raises(ModelError) as invalid:
            worker.evaluate(DESIGN, overrides={"width": float("nan")})
        assert invalid.value.path == "overrides.width"
        with pytest.raises(ModelError):
            worker.evaluate(DESIGN, requirements="criteria.json")
    assert not children


def test_installed_worker_preserves_cache_and_domain_errors_across_candidates():
    examples = Path(__file__).resolve().parents[1] / "examples"
    plate = loads((examples / "plate.json").read_text(encoding="utf-8"))
    shaft = loads((examples / "shaft.json").read_text(encoding="utf-8"))
    with IsolatedWorker() as worker:
        report, stats = worker.evaluate(plate, requirements=shaft)
        assert report == build(plate).report(shaft)
        assert not stats["reused"]
        with pytest.raises(ModelError) as bad_model:
            worker.evaluate(plate, overrides={"bore": -1})
        assert bad_model.value.path == "features[1].radius"
        assert bad_model.value.code == "invalid_number"
        with pytest.raises(KernelError) as bad_solid:
            worker.evaluate(plate, overrides={"bore": 100})
        assert bad_solid.value.feature == "bored"
        assert bad_solid.value.code == "solid_count"
        rejected, _ = worker.evaluate(plate, overrides={"bore": 10.8}, requirements=shaft)
        assert rejected["status"] == "fail"
        report_again, stats_again = worker.evaluate(plate, requirements=shaft)
        assert report_again == report
        assert stats_again["reused"] == stats["built"]
        assert stats_again["built"] == []
    with IsolatedWorker(max_features=0) as cold:
        assert cold.evaluate(plate, requirements=shaft)[0] == report
        assert cold.evaluate(plate)[1] == {"entries": 0, "built": stats["built"], "reused": []}


def test_installed_worker_preserves_unknown_check_evidence_and_the_successful_cache():
    examples = Path(__file__).resolve().parents[1] / "examples"
    plate = loads((examples / "plate.json").read_text(encoding="utf-8"))
    shaft = loads((examples / "shaft.json").read_text(encoding="utf-8"))
    obstacle = {
        **DESIGN,
        "features": [
            *DESIGN["features"],
            {"id": "void", "op": "cut", "left": "body", "right": "body"},
        ],
        "result": "void",
    }
    bad = {"id": "bad", "kind": "clearance", "against": obstacle, "minimum_mm": 1}
    mixed = {**shaft, "checks": [*shaft["checks"], bad]}
    with IsolatedWorker() as worker:
        _, baseline = worker.evaluate(plate, requirements=shaft)
        for bore, status in [(11, "unknown"), (10.8, "fail")]:
            report, _ = worker.evaluate(plate, requirements=mixed, overrides={"bore": bore})
            assert report["status"] == status
            earlier, unresolved = report["checks"]
            assert earlier["id"] == "shaft"
            assert unresolved["status"] == "unknown"
            assert unresolved["error"]["feature"] == "void"
            assert unresolved["error"]["code"] == "solid_count"
        _, recovery = worker.evaluate(plate, requirements=shaft)
        assert recovery["reused"] == baseline["built"]
