"""Batch evidence must survive failures, isolation and the removal of external clients."""

import json
import subprocess
import sys
from copy import deepcopy
from pathlib import Path

import pytest

from os_mech import (
    FeatureCache,
    IsolatedWorker,
    ModelError,
    build,
    evaluate_batch,
    isolation,
    loads,
)

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def read(name):
    return loads((EXAMPLES / f"{name}.json").read_text(encoding="utf-8"))


def group(*overrides):
    return {
        "schema": "os-mech/batch/1",
        "units": "mm",
        "candidates": [{"id": f"c{i}", "overrides": values} for i, values in enumerate(overrides)],
    }


def without_stats(batch):
    return [{k: v for k, v in row.items() if k != "cache"} for row in batch["results"]]


def test_cold_incremental_worker_and_direct_reports_agree_after_three_kinds_of_failure():
    design, requirements, rows = read("plate"), read("shaft"), read("bores")
    original = deepcopy((design, requirements, rows))
    warm = evaluate_batch(design, rows, requirements=requirements)
    cold = evaluate_batch(design, rows, requirements=requirements, max_features=0)
    direct = evaluate_batch(design, rows, requirements=requirements, isolated=False)
    assert (design, requirements, rows) == original
    assert warm["execution"]["isolated"] and cold["execution"]["isolated"]
    assert warm["status"] == "fail"
    assert warm["counts"] == {"error": 0, "fail": 2, "unknown": 1, "pass": 3, "not_run": 0}
    assert without_stats(warm) == without_stats(cold) == without_stats(direct)
    assert warm["results"] == direct["results"]
    first, tight, hit, empty, retry, wider = warm["results"]
    assert first["report"] == retry["report"] == build(design).report(requirements)
    assert first["report"]["design_id"] == warm["base_design_id"]
    assert tight["report"]["checks"][0]["gap_mm"] == pytest.approx(0.3)
    assert hit["report"]["checks"][0]["interference_mm3"] > 193
    assert empty["error"]["feature"] == "bored" and empty["status"] == "unknown"
    assert retry["cache"]["reused"] == first["cache"]["built"]
    assert wider["cache"]["reused"] == ["blank", "drill1", "drill2", "drill3", "drill4"]
    for item in cold["results"]:
        if "report" in item:
            assert item["report"]["requirements_id"] == warm["requirements_id"]
            assert item["cache"]["reused"] == [] and item["cache"]["entries"] == 0
    first["report"]["checks"].clear()
    assert len(retry["report"]["checks"]) == 1


def test_shell_rule_pack_rollback_and_cache_invalidation():
    doc = read("housing")
    candidates = group({}, {"wall": 3}, {"wall": 4}, {"wall": 1.7}, {"wall": 3})
    pack = read("rules/prototype")
    cold = evaluate_batch(doc, candidates, requirements=pack, isolated=False, max_features=0)
    warm = evaluate_batch(doc, candidates, requirements=pack)
    assert without_stats(warm) == without_stats(cold)
    a, b, c, d, e = warm["results"]
    assert a["status"] == b["status"] == e["status"] == "pass"
    assert b["cache"]["built"] == ["cavity"]
    assert c["error"]["code"] == "shell_thickness"
    assert d["report"]["checks"][0]["reason"] == "wall_too_thin"
    assert d["cache"]["entries"] == b["cache"]["entries"]
    assert e["report"] == b["report"] and not e["cache"]["built"]


@pytest.mark.parametrize("isolated", [False, True])
def test_errors_in_one_candidate_are_explicit_and_do_not_rewrite_defaults(isolated):
    candidates = group(
        {"bore": 12}, None, {"bore": False}, {"missing": 2}, {"bore": -1}, {}, {"bore": 12}
    )
    result = evaluate_batch(read("plate"), candidates, isolated=isolated)
    assert result["status"] == "error" and result["counts"]["error"] == 4
    assert result["requirements_id"] is None
    a, b, c, d, e, f, g = result["results"]
    assert b["error"]["path"] == "candidates[1].overrides"
    assert c["error"]["path"] == "candidates[2].overrides.bore"
    assert d["error"]["code"] == "unknown_parameter"
    assert e["error"]["path"] == "features[1].radius"
    assert f["report"]["parameters"] == {"bore": 11}
    assert a["status"] == g["status"] == "not_run"
    assert a["report"] == g["report"] and len(g["cache"]["reused"]) == 11
    json.dumps(result, allow_nan=False)


@pytest.mark.parametrize(
    "extra",
    [
        {"id": "c0", "overrides": {}},
        {"id": "new", "overrides": {}, "requirements": {}},
        {"id": "new", "overrides": {}, "design": {}},
        {"id": "new"},
    ],
)
def test_shared_envelope_is_checked_before_early_work(monkeypatch, extra):
    def forbidden(*args, **kwargs):
        pytest.fail("started work before validation")

    monkeypatch.setattr(IsolatedWorker, "evaluate", forbidden)
    monkeypatch.setattr(FeatureCache, "evaluate", forbidden)
    rows = group({})
    rows["candidates"].append(extra)
    with pytest.raises(ModelError) as bad:
        evaluate_batch(read("plate"), rows)
    assert bad.value.path.startswith("candidates[1]")
    with pytest.raises(ModelError):
        evaluate_batch(read("plate"), group({}), requirements={"checks": []})


@pytest.mark.parametrize(
    "options",
    [
        {"isolated": 1},
        {"isolated": False, "timeout_s": 0.2},
        {"isolated": False, "max_output_bytes": 80},
        {"max_features": -1},
        {"timeout_s": 0},
        {"max_features": True},
    ],
)
def test_invalid_limits_cannot_silently_disable_protections(options):
    with pytest.raises(ModelError):
        evaluate_batch(read("plate"), group({}), **options)


@pytest.mark.parametrize(
    ("failure", "code"),
    [
        ("import sys; sys.exit(9)", "worker_crash"),
        ("import time; time.sleep(30)", "worker_timeout"),
        ("print('bad reply')", "worker_protocol"),
        ("print('X'*50000)", "worker_output_limit"),
    ],
)
def test_one_real_worker_failure_preserves_later_candidates(monkeypatch, failure, code):
    real = isolation._spawn
    children = []

    def flaky(limit):
        if children:
            child = real(limit)
        else:
            child = subprocess.Popen(
                [sys.executable, "-I", "-c", failure],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
        children.append(child)
        return child

    monkeypatch.setattr(isolation, "_spawn", flaky)
    # Give a fresh native import more time than a deliberately stalled first worker.
    original = isolation._exchange

    def exchange(process, payload, deadline, limit):
        import time

        if code == "worker_timeout" and process is children[0]:
            deadline = time.monotonic() + 0.2
        return original(process, payload, deadline, limit)

    monkeypatch.setattr(isolation, "_exchange", exchange)
    result = evaluate_batch(
        read("plate"), group({}, {}), requirements=read("shaft"), max_output_bytes=4096
    )
    first, second = result["results"]
    assert result["status"] == "unknown" and first["error"]["code"] == code
    assert second["status"] == "pass" and second["cache"]["reused"] == []
    assert len(children) == 2 and all(p.returncode is not None for p in children)


def test_engine_runs_in_isolation_without_observation_or_optics_code():
    code = """
import sys, json
class ExcludeClients:
    def find_spec(self, fullname, path, target=None):
        if fullname in ('os_mech.observation','os_mech._mesh','os_optics','os_optics_kit','vtk'):
            raise ImportError(fullname)
sys.meta_path.insert(0,ExcludeClients())
import os_mech
assert 'OCP' not in sys.modules
plate, shaft, candidates = json.load(sys.stdin)
batch = os_mech.evaluate_batch(plate,candidates,requirements=shaft,isolated=False)
assert batch['results'][0]['status']=='pass'
assert os_mech.build(plate).step_bytes().startswith(b'ISO-10303-21')
print('ok')
"""
    data = json.dumps([read("plate"), read("shaft"), group({})])
    proc = subprocess.run(
        [sys.executable, "-I", "-c", code], input=data, text=True, capture_output=True
    )
    assert proc.returncode == 0 and proc.stdout.strip() == "ok", proc.stderr


@pytest.mark.parametrize("isolated", [True, False])
def test_nested_invalid_value_does_not_exhaust_recursion_before_independent_rows(isolated):
    value = loads("[" * 510 + "0" + "]" * 510)
    rows = group({}, {"bore": value}, {})
    batch = evaluate_batch(read("plate"), rows, requirements=read("shaft"), isolated=isolated)
    first, bad, last = batch["results"]
    assert first["report"] == last["report"]
    assert bad["status"] == "error" and bad["error"]["code"] == "invalid_number"
    assert bad["error"]["path"] == "candidates[1].overrides.bore"
    assert last["cache"]["built"] == []


@pytest.mark.parametrize("isolated", [True, False])
def test_unpaired_python_code_units_cannot_alias_a_unicode_name_in_transit(isolated):
    design = read("plate")
    design["parameters"] = {"🔩": 11}
    design["features"][1]["radius"] = "$🔩"
    rows = group({"\ud83d\udd29": 10}, {"🔩": 11})
    batch = evaluate_batch(design, rows, requirements=read("shaft"), isolated=isolated)
    bad, good = batch["results"]
    assert bad["status"] == "error" and bad["error"]["code"] == "invalid_text"
    assert good["status"] == "pass"


@pytest.mark.parametrize(
    ("design", "criteria", "changes", "reason"),
    [
        ("plate", "shaft", {"bore": 10}, "clear"),
        ("plate", "shaft", {"bore": 10.8}, "clear"),
        ("housing", "rules/production", {}, "wall_within_limits"),
        ("bracket", "mount", {"shift": 3}, "interface_preserved"),
    ],
)
def test_parent_rejects_a_worker_pass_that_contradicts_measurements(
    design, criteria, changes, reason
):
    doc, rules = read(design), read(criteria)
    request = {"id": 1, "design": doc, "requirements": rules, "overrides": changes}
    report, stats = FeatureCache().evaluate(doc, requirements=rules, overrides=changes)
    assert report["status"] == "fail"

    def decode():
        data = json.dumps({"id": 1, "report": report, "stats": stats}).encode("ascii")
        return isolation._decode(data, request, 256)

    assert decode() == (report, stats)
    report["status"] = "pass"
    for check in report["checks"]:
        check.update(status="pass", reason=reason)
    with pytest.raises(isolation.WorkerError) as bad:
        decode()
    assert bad.value.code == "worker_protocol"


def test_wall_witness_must_agree_with_interval_even_if_limits_pass():
    doc, pack = read("housing"), read("rules/prototype")
    request = {"id": 1, "design": doc, "requirements": pack, "overrides": None}
    report, stats = FeatureCache().evaluate(doc, requirements=pack)
    assert report["status"] == "pass"
    report["checks"][0]["measurement"]["intervals"][0]["entry_mm"] = [3000, 0, 0]
    data = json.dumps({"id": 1, "report": report, "stats": stats}).encode("ascii")
    with pytest.raises(isolation.WorkerError) as bad:
        isolation._decode(data, request, 256)
    assert bad.value.code == "worker_protocol"
