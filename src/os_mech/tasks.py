"""Named, discoverable, data-only operations and replayable multi-step jobs."""

from __future__ import annotations

import inspect
import json
from copy import deepcopy
from pathlib import Path

from . import engine, model
from ._structural import lookup
from .assembly import Assembly
from .documentation import guide_links
from .errors import KernelError
from .project import instantiate

TASK = "os-mech/task/1"
WORKFLOW = "os-mech/workflow/1"
MAX_STEPS = 128
MAX_BYTES = 64 * 1024 * 1024


def _inspect(document, *, overrides=None, instance=None):
    """Describe exact bounds, faces and datums of one part in its local frame."""
    obj = instantiate(document, overrides=overrides)
    if isinstance(obj, Assembly):
        if instance is None:
            raise model.ModelError("missing_field", "instance", "Specify an occurrence")
        return obj._parts[obj._instance(instance)["part"]].inspect()
    if instance is not None:
        raise model.ModelError("unknown_instance", "instance", "A part has no occurrences")
    return obj.inspect()


def _part(document, overrides):
    obj = instantiate(document, overrides=overrides)
    if not isinstance(obj, engine.Part):
        raise model.ModelError("invalid_target", "document", "Expected one part")
    return obj


def _section(document, frame, *, overrides=None, deflection_mm=0.02):
    """Cut a part in a specified right-handed plane."""
    from .sections import section

    return section(_part(document, overrides), frame, deflection_mm=deflection_mm)


def _probe(document, start, end, *, overrides=None):
    """Return material intervals on a segment."""
    from .sections import material_intervals

    return material_intervals(_part(document, overrides), start, end)


def _axial_profile(document, *, overrides=None, radius_mm=None):
    """Compare a central local Z measurement with independent off-axis sphere or plane fits."""
    from .axial import axial_profile

    return axial_profile(_part(document, overrides), radius_mm=radius_mm)


def _observe(document, *, overrides=None, positions=None, deflection_mm=0.05, angle_deg=15.0):
    """Produce a renderer-independent mesh packet for a single pose."""
    from .observation import observe

    return observe(
        instantiate(document, overrides=overrides),
        positions=positions,
        deflection_mm=deflection_mm,
        angle_deg=angle_deg,
    )


def _pick(document, packet, *, triangle, weights, instance=None, overrides=None, positions=None):
    """Reproject a barycentric observation hit onto its source face."""
    from .observation import pick

    return pick(
        instantiate(document, overrides=overrides),
        packet,
        triangle=triangle,
        weights=weights,
        instance=instance,
        positions=positions,
    )


def _resolve_parameters(raw, *, overrides=None):
    """Resolve a finite input graph and optional numeric overrides."""
    from .parameters import resolve_parameters

    return resolve_parameters(raw, overrides)


def _operations():
    """Fixed Python callables. Input data may select only a row in this table."""
    from . import (
        analyze_intervals,
        array_frames,
        audit,
        body_assembly,
        catalog,
        change_impact,
        check_contacts,
        check_gauges,
        check_group_motion,
        check_paths,
        check_service,
        check_tool,
        compare_cad,
        compile_project,
        curve_point,
        diagnose,
        edit_bore,
        evaluate,
        evaluate_series,
        explain,
        flat_pattern,
        helix_point,
        merge_designs,
        operating_envelope,
        optimize,
        plan_assembly,
        probe_segments,
        propose,
        recognize,
        repair,
        resolve_reference,
        robustness,
        rollback,
        run_stations,
        sensitivity,
        solve_linkage,
        solve_sketch,
        surface_point,
        tolerance_report,
        trace_linkage,
        workspace,
    )

    grouped = {
        "project": [compile_project, evaluate, explain],
        "session": [evaluate_series],
        "parameters": [_resolve_parameters],
        "audit": [audit, check_tool, plan_assembly],
        "group-motion": [check_group_motion],
        "contacts": [check_contacts],
        "intervals": [analyze_intervals],
        "service": [check_service],
        "stations": [run_stations],
        "gauges": [check_gauges],
        "probes": [check_paths, probe_segments],
        "workspace": [workspace, propose, merge_designs, rollback, change_impact],
        "references": [catalog, resolve_reference],
        "exchange": [recognize, edit_bore, compare_cad],
        "solids": [body_assembly, array_frames],
        "advanced": [curve_point, surface_point, helix_point, flat_pattern],
        "sketch": [solve_sketch],
        "linkage": [solve_linkage, trace_linkage],
        "tolerances": [tolerance_report, robustness],
        "operating-envelope": [operating_envelope],
        "repair": [diagnose, sensitivity, repair, optimize],
        "sections": [_probe, _section],
        "axial-profile": [_axial_profile],
        "observation": [_observe, _pick],
        "interfaces": [_inspect],
    }
    return {
        func.__name__.lstrip("_"): (func, guide)
        for guide, funcs in grouped.items()
        for func in funcs
    }


def task_index():
    """Summarize available task arguments without importing the native backend."""
    index = {}
    for name, (fn, topic) in _operations().items():
        params = inspect.signature(fn).parameters
        index[name] = {
            "guide": topic,
            "required": [k for k, p in params.items() if p.default is inspect.Parameter.empty],
            "optional": {
                k: p.default for k, p in params.items() if p.default is not inspect.Parameter.empty
            },
        }
    return index


def _operation(op):
    name = model._name(op, "op")
    entry = _operations().get(name)
    if entry is None:
        raise model.ModelError("unknown_operation", "op", "See capabilities.tasks.operations")
    return entry


def describe_task(op):
    """Report the input contract and a request skeleton."""
    if model._name(op, "op") in model.OPERATIONS:
        from .recipes import describe_feature

        return describe_feature(op)
    fn, topic = _operation(op)
    info = task_index()[op]
    return {
        "schema": "os-mech/task-description/1",
        "units": "mm",
        "op": op,
        **info,
        "summary": (inspect.getdoc(fn) or op).splitlines()[0],
        "template": {
            "schema": TASK,
            "units": "mm",
            "op": op,
            "args": dict.fromkeys(info["required"]),
        },
        "guide_command": "os-mech guide " + topic,
        "example_command": "os-mech example " + op,
    }


_GUIDES = (
    "flight",
    "guided-motion",
    "contact-proof",
    "incremental-benchmark",
    "plan.zh-CN",
    "portable",
    "tasks",
    "protocol",
    "numbers",
    "frames",
    "profiles",
    "finishing",
    "kinematics",
    "motion",
    "assembly-step",
    "rules",
    "revisions",
    "batch",
    "cache",
    "isolation",
    "beam-adapter",
    "mesh-client",
)


def guides():
    return sorted({*_GUIDES, *(guide for _, guide in _operations().values())})


def guide(topic):
    """Read one of the bundled guides. Arbitrary paths are forbidden."""
    from .samples import DOCUMENTS

    topics = guides()
    if model._name(topic, "topic") not in topics:
        raise model.ModelError("unknown_guide", "topic", "See capabilities.tasks.guides")
    directory = Path(__file__).resolve().parent
    folder = directory / "_guides"
    if not folder.is_dir() and directory.parent.name == "src":
        folder = directory.parents[1] / "docs"
    path = folder / (topic + ".md")
    text = path.read_text(encoding="utf-8")
    return {
        "schema": "os-mech/guide/1",
        "topic": topic,
        "format": "markdown",
        "text": text,
        "links": guide_links(text, topics=topics, examples={doc: doc for doc in DOCUMENTS}),
    }


def verdict(value):
    """Normalize task outcomes only for control flow. Raw domain statuses are preserved."""
    status = value.get("status") if isinstance(value, dict) else None
    if status is None or status in ("ok", "not_run", "empty", "matched"):
        return "ok"
    if value.get("schema") == "os-mech/cad-comparison/1" and status in ("changed", "unchanged"):
        return "ok"
    if value.get("schema") in ("os-mech/path-report/1", "os-mech/probe-report/1"):
        if status == "blocked":
            return "fail"
        if status == "clear":
            return "pass"
    if status == "deleted":
        return "fail"
    return status if status in ("pass", "fail", "unknown", "error") else "unknown"


def _invoke(op, args):
    fn, _ = _operation(op)
    args = model._object(args, "args")
    try:
        inspect.signature(fn).bind(**args)
    except TypeError as exc:
        raise model.ModelError("invalid_arguments", "args", str(exc)) from exc
    result = fn(**args)
    if not isinstance(result, dict):
        result = {"schema": "os-mech/result/1", "units": "mm", "value": result}
    if op == "resolve_parameters":
        result = {"schema": "os-mech/parameters/1", "units": "mm", "values": result}
    return result


def _encoded(obj):
    try:
        return json.dumps(obj, allow_nan=False, separators=(",", ":"))
    except (TypeError, ValueError, RecursionError) as exc:
        raise model.ModelError("invalid_json", "task", "Expected bounded JSON data") from exc


def _bind(value, namespace, budget, depth=0):
    if depth > 128:
        raise model.ModelError("nested_document", "args", "Reference expansion too deep")
    if type(value) is dict:
        if set(value) == {"$from"}:
            path = model._array(value["$from"], "$from")
            obj = lookup(namespace, path, "$from")
            budget[0] -= len(_encoded(obj))
            if budget[0] < 0:
                raise model.ModelError(
                    "workflow_limit", "$from", "Reference expansion exceeded budget"
                )
            return deepcopy(obj)
        return {k: _bind(v, namespace, budget, depth + 1) for k, v in value.items()}
    if type(value) in (list, tuple):
        return [_bind(x, namespace, budget, depth + 1) for x in value]
    return value


def _workflow(request):
    doc = model._document(request, "", WORKFLOW, ("steps",), ("inputs", "outputs"))
    steps = model._array(doc["steps"], "steps")
    if len(steps) > MAX_STEPS:
        raise model.ModelError("workflow_limit", "steps", "Too many steps")
    namespace = {"inputs": model._object(doc.get("inputs", {}), "inputs")}
    names = set(namespace)
    for i, raw in enumerate(steps):
        path = f"steps[{i}]"
        step = model._object(raw, path)
        model._fields(step, path, ("id", "op", "args"), ("on_failure",))
        names.add(model._new_id(step, path, names))
        _operation(step["op"])
        model._object(step["args"], path + ".args")
        if step.get("on_failure", "stop") not in ("continue", "stop"):
            raise model.ModelError(
                "invalid_option", path + ".on_failure", "Choose stop or continue"
            )
    if "outputs" in doc:
        model._object(doc["outputs"], "outputs")
    rows = []
    states = set()
    budget = [MAX_BYTES - len(_encoded(request))]
    if budget[0] < 0:
        raise model.ModelError("workflow_limit", "inputs", "Workflow exceeds its data budget")
    stopped = None
    for step in steps:
        key = step["id"]
        try:
            args = _bind(step["args"], namespace, budget)
            result = _invoke(step["op"], args)
            budget[0] -= len(_encoded(result))
            if budget[0] < 0:
                raise model.ModelError("workflow_limit", key, "Intermediate data exceeds budget")
        except model.ModelError as exc:
            result = {
                "status": "error",
                "error": {"code": exc.code, "message": str(exc), "path": exc.path},
            }
        except KernelError as exc:
            result = {
                "status": "unknown",
                "error": {"code": exc.code, "message": str(exc), "feature": exc.feature},
            }
        namespace[key] = result
        status = verdict(result)
        states.add(status)
        rows.append(
            {
                "id": key,
                "op": step["op"],
                "status": status,
                "result_status": result.get("status"),
                "result_schema": result.get("schema"),
                "result_id": engine._identity(result),
                **({"error": result["error"]} if "error" in result else {}),
            }
        )
        if status not in ("ok", "pass") and (
            status == "error" or step.get("on_failure") != "continue" or "error" in result
        ):
            stopped = key
            break
    if "outputs" in doc and not stopped:
        outputs = _bind(doc["outputs"], namespace, budget)
    else:
        outputs = {k: v for k, v in namespace.items() if k != "inputs"}
    return {
        "schema": "os-mech/workflow-report/1",
        "units": "mm",
        "request_id": engine._identity(request),
        "status": next(x for x in ("error", "fail", "unknown", "pass", "ok") if x in states),
        "stopped_at": stopped,
        "steps": rows,
        "outputs": outputs,
    }


def run_task(request: dict) -> dict:
    """Execute one JSON task or a bounded, acyclic workflow in this process."""
    request = model.normalize_numbers(request)
    if model._object(request, "request").get("schema") == WORKFLOW:
        return _workflow(request)
    doc = model._document(request, "", TASK, ("op", "args"))
    return _invoke(doc["op"], doc["args"])


def isolated_task(request: dict, *, timeout_s=120.0, max_output_bytes=67108864):
    """Execute one task with a process deadline and bounded response pipe."""
    import subprocess
    import sys
    import time

    from .isolation import WorkerError, _exchange, _stop

    seconds = model._literal(timeout_s, "timeout_s")
    if not 0 < seconds <= 86400:
        raise model.ModelError(
            "invalid_timeout", "timeout_s", "Expected at most one day and positive"
        )
    max_output_bytes = model._scalar(max_output_bytes, "max_output_bytes")
    if type(max_output_bytes) is not int or not 1 <= max_output_bytes <= 2**30:
        raise model.ModelError(
            "invalid_limit", "max_output_bytes", "Expected 1 to 1073741824 bytes"
        )
    request = model.normalize_numbers(request)
    encoded = (_encoded(request) + "\n").encode("ascii")
    token = engine._identity(request)
    deadline = time.monotonic() + seconds
    try:
        process = subprocess.Popen(
            [sys.executable, "-I", "-B", "-m", "os_mech._task_worker"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
    except OSError as exc:
        raise WorkerError("worker_start", "Could not start task process") from exc
    try:
        line = _exchange(process, encoded, deadline, max_output_bytes)
    finally:
        _stop(process)
    try:
        data = model.loads(line.decode("ascii"))
        model.normalize_numbers(data)
    except (UnicodeError, RecursionError, model.ModelError) as exc:
        raise WorkerError("worker_protocol", "Malformed task reply") from exc
    if type(data) is not dict or data.get("request_id") != token:
        raise WorkerError("worker_protocol", "Mismatched task ID")
    if set(data) == {"request_id", "result"} and type(data["result"]) is dict:
        return data["result"]
    error = data.get("error")
    if type(error) is dict and type(error.get("code")) is str and type(error.get("message")) is str:
        if set(error) == {"code", "message", "path"} and type(error["path"]) is str:
            raise model.ModelError(error["code"], error["path"], error["message"])
        if set(error) == {"code", "message", "feature"} and (
            error["feature"] is None or type(error["feature"]) is str
        ):
            raise KernelError(error["code"], error["message"], error["feature"])
    raise WorkerError("worker_protocol", "Invalid task envelope")
