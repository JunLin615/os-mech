"""Evaluate independent parameter candidates against one fixed set of checks."""

from collections import Counter
from contextlib import nullcontext

from . import engine, model
from .cache import FeatureCache
from .errors import KernelError
from .isolation import IsolatedWorker, WorkerError

_ORDER = ("error", "fail", "unknown", "pass", "not_run")


def _candidates(document: dict) -> list[dict]:
    """Validate the shared envelope before executing any candidate."""
    doc = model._document(document, "", "os-mech/batch/1", ("candidates",))
    seen, rows = set(), []
    for i, value in enumerate(model._array(doc["candidates"], "candidates")):
        path = f"candidates[{i}]"
        row = model._object(value, path)
        model._fields(row, path, ("id", "overrides"))
        seen.add(model._new_id(row, path, seen))
        # Only scalar overrides are legal. Avoid descending into a malformed
        # value here, so it can be rejected without losing the rest of the batch.
        values = row["overrides"]
        rows.append({**row, "overrides": values.copy() if type(values) is dict else values})
    return rows


def _attempt(evaluator, design: dict, criteria: dict | None, row: dict, index: int) -> dict:
    try:
        overrides = model._object(row["overrides"], "overrides")
        overrides = {
            key: model._literal(value, f"overrides.{key}") for key, value in overrides.items()
        }
        report, stats = evaluator.evaluate(design, requirements=criteria, overrides=overrides)
        return {"id": row["id"], "status": report["status"], "report": report, "cache": stats}
    except model.ModelError as exc:
        path = exc.path
        if path == "overrides" or path.startswith("overrides."):
            path = f"candidates[{index}].{path}"
        error = {"code": exc.code, "path": path, "message": str(exc)}
        return {"id": row["id"], "status": "error", "error": error}
    except KernelError as exc:
        error = {"code": exc.code, "feature": exc.feature, "message": str(exc)}
    except WorkerError as exc:
        error = {"code": exc.code, "message": str(exc)}
    except ImportError as exc:
        error = {"code": "backend_import", "message": str(exc)}
    return {"id": row["id"], "status": "unknown", "error": error}


def evaluate_batch(
    design: dict,
    batch: dict,
    *,
    requirements: dict | None = None,
    isolated: bool = True,
    max_features: int = 256,
    timeout_s: float | None = None,
    max_output_bytes: int | None = None,
) -> dict:
    """Run an ordered batch, retaining one report or diagnostic for every candidate.

    The default evaluator is a fresh serial worker for the duration of this call.
    Set max_features=0 for independent cold builds. In-process operation is for
    trusted designs and cannot enforce a per-request deadline or transport limit.
    """
    if type(isolated) is not bool:
        raise model.ModelError("invalid_type", "isolated", "Expected a Boolean")
    max_features = model._scalar(max_features, "max_features")
    rows = _candidates(batch)
    base = model.resolve(design)
    requirements_id = None
    if requirements is not None:
        requirements_id = engine._identity(model.resolve_requirements(requirements))
    design = model.normalize_numbers(design)
    criteria = model.normalize_numbers(requirements, "requirements")
    if isolated:
        budget = {
            "timeout_s": 30.0 if timeout_s is None else model._scalar(timeout_s, "timeout_s"),
            "max_output_bytes": 8388608
            if max_output_bytes is None
            else model._scalar(max_output_bytes, "max_output_bytes"),
        }
        context = IsolatedWorker(max_features=max_features, **budget)
    else:
        if timeout_s is not None or max_output_bytes is not None:
            raise model.ModelError("invalid_budget", "isolated", "Worker limits require isolation")
        budget = {}
        context = nullcontext(FeatureCache(max_features=max_features))
    with context as evaluator:
        results = [_attempt(evaluator, design, criteria, row, i) for i, row in enumerate(rows)]
    counts = Counter(item["status"] for item in results)
    return {
        "schema": "os-mech/batch-report/1",
        "units": "mm",
        "versions": engine._versions(),
        "base_design_id": engine._identity(base),
        "requirements_id": requirements_id,
        "execution": {"isolated": isolated, "max_features": max_features, **budget},
        "status": next(s for s in _ORDER if counts[s]),
        "counts": {s: counts[s] for s in _ORDER},
        "results": results,
    }
