"""Discrete pass runs and optional rigid, single-coordinate motion bounds."""

from __future__ import annotations

import math
from collections import defaultdict
from itertools import groupby, pairwise

from . import model, motion
from .errors import KernelError
from .variation import _status


def failure(exc):
    if isinstance(exc, model.ModelError):
        return {
            "status": "error",
            "error": {"code": exc.code, "path": exc.path, "message": str(exc)},
        }
    return {"status": "unknown", "error": motion._error(exc)}


def runs(rows, state="status"):
    """Preserve scan direction. Never bracket across an unresolved coordinate."""
    found = []
    transitions = []
    for a, b in pairwise(rows):
        if a[state] != b[state]:
            transitions.append(
                {
                    "from": a[state],
                    "to": b[state],
                    "start": a["value"],
                    "end": b["value"],
                    "before": a["id"],
                    "after": b["id"],
                }
            )
    for passes, entries in groupby(enumerate(rows), lambda it: it[1][state] == "pass"):
        if passes:
            points = list(entries)
            i, first = points[0]
            j, last = points[-1]
            found.append(
                {
                    "first": i,
                    "last": j,
                    "start": first["value"],
                    "end": last["value"],
                    "span": abs(last["value"] - first["value"]),
                    "count": j - i + 1,
                    "first_id": first["id"],
                    "last_id": last["id"],
                }
            )
    return {
        "runs": found,
        "transitions": transitions,
        "first_loss": next(
            (t for t in transitions if t["from"] == "pass" and t["to"] == "fail"), None
        ),
        "first_recovery": next(
            (t for t in transitions if t["from"] == "fail" and t["to"] == "pass"), None
        ),
    }


def _coverage(checks, start, end):
    """Intersect the bounded subsets of all pairs in their common path coordinate."""
    events = defaultdict(int, {0.0: 0, 1.0: 0})
    for check in checks:
        for item in check["intervals"]:
            if item["status"] == "bounded":
                events[item["t0"]] += 1
                events[item["t1"]] -= 1
    active = 0
    spans = []
    for a, b in pairwise(sorted(events)):
        active += events[a]
        bounded = active == len(checks)
        if spans and spans[-1]["bounded"] == bounded:
            spans[-1]["t1"] = b
        else:
            spans.append({"t0": a, "t1": b, "bounded": bounded})
    for span in spans:
        lo = motion._coordinate(start, end, span["t0"])
        hi = motion._coordinate(start, end, span["t1"])
        span.update(start=lo, end=hi, span=abs(hi - lo))
    return spans


def _validate(scene, requirements, plan, run, pose):
    joint = plan.response["name"]
    trajectory = {
        **plan.validation,
        "kind": "path",
        "start": {joint: run["start"]},
        "end": {joint: run["end"]},
    }
    policy = {**requirements, "checks": [{**pair, **trajectory} for pair in requirements["checks"]]}
    try:
        report = scene.report(policy, positions=pose)
    except (model.ModelError, KernelError) as exc:
        return {**failure(exc), "coverage": "unmeasured", "intervals": [], "requirements": policy}
    checks = report["checks"]
    spans = _coverage(checks, run["start"], run["end"])
    complete = all(s["bounded"] for s in spans)
    tightest = None
    if complete:
        tightest = min(
            (
                {
                    "check": check["id"],
                    "t0": span["t0"],
                    "t1": span["t1"],
                    "lower_bound_mm": span["lower_bound_mm"],
                    "margin_lower_bound_mm": span["lower_bound_mm"] - check["minimum_mm"],
                }
                for check in checks
                for span in check["intervals"]
            ),
            key=lambda item: item["margin_lower_bound_mm"],
        )
    witness = min(
        (r for r in checks if "witness" in r), key=lambda r: r["witness"]["t"], default=None
    )
    return {
        "status": report["status"],
        "coverage": "complete" if complete else "partial",
        "tightest_bound": tightest,
        "intervals": spans,
        "first_failure": {"check": witness["id"], **witness["witness"]} if witness else None,
        "requirements": policy,
        "report": report,
    }


def response_result(samples, plan, scene, requirements):
    states = {s["status"] for s in samples}
    # A blocked trial excludes this coordinate only. Never hide missing evidence.
    sampled = next(s for s in ("error", "unknown", "pass", "fail") if s in states)
    result = {"status": sampled, "sampled_status": sampled}
    if plan.response is None:
        return result
    result.update(runs(samples))
    observed = max((run["span"] for run in result["runs"]), default=None)
    result["widest_sampled_run"] = observed
    validated = []
    bounds = []
    measured = set()
    for run in result["runs"]:
        if run["count"] == 1:
            run["coverage"] = "point_only"
        elif plan.validation is None:
            run["coverage"] = "samples_only"
        else:
            start = samples[run["first"]]
            proof = _validate(scene, requirements, plan, run, start["positions"])
            run.update(coverage=proof["coverage"], motion=proof)
            validated.append(proof["status"])
            if proof["intervals"]:
                measured.update(range(run["first"], run["last"]))
            bounds.extend(
                {**row, "first_id": run["first_id"], "last_id": run["last_id"]}
                for row in proof["intervals"]
                if row["bounded"]
            )
    result["unmeasured_intervals"] = [
        {"start": a["value"], "end": b["value"]}
        for i, (a, b) in enumerate(pairwise(samples))
        if i not in measured
    ]
    if plan.validation:
        result["motion_status"] = _status(validated)
        result["status"] = _status([sampled, result["motion_status"]])
    best = max(bounds, key=lambda row: row["span"], default=None)
    result["widest_bounded_span"] = best["span"] if best else None
    if plan.maximum is not None:
        # Bounding a clear subinterval establishes a lower bound on available play.
        # Leave differences at coordinate rounding scale unresolved.
        excess = False
        if best:
            noise = sum(math.ulp(best[k]) for k in ("start", "end", "span"))
            excess = best["span"] - plan.maximum > noise
        limit = {
            "maximum": plan.maximum,
            "status": "fail" if excess else "unknown",
            "reason": "bounded_excess" if excess else "no_upper_bound",
            "bounded_interval": best,
            "margin_to_lower_bound": plan.maximum - best["span"] if best else None,
        }
        result["span_limit"] = limit
        result["status"] = _status([result["status"], limit["status"]])
    return result
