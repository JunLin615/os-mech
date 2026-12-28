"""Reverse a failed physical check into scoped feature and measured input evidence."""

from __future__ import annotations

import math
from itertools import groupby

from . import engine, model
from ._repair_evaluation import Study
from ._repair_search import domain_size, pareto, rank, search
from ._repair_study import MAX_VARIABLES, SCHEMA
from .parameters import resolve_parameters


def _links(graph, name):
    """Separate entry features from features that simply inherit the dependency."""
    links = []
    inherited = set()
    for row in graph["features"]:
        if name not in row["parameters"]:
            continue
        part = row["part"]
        entry = not any((part, ref) in inherited for ref in row["operands"].values())
        inherited.add((part, row["feature"]))
        links.append({"part": part, "feature": row["feature"], "entry": entry})
    placements = [k for k, values in graph["placements"].items() if name in values]
    return links, placements


def _slopes(run, row, name):
    if row["id"] not in run.values:
        return []
    result = []
    shift = row["point"][name] - run.start[name]
    for key, before in run.values[0].items():
        after = run.values[row["id"]].get(key)
        if before is None or after is None:
            continue
        delta = after - before
        slope = delta / shift
        if math.isfinite(delta) and math.isfinite(slope):
            result.append({**key.describe(), "delta": delta, "per_input": slope})
    return result


def _ranges(run, name, rows, optimize):
    """Separate rejected and untested choices. Continuous interiors stay unverified."""
    if not rows:
        return []
    at = {row["point"][name]: row for row in rows}
    allowed = run.variables[name].values
    domain = allowed or sorted({run.start[name], *at})
    result = []
    for passed, group in groupby(domain, key=lambda x: at.get(x, {}).get("status") == "pass"):
        if passed:
            points = list(group)
            best = min((at[x] for x in points), key=lambda row: rank(run, row, optimize))
            result.append(
                {
                    "min": points[0],
                    "max": points[-1],
                    "observations": len(points),
                    "best_candidate": best["id"],
                    "scope": "listed_values" if allowed else "observations_only",
                }
            )
    return sorted(result, key=lambda r: rank(run, run.rows[r["best_candidate"]], optimize))


def _drivers(run, optimize):
    drivers = []
    for name in run.variables or run.graph["adjustable"]:
        rows = [r for r in run.rows if list(r["changes"]) == [name]]
        passing = [r for r in rows if r["status"] == "pass"]
        best = min(rows, key=lambda r: rank(run, r, optimize), default=None)
        features, placements = _links(run.graph, name)
        trials = []
        for r in rows:
            trials.append(
                {
                    "candidate": r["id"],
                    "value": r["point"][name],
                    "status": r["status"],
                    "effects": _slopes(run, r, name),
                    "regressions": [
                        item
                        for item in r.get("check_changes", [])
                        if item["before"] == "pass" and item["after"] in ("fail", "unknown")
                    ],
                    "bounds_change_mm": r.get("cost", {}).get("bounds_change_mm"),
                }
            )
        drivers.append(
            {
                "name": name,
                "value": run.parameters[name],
                "features": features,
                "placements": placements,
                "trials": trials,
                "passing_values": sorted(row["point"][name] for row in passing),
                "passing_ranges": _ranges(run, name, rows, optimize),
                "best_candidate": best["id"] if passing else None,
                "best_observed": best["id"] if best else None,
            }
        )

    def priority(driver):
        index = driver["best_observed"]
        return (rank(run, run.rows[index], optimize) if index is not None else (3,), driver["name"])

    return sorted(drivers, key=priority)


def _implicated(check):
    for endpoint in ("left", "right"):
        if endpoint in check:
            entry = check[endpoint]
            yield entry["instance"] if isinstance(entry, dict) else entry
    for witness in check.get("witnesses", []):
        if witness["status"] != "pass":
            yield from _implicated(witness)
    for item in check.get("instances", check.get("pairs", [])):
        if item["status"] != "pass":
            yield item["instance"]


def _findings(run, drivers):
    report = run.base["report"]
    raw = run.document.get("model", run.document)
    nodes = {x["id"]: x["part"] for x in raw.get("instances", [])}
    result = []
    for index, check in enumerate(report["checks"]):
        if check["status"] not in ("fail", "unknown"):
            continue
        implicated = set(_implicated(check))
        if not nodes:
            parts = {None}
        elif "part" in check:
            parts = {check["part"]}
        else:
            parts = {nodes[key] for key in implicated if key in nodes} or set(nodes.values())
        suspects = []
        for driver in drivers:
            features = [x for x in driver["features"] if x["entry"] and x["part"] in parts]
            placements = [
                x
                for x in driver["placements"]
                if x in implicated or (not implicated and "part" not in check)
            ]
            if not features and not placements:
                continue
            observed = [
                trial["candidate"]
                for trial in driver["trials"]
                if any(
                    change["after"] == "pass"
                    and all(change.get(k) == check.get(k) for k in ("id", "kind", "part", "datum"))
                    for change in run.rows[trial["candidate"]].get("check_changes", [])
                )
            ]
            suspects.append(
                {
                    "input": driver["name"],
                    "entry_features": features,
                    "placements": placements,
                    "restored_check_at": observed,
                    "changed_from_source": run.graph["parameters"][driver["name"]]
                    != driver["value"],
                }
            )
        suspects.sort(key=lambda s: (not s["restored_check_at"], not s["changed_from_source"]))
        result.append(
            {
                "index": index,
                **{k: check[k] for k in ("id", "kind", "part", "reason", "status") if k in check},
                "instances": sorted(implicated),
                "possible_drivers": suspects,
            }
        )
    for name in report.get("coverage", {}).get("required_missing", []):
        result.append(
            {"kind": "missing_scope", "scope": name, "status": "unknown", "possible_drivers": []}
        )
    return result


def _report(run, mode, stop):
    accepted = sorted(
        (row for row in run.rows if row["status"] == "pass"),
        key=lambda row: rank(run, row, mode == "optimization"),
    )
    size = domain_size(run)
    checked = [row for row in run.rows if row["in_domain"]]
    exhaustive = size is not None and len(checked) == size
    if mode == "diagnosis":
        status = run.base["status"]
        reason = "baseline_" + status
    elif accepted:
        status = "pass"
        reason = "verified_candidate"
    elif exhaustive and all(r["status"] == "fail" for r in checked):
        status = "fail"
        reason = "all_declared_choices_failed"
    else:
        status = "unknown"
        reason = "unresolved_choices" if exhaustive else "incomplete_search"
    drivers = _drivers(run, mode == "optimization")
    return {
        "schema": f"os-mech/{mode}-report/1",
        "units": "mm",
        "status": status,
        "reason": reason,
        "scope": "evaluated_candidates_only",
        "document_id": run.graph["document_id"],
        "study_id": engine._identity(run.study) if run.study else None,
        "requirements_id": run.base["report"]["requirements_id"],
        "positions": run.positions,
        "changed_inputs": {
            k: {"before": run.graph["parameters"][k], "after": run.parameters[k]}
            for k in run.fixed
            if run.graph["parameters"][k] != run.parameters[k]
        },
        "search": {
            "budget": run.budget,
            "evaluations": len(run.rows),
            "variation_cases": sum(len(r.get("robustness", {}).get("cases", [])) for r in run.rows),
            "stop": stop,
            "domain_size": size,
            "exhaustive": exhaustive,
            "in_domain": len(checked),
            "counts": {
                state: sum(r["status"] == state for r in run.rows)
                for state in ("pass", "fail", "unknown", "error")
            },
        },
        "baseline": run.base,
        "drivers": drivers,
        "findings": _findings(run, drivers),
        "candidates": run.rows[1:],
        "best": accepted[0] if accepted else None,
        "pareto": pareto(run, accepted),
    }


def _run(document, requirements, study, overrides, positions, mode):
    if mode != "diagnosis":
        model._object(study, "study")
    run = Study(document, requirements, study, overrides, positions)
    return _report(run, mode, search(run, mode) if study else "structural_only")


def diagnose(
    document: dict, requirements: dict, study: dict | None = None, *, overrides=None, positions=None
) -> dict:
    """Explain current failures. Without a study, try restoring changed inputs one at a time."""
    implicit = study is None and overrides is not None
    if implicit:
        raw = model._object(document, "document").get("parameters", {})
        inputs = resolve_parameters(raw, overrides)
        defaults = resolve_parameters(raw)
        variables = {
            k: {"values": [defaults[k], inputs[k]]}
            for k in sorted(overrides)
            if inputs[k] != defaults[k]
        }
        if variables:
            names = list(variables)[:MAX_VARIABLES]
            study = {
                "schema": SCHEMA,
                "units": "mm",
                "budget": 1 + len(names),
                "variables": {k: variables[k] for k in names},
            }
    result = _run(document, requirements, study, overrides, positions, "diagnosis")
    if implicit and study:
        result["reversion_study"] = study
        result["unprobed_inputs"] = sorted(set(variables) - set(names))
    return result


def sensitivity(
    document: dict, requirements: dict, study: dict, *, overrides=None, positions=None
) -> dict:
    """Measure one-factor responses and list actual settings that passed every gate."""
    return _run(document, requirements, study, overrides, positions, "sensitivity")
