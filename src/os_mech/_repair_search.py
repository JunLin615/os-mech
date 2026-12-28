"""Measured one-factor trials, followed by bounded mixed-domain exploration."""

from __future__ import annotations

import math
from itertools import product

from ._repair_metrics import Metric


def domain_size(run):
    if not run.variables or any(v.values is None for v in run.variables.values()):
        return None
    return math.prod(len(v.values) for v in run.variables.values())


def _controls(run, row):
    return tuple(
        run.values[row["id"]][key] * (1 if sense == "min" else -1)
        for key, sense in run.objectives.items()
    )


def costs(row):
    cost = row["cost"]
    return tuple(
        cost[k]
        for k in (
            "changed_inputs",
            "material_change_mm3",
            "normalized_input_change",
            "bounds_change_mm",
        )
    )


def rank(run, row, optimize=False):
    """Feasible points always lead. Rejected points can only guide exploration."""
    if row["status"] == "pass":
        user, edit = _controls(run, row), costs(row)
        return (0, user, edit, row["id"]) if optimize else (0, edit, user, row["id"])
    if "gates" not in row or "error" in row:
        return (2, row["id"])
    failures = [c for c in row["report"]["checks"] if c["status"] in ("fail", "unknown")]
    gap = max(0.0, -(row.get("target", {}).get("margin") or 0))
    overlap = 0.0
    for check in failures:
        for child in check.get("instances", [check]):
            overlap += child.get("interference_mm3", 0.0) + child.get("outside_mm3", 0.0)
            if type(child.get("gap_mm")) in (float, int):
                gap += max(0.0, child["minimum_mm"] - child["gap_mm"])
    unresolved = sum(x in ("unknown", "error") for x in row["gates"].values())
    return (1, not row["in_domain"], unresolved, len(failures), overlap, gap, row["id"])


def pareto(run, accepted):
    """Nondominated nominal points among the fully checked candidates only."""
    vectors = {row["id"]: _controls(run, row) if run.objectives else costs(row) for row in accepted}
    return [
        i
        for i, point in vectors.items()
        if not any(
            other != point and all(a <= b for a, b in zip(other, point, strict=True))
            for other in vectors.values()
        )
    ]


def _limits(run):
    """Use observed check thresholds to propose trials, never to certify them."""
    if run.target and run.target.limit is not None:
        yield run.target.key, run.target.limit
    for check in run.base["report"]["checks"]:
        if check["status"] == "pass":
            continue
        kind = check["kind"]
        if kind == "clearance":
            yield Metric("gap_mm", check["id"], kind, check.get("part")), check["minimum_mm"]
        elif kind == "keep_empty":
            for obs in check.get("instances", []):
                yield (
                    Metric("gap_mm", check["id"], kind, instance=obs["instance"]),
                    obs["minimum_mm"],
                )
        elif kind == "wall":
            for field in ("minimum", "maximum"):
                if field + "_mm" in check:
                    key = Metric(field + "_observed_mm", check["id"], kind, check.get("part"))
                    yield key, check[field + "_mm"]


def _projections(run, row):
    if row is None or row["id"] not in run.values or len(row["changes"]) != 1:
        return
    name, change = next(iter(row["changes"].items()))
    start = change["before"]
    for key, limit in _limits(run):
        a = run.values[0].get(key)
        b = run.values[row["id"]].get(key)
        if a is None or b is None or a == b:
            continue
        estimate = start + (limit - a) / (b - a) * (change["after"] - start)
        if math.isfinite(estimate):
            yield {**run.start, name: run.variables[name].snap(estimate)}


def _local_trials(run):
    probes = {name: v.probes() for name, v in run.variables.items()}
    for i in range(4):
        rows = []
        for name, values in probes.items():
            if run.full:
                return
            if i < len(values):
                rows.append(run.visit({**run.start, name: values[i]}, "probe"))
        for row in rows:
            for point in _projections(run, row):
                if run.full:
                    return
                run.visit(point, "secant")


def _scan_axes(run):
    """Additional single-variable trials for reverse queries."""
    for i in range(1, run.budget + 1):
        progress = False
        for key, var in run.variables.items():
            if run.full:
                return
            if var.values is not None:
                values = sorted(var.values, key=lambda x: (abs(x - var.start), x))
                if i > len(values):
                    continue
                x = values[i - 1]
            else:
                # Dyadic midpoints cover the interval without asserting monotonicity.
                denominator = 1 << i.bit_length()
                ratio = (2 * i - denominator + 1) / denominator
                x = var.low + ratio * (var.high - var.low)
            progress = True
            run.visit({**run.start, key: var.snap(x)}, "axis")
        if not progress:
            break


def _refine(run, optimize):
    """Shrink a neighbourhood around the best observation. Snap each discrete choice."""
    variables = run.variables
    for depth in range(1, 25):
        center = min(run.rows, key=lambda r: rank(run, r, optimize))["point"]
        for name, var in variables.items():
            if run.full:
                return
            radius = (var.high - var.low) / (2**depth)
            for sign in (-1, 1):
                value = var.snap(center[name] + sign * radius)
                run.visit({**center, name: value}, "refine")
        # Find the smallest observed move on the segment from the baseline
        # to a feasible point, including simultaneous changes to several inputs.
        if run.full:
            return
        accepted = [r for r in run.rows if r["status"] == "pass"]
        if accepted:
            end = min(accepted, key=lambda r: rank(run, r, optimize))
            for rejected in sorted(run.rows, key=lambda r: rank(run, r, optimize)):
                if rejected["status"] == "pass":
                    continue
                halfway = {
                    k: var.snap(rejected["point"][k] / 2 + end["point"][k] / 2)
                    for k, var in variables.items()
                }
                if run.visit(halfway, "bisect"):
                    break


def search(run, mode):
    optimize = mode == "optimization"
    if mode == "repair" and run.base["status"] == "pass":
        return "unchanged"
    size = domain_size(run)
    if (
        mode in ("repair", "optimization")
        and size is not None
        and size + (not run.base["in_domain"]) <= run.budget
    ):
        for point in product(*(v.values for v in run.variables.values())):
            run.visit(dict(zip(run.variables, point, strict=True)), "enumerate")
        return "enumerated"
    _local_trials(run)
    if mode in ("diagnosis", "sensitivity"):
        _scan_axes(run)
        return "budget" if run.full else "axes"
    if len(run.variables) > 1:
        # Combine useful one-factor changes before trying domain corners.
        suggestion = {}
        for name, var in run.variables.items():
            trials = [r for r in run.rows if list(r["changes"]) == [name]]
            selected = min(trials, key=lambda r: rank(run, r, optimize), default=run.base)
            suggestion[name] = var.snap(selected["point"][name])
        run.visit(suggestion, "combine")
        for sign in (1, -1):
            run.visit(
                {k: v.high if sign > 0 else v.low for k, v in run.variables.items()}, "corner"
            )
        if len(run.variables) <= 3:
            for corner in product(*((v.low, v.high) for v in run.variables.values())):
                run.visit(dict(zip(run.variables, corner, strict=True)), "corner")
    _refine(run, optimize)
    return "budget" if run.full else "refinement_limit"
