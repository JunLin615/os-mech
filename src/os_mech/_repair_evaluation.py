"""Evaluate every nominal state and its optional manufacturing cases under one policy."""

from __future__ import annotations

import math
from collections import Counter

from . import _repair_metrics as metrics
from . import engine, model, project
from ._repair_study import parse
from .assembly import Assembly
from .errors import KernelError
from .impact import change_impact
from .parameters import resolve_parameters


def _bounds(subject, pose):
    from ._surfaces import bounds

    if isinstance(subject, engine.Part):
        return bounds(subject._shape)
    boxes = [bounds(subject._shape_at(name, pose)) for name in subject.instances]
    return {
        key: [reducer(b[key][i] for b in boxes) for i in range(3)]
        for key, reducer in (("min", min), ("max", max))
    }


def _displacement(before, after):
    return max(
        abs(a - b) for key in ("min", "max") for a, b in zip(before[key], after[key], strict=True)
    )


def _volume(subject):
    if isinstance(subject, engine.Part):
        return subject.volume_mm3
    parts = subject.parts
    return math.fsum(parts[node["part"]].volume_mm3 for node in subject.instances.values())


def _material(impact, counts):
    if impact["status"] != "ok":
        return None
    return math.fsum(
        counts[p["part"]] * (p["volume_mm3"]["added"] + p["volume_mm3"]["removed"])
        for p in impact["parts"]
    )


def _status(states):
    return next(
        (s for s in ("error", "fail", "unknown") if s in states),
        "pass" if set(states) == {"pass"} else "unknown",
    )


def _key(check):
    return tuple(check.get(k) for k in ("kind", "id", "part", "datum"))


def transitions(before, after):
    """Index by stable names. Audit findings may introduce extra rows mid-report."""
    prior = {_key(c): c["status"] for c in before.get("checks", [])}
    changes = []
    for check in after.get("checks", []):
        prev = prior.get(_key(check))
        if prev != check["status"]:
            changes.append(
                {
                    **{
                        k: check[k] for k in ("kind", "id", "part", "datum", "reason") if k in check
                    },
                    "before": prev,
                    "after": check["status"],
                }
            )
    return changes


def _exception(exc):
    if isinstance(exc, model.ModelError):
        return {
            "status": "error",
            "error": {"code": exc.code, "path": exc.path, "message": str(exc)},
        }
    return {
        "status": "unknown",
        "error": {"code": exc.code, "feature": exc.feature, "message": str(exc)},
    }


class Study:
    """A single immutable baseline and a budget of unique, replayable nominal overrides."""

    def __init__(self, document, requirements, study, overrides, positions):
        self.document = model.normalize_numbers(document)
        self.requirements = model.normalize_numbers(
            model._object(requirements, "requirements"), "requirements"
        )
        self.study = model.normalize_numbers(study, "study")
        self.graph = project.explain(self.document)
        self.fixed = (
            {}
            if overrides is None
            else model.normalize_numbers(model._object(overrides, "overrides"), "overrides")
        )
        self.parameters = resolve_parameters(self.document.get("parameters", {}), self.fixed)
        if study is None:
            self.variables, self.budget = {}, 1
        else:
            self.variables, self.budget = parse(self.study, self.graph, self.parameters)
        self.subject = project.instantiate(self.document, overrides=self.fixed)
        pose = {} if positions is None else model._object(positions, "positions").copy()
        self.positions = (
            self.subject.positions(pose) if isinstance(self.subject, Assembly) else pose
        )
        self.counts = (
            Counter(item["part"] for item in self.subject.instances.values())
            if isinstance(self.subject, Assembly)
            else {"part": 1}
        )
        self.bounds = _bounds(self.subject, self.positions)
        self.start = {k: v.start for k, v in self.variables.items()}
        self.rows = []
        self.values = {}
        self.seen = set()
        self.target = None
        self.objectives = {}
        self.base = self.visit(self.start, "baseline")

    @property
    def full(self):
        return len(self.rows) >= self.budget

    def visit(self, point, method):
        token = tuple(point[k] for k in self.variables)
        if token in self.seen or self.full:
            return None
        self.seen.add(token)
        changes = {
            k: {"before": self.start[k], "after": point[k]}
            for k in self.variables
            if point[k] != self.start[k]
        }
        row = {
            "id": len(self.rows),
            "method": method,
            "point": point.copy(),
            "overrides": {**self.fixed, **{k: v["after"] for k, v in changes.items()}},
            "changes": changes,
            "in_domain": all(var.contains(point[k]) for k, var in self.variables.items()),
        }
        try:
            self._evaluate(row)
        except (model.ModelError, KernelError) as exc:
            if not self.rows:
                raise  # Baseline and study input errors must reach the caller.
            row.update(_exception(exc))
        self.rows.append(row)
        return row

    def _evaluate(self, row):
        settings = self.study or {}
        args = dict(overrides=row["overrides"], positions=self.positions)
        report = project.evaluate(self.document, self.requirements, **args)
        row["report"] = report
        row["check_changes"] = transitions(self.base["report"], report) if self.rows else []
        if self.rows and report["requirements_id"] != self.base["report"]["requirements_id"]:
            raise model.ModelError(
                "changed_requirements", "requirements", "Acceptance identity changed"
            )
        current = (
            project.instantiate(self.document, overrides=row["overrides"])
            if self.rows
            else self.subject
        )
        impact = change_impact(self.subject, current, positions=self.positions)
        box = _bounds(current, self.positions) if self.rows else self.bounds
        shift = _displacement(self.bounds, box)
        cost = {
            "changed_inputs": len(row["changes"]),
            "normalized_input_change": math.fsum(
                abs(v["after"] - v["before"]) / self.variables[k].scale
                for k, v in row["changes"].items()
            ),
            "material_change_mm3": _material(impact, self.counts),
            "bounds_change_mm": shift,
        }
        values = metrics.readings(report, _volume(current), cost)
        self.values[row["id"]] = values
        row.update(impact=impact, bounds_mm=box, cost=cost, metrics=metrics.numbers(values))
        if not self.rows:
            if "target" in settings:
                self.target = metrics.target(settings["target"], values)
                if "robustness" in settings and self.target.key.metric in metrics.COSTS:
                    raise model.ModelError(
                        "invalid_target",
                        "study.target",
                        "Use a geometry metric for variation cases",
                    )
            if "objectives" in settings:
                self.objectives = metrics.objectives(settings["objectives"], values)
        gates = {
            "requirements": report["status"],
            "domain": "pass" if row["in_domain"] else "fail",
            "impact": "pass" if impact["status"] == "ok" else "unknown",
        }
        if self.objectives:
            gates["objectives"] = (
                "pass" if all(values.get(key) is not None for key in self.objectives) else "unknown"
            )
        if self.target:
            row["target"] = self.target.evaluate(values)
            gates["target"] = row["target"]["status"]
        if "preserve_bounds_mm" in settings:
            gates["bounds"] = "pass" if shift <= settings["preserve_bounds_mm"] else "fail"
        row["gates"] = gates
        if "robustness" in settings:
            from .variation import robustness

            # Validate the variation study even when the starting design fails.
            # A failed nominal point cannot become feasible through perturbation.
            if not self.rows or _status(gates.values()) == "pass":
                result = robustness(
                    self.document, self.requirements, settings["robustness"], **args
                )
                row["robustness"] = result
                gates["robustness"] = result["status"]
                if self.target or "preserve_bounds_mm" in settings:
                    guards = [self._variation_guards(case) for case in result["cases"]]
                    row["case_guards"] = guards
                    if guards:
                        gates["case_guards"] = _status([g["status"] for g in guards])
            else:
                gates["robustness"] = "not_run"
        row["status"] = _status(gates.values())

    def _variation_guards(self, case):
        # Additional targets stay anchored to the original nominal baseline in every case.
        item = {"id": case["id"], "status": case["status"]}
        report = case["report"]
        if "schema" not in report:
            return item
        volume = report.get("volume_mm3")
        bound = self.study.get("preserve_bounds_mm")
        if bound is not None or (self.target and self.target.key.metric == "volume_mm3"):
            subject = project.instantiate(self.document, overrides=case["overrides"])
            volume = _volume(subject)
            if bound is not None:
                shift = _displacement(self.bounds, _bounds(subject, self.positions))
                item["bounds_change_mm"] = shift
                if shift > bound:
                    item["status"] = _status([item["status"], "fail"])
        if self.target:
            item["target"] = self.target.evaluate(metrics.readings(report, volume, {}))
            item["status"] = _status([item["status"], item["target"]["status"]])
        return item
