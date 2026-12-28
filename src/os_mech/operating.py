"""Measure operating windows across manufacturing variations and response trials."""

from __future__ import annotations

from . import engine, model, project
from ._operating_inputs import Plan
from ._operating_motion import failure, response_result, runs
from .assembly import Assembly
from .audit import audit
from .errors import KernelError
from .variation import _counts, _status


def _offset(value, delta, path):
    if delta == 0:
        return value  # Adding +0.0 to -0.0 would change an atan2 branch.
    result = model._literal(value + delta, path)
    if delta and result == value:
        raise model.ModelError("precision", path, "Offset cannot be resolved at this scale")
    return result


def _margins(report, sample_id):
    """Retain signed clearance margins separately from contact and volume evidence."""
    for row in report.get("checks", []):
        if (
            row["kind"] != "clearance"
            or row["status"] not in ("pass", "fail")
            or row.get("unused_definition")
            or "gap_mm" not in row
            or "minimum_mm" not in row
        ):
            continue
        yield {
            "sample_id": sample_id,
            "check": row["id"],
            **({"part": row["part"]} if "part" in row else {}),
            "status": row["status"],
            "minimum_mm": row["minimum_mm"],
            "gap_mm": row["gap_mm"],
            "margin_mm": row["gap_mm"] - row["minimum_mm"],
            "interference_mm3": row.get("interference_mm3"),
        }


def _minimum(rows):
    return min((r for r in rows if r is not None), key=lambda r: r["margin_mm"], default=None)


class _Evaluator:
    """Keep just the last successful geometry. All positions and checks are recomputed."""

    def __init__(self, document, requirements, plan, positions):
        self.document = document
        self.requirements = requirements
        self.plan = plan
        self.positions = positions
        self.previous = None
        self.subject = None
        self.context = None

    def prepare(self, overrides):
        # Dictionary equality aliases signed zero, which can change atan2 branches.
        key = engine._identity(overrides)
        if key != self.previous:
            source, context = project.materialize(self.document, overrides)
            subject = (
                Assembly(source) if source["schema"] == project.ASSEMBLY else engine.build(source)
            )
            self.previous, self.subject, self.context = key, subject, context

    def sample(self, case, name, drive, value):
        overrides = case["overrides"].copy()
        pose = self.positions.copy()
        for axis, x in ((self.plan.drive, drive), (self.plan.response, value)):
            if axis:
                target = pose if axis["kind"] == "joint" else overrides
                target[axis["name"]] = x
        try:
            deviation = case["deviation"]
            for key, delta in deviation.get("parameters", {}).items():
                base = overrides.get(key, self.plan.parameters[key])
                overrides[key] = _offset(base, delta, "overrides." + key)
            self.prepare(overrides)
            if isinstance(self.subject, Assembly):
                defaults = self.subject.positions()
                for key, delta in deviation.get("positions", {}).items():
                    pose[key] = _offset(pose.get(key, defaults[key]), delta, "positions." + key)
                pose = self.subject.positions(pose)
            if self.requirements.get("schema") == project.AUDIT:
                report = audit(self.subject, self.requirements, positions=pose)
            elif isinstance(self.subject, Assembly):
                report = self.subject.report(self.requirements, positions=pose)
            else:
                report = self.subject.report(self.requirements)
            if self.context:
                report["project"] = self.context
        except (model.ModelError, KernelError) as exc:
            report = failure(exc)
        status = report["status"]
        return {
            "id": name,
            "value": value,
            "status": "unknown" if status == "not_run" else status,
            "overrides": overrides,
            "positions": pose,
            "tightest": _minimum(_margins(report, name)),
            "report": report,
        }

    def drive(self, case, index, drive):
        name = f"{case['id']}-drive-{index}"
        values = self.plan.response["values"] if self.plan.response else (None,)
        samples = [self.sample(case, f"{name}-sample-{i}", drive, x) for i, x in enumerate(values)]
        # Motion validation accepts only a joint response. Every sample of this
        # drive then refers to exactly the same geometry, including its defaults.
        result = response_result(samples, self.plan, self.subject, self.requirements)
        return {
            "id": name,
            "value": drive,
            **result,
            "counts": _counts(samples),
            "tightest": _minimum(r["tightest"] for r in samples),
            "tightest_passing": _minimum(r["tightest"] for r in samples if r["status"] == "pass"),
            "samples": samples,
        }

    def cases(self, fixed):
        index = 0
        for kind, name, ratios, values, temp in self.plan.realizations():
            for deviation in self.plan.deviations:
                case = {
                    "id": f"case-{index}",
                    "kind": kind,
                    "realization": name,
                    "sources": ratios,
                    "temperature_c": temp,
                    "overrides": {**fixed, **values},
                    "deviation": deviation,
                }
                drives = [self.drive(case, i, x) for i, x in enumerate(self.plan.drive["values"])]
                yield {
                    **case,
                    "status": _status(d["status"] for d in drives),
                    "sampled_status": _status(d["sampled_status"] for d in drives),
                    "tightest": _minimum(d["tightest"] for d in drives),
                    "tightest_passing": _minimum(d["tightest_passing"] for d in drives),
                    "sampled_drive": runs(drives, "sampled_status"),
                    "drives": drives,
                }
                index += 1


def operating_envelope(
    document: dict,
    requirements: dict,
    study: dict,
    *,
    overrides: dict | None = None,
    positions: dict | None = None,
) -> dict:
    """Find sampled drive and response windows across tolerances and paired offsets."""
    document = model.normalize_numbers(document)
    requirements = model.normalize_numbers(
        model._object(requirements, "requirements"), "requirements"
    )
    study = model.normalize_numbers(study)
    fixed = {} if overrides is None else model.normalize_numbers(overrides, "overrides")
    pose = {} if positions is None else model.normalize_numbers(positions, "positions")
    plan = Plan(document, requirements, study, fixed, pose)
    cases = list(_Evaluator(document, requirements, plan, pose).cases(fixed))
    drives = [d for case in cases for d in case["drives"]]
    trials = [r for d in drives for r in d["samples"]]
    # A different response may satisfy each design at a common drive value.
    common = [
        {
            "id": f"drive-{i}",
            "value": x,
            "status": _status(c["drives"][i]["sampled_status"] for c in cases),
        }
        for i, x in enumerate(plan.drive["values"])
    ]
    result = {
        "schema": "os-mech/operating-envelope-report/1",
        "units": "mm",
        "status": _status(c["status"] for c in cases),
        "sampled_status": _status(c["sampled_status"] for c in cases),
        "scope": "sampled_inputs",
        "continuous_drive_checked": False,
        "document_id": engine._identity(document),
        "requirements_id": engine._identity(requirements),
        "study_id": engine._identity(study),
        "overrides": fixed,
        "positions": pose,
        "drive": plan.drive,
        "response": plan.response,
        "sources": plan.inputs.sources,
        "seed": plan.inputs.seed,
        "corner_count": plan.corner_count,
        "draw_count": plan.inputs.samples,
        "case_count": len(cases),
        "trial_count": plan.trials,
        "counts": _counts(cases),
        "drive_counts": _counts(drives),
        "trial_counts": _counts(trials),
        "tightest": _minimum(c["tightest"] for c in cases),
        "tightest_passing": _minimum(c["tightest_passing"] for c in cases),
        "common_sampled_drive": {"values": common, **runs(common)},
        "cases": cases,
    }
    return {**result, "evidence_id": engine._identity(result)}
