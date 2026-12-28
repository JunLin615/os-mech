"""Replay unmodified mechanical acceptance criteria across bounded manufacturing variations."""

from __future__ import annotations

from statistics import StatisticsError, correlation

from . import _tolerance_datums as datums
from . import engine, model, project
from ._variation import COMMON, Inputs, flag
from .errors import KernelError
from .motion import _count
from .tolerances import analyze

_ORDER = ("error", "fail", "unknown", "pass")
_FIELDS = (
    "gap_mm",
    "interference_mm3",
    "diametral_clearance_mm",
    "minimum_observed_mm",
    "maximum_observed_mm",
    "diameter_mm",
    "deviation_deg",
    "offset_mm",
    "angle_deg",
    "radius_error_mm",
)


def _status(states):
    values = set(states)
    return next((key for key in _ORDER if key in values), "unknown")


def _counts(rows):
    return {key: sum(row["status"] == key for row in rows) for key in _ORDER}


def _metrics(case):
    report = case["report"]
    for group, rows in (("checks", report.get("checks", [])), ("controls", case["controls"])):
        for row in rows:
            if "id" not in row or row["status"] not in ("pass", "fail"):
                continue
            key = (group, row.get("part", ""), row["id"], row["kind"])
            for field in _FIELDS:
                # A seat mate uses gap_mm for two limits. Its measured gaps
                # live on individual stations, unlike a clearance check.
                if type(row.get(field)) in (int, float):
                    yield (*key, field), row[field]
            if row["kind"] == "mate" and row.get("measurements"):
                stations = row["measurements"]
                if row["relation"] == "seats":
                    gaps = [p["signed_gap_mm"] for p in stations]
                    yield (*key, "minimum_signed_gap_mm"), min(gaps)
                    yield (*key, "maximum_signed_gap_mm"), max(gaps)
                elif row["relation"] == "axes":
                    yield (
                        (*key, "maximum_axis_offset_mm"),
                        max(p["axis_offset_mm"] for p in stations),
                    )
    if "volume_mm3" in report:
        yield ("part", "", "", "", "volume_mm3"), report["volume_mm3"]


def _pearson(x, y):
    if len(x) < 3:
        return None
    try:
        scale = max(map(abs, y)) or 1
        return max(-1.0, min(1.0, correlation(x, [v / scale for v in y])))
    except StatisticsError:
        return None


def _summarize(cases, sources):
    """Rank movement within one metric only. Pair corners at equal remaining settings."""
    observations = {}
    corners = {}
    for case in cases:
        if case["kind"] == "corner":
            corners[tuple(case["sources"][k] for k in sources)] = case["id"]
        for key, value in _metrics(case):
            observations.setdefault(key, {})[case["id"]] = value
    ranges, sensitivity = [], []
    for key, values in sorted(observations.items()):
        group, part, name, kind, field = key
        metric = {"group": group, "field": field}
        if name:
            metric.update(id=name, kind=kind)
        if part:
            metric["part"] = part
        a, b = min(values, key=values.get), max(values, key=values.get)
        ranges.append(
            {
                "metric": metric,
                "observations": len(values),
                "minimum": values[a],
                "minimum_case": a,
                "maximum": values[b],
                "maximum_case": b,
            }
        )
        samples = [c for c in cases if c["kind"] == "sample" and c["id"] in values]
        measured = [values[c["id"]] for c in samples]
        ranking = []
        for i, source in enumerate(sources):
            pairs = []
            for settings, start in corners.items():
                if settings[i] or start not in values:
                    continue
                end = corners[settings[:i] + (1.0,) + settings[i + 1 :]]
                if end in values:
                    pairs.append((abs(values[end] - values[start]), start, end))
            effect, lo, hi = max(pairs, default=(None, None, None))
            rho = _pearson([c["sources"][source] for c in samples], measured)
            ranking.append(
                {
                    "source": source,
                    "paired_corners": len(pairs),
                    "max_abs_change": effect,
                    "pair": [lo, hi] if pairs else None,
                    "samples": len(samples),
                    "pearson_r": rho,
                }
            )
        ranking.sort(
            key=lambda row: (
                row["max_abs_change"] is None,
                -(row["max_abs_change"] or 0),
                row["pearson_r"] is None,
                -abs(row["pearson_r"] or 0),
                row["source"],
            )
        )
        sensitivity.append({"metric": metric, "ranking": ranking})
    return ranges, sensitivity


def _inputs(document, study, overrides):
    doc = model._object(document, "document")
    source = (
        model._object(doc.get("model"), "model") if doc.get("schema") == project.PROJECT else doc
    )
    if source.get("schema") not in (project.DESIGN, project.ASSEMBLY):
        raise model.ModelError(
            "unsupported_schema", "document", "Expected part, assembly or project"
        )
    assembly = source["schema"] == project.ASSEMBLY
    # A nominal drive can fall outside a formula's domain. Preserve that
    # diagnostic on its own evaluation and still check valid nearby cases.
    parameters = model._object(doc.get("parameters", {}), "parameters")
    for key, value in overrides.items():
        path = "overrides." + key
        if key not in parameters:
            raise model.ModelError("unknown_parameter", path, "Undeclared parameter")
        if type(parameters[key]) is dict:
            raise model.ModelError("derived_parameter", path, "Cannot override a formula")
        model._literal(value, path)
    inputs = Inputs(study, {**parameters, **overrides})
    checks = datums.controls(study, assembly)
    corners = flag(study.get("corners", True), "corners")
    varying = bool(inputs.sources) or inputs.cold != inputs.ref
    if not varying and not checks:
        raise model.ModelError(
            "no_variation", "dimensions", "Specify a variation or a datum control"
        )
    count = 2 ** len(inputs.sources) if corners and varying else 0
    if varying and not count and not inputs.samples:
        raise model.ModelError("no_variation", "corners", "Request corners or samples")
    _count(count + inputs.samples, "cases", 0, 4096)
    return inputs, assembly, checks, count


def robustness(
    document: dict,
    requirements: dict | None,
    study: dict,
    *,
    overrides: dict | None = None,
    positions: dict | None = None,
) -> dict:
    """Measure nominal, corner and sampled geometries. No continuous coverage is inferred."""
    doc = model._document(
        study,
        "",
        "os-mech/variation/1",
        ("dimensions",),
        (*COMMON, "corners", "controls", "fits", "stacks"),
    )
    document = model.normalize_numbers(document)
    requirements = model.normalize_numbers(requirements, "requirements")
    doc = model.normalize_numbers(doc)
    fixed = (
        {}
        if overrides is None
        else model.normalize_numbers(model._object(overrides, "overrides"), "overrides")
    )
    pose = (
        {}
        if positions is None
        else model.normalize_numbers(model._object(positions, "positions"), "positions")
    )
    inputs, assembly, checks, corner_count = _inputs(document, doc, fixed)
    limits = analyze(doc, inputs, simulate=False)

    def evaluate(kind, name, drive, ratios, temperature):
        # project.attempt calls project.evaluate and preserves ModelError and KernelError.
        report = project.attempt(document, requirements, overrides=drive, positions=pose)
        measured = []
        if "schema" in report:
            try:
                measured = datums.measure(document, report, checks, drive, pose, assembly)
            except KernelError as exc:
                measured = [
                    {
                        "status": "unknown",
                        "id": rule["id"],
                        "error": {"code": exc.code, "feature": exc.feature, "message": str(exc)},
                    }
                    for rule in checks
                ]
        status = _status([report["status"], *(row["status"] for row in measured)])
        return {
            "id": name,
            "kind": kind,
            "status": status,
            "overrides": drive,
            "sources": ratios,
            "temperature_c": temperature,
            "report": report,
            "controls": measured,
        }

    nominal = evaluate(
        "nominal", "nominal", fixed, {}, float(inputs.ref) if inputs.thermal else None
    )
    cases, samples = [], []
    for kind, stream in (
        ("corner", inputs.corners() if corner_count else ()),
        ("sample", inputs.draws()),
    ):
        for i, ratios in enumerate(stream):
            values, temperature = inputs.realize(ratios)
            case = evaluate(kind, f"{kind}-{i}", {**fixed, **values}, ratios, temperature)
            cases.append(case)
            if kind == "sample":
                samples.append(case)
    all_cases = [nominal, *cases]
    ranges, ranking = _summarize(all_cases, inputs.sources)
    counts = _counts(all_cases)
    status = _status([limits["status"], *(case["status"] for case in all_cases)])
    sample_counts = _counts(samples)
    result = {
        "schema": "os-mech/robustness-report/1",
        "units": "mm",
        "status": status,
        "scope": "evaluated_cases_only",
        "document_id": engine._identity(document),
        "study_id": engine._identity(doc),
        "requirements_id": engine._identity(requirements) if requirements is not None else None,
        "overrides": fixed,
        "positions": pose,
        "nominal": nominal["report"],
        "nominal_status": nominal["status"],
        "nominal_controls": nominal["controls"],
        "nominal_temperature_c": nominal["temperature_c"],
        "sources": inputs.sources,
        "tolerances": limits,
        "corner_count": corner_count,
        "cases": cases,
        "counts": counts,
        "sample_summary": {
            "seed": inputs.seed,
            "samples": len(samples),
            "counts": sample_counts,
            "pass_fraction": sample_counts["pass"] / len(samples) if samples else None,
            "scope": "sampled_geometry_only",
        },
        "observed": ranges,
        "sensitivity": ranking,
    }
    return {**result, "evidence_id": engine._identity(result)}
