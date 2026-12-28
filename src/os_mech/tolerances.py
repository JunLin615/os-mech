"""Dimensional limits, diametral fits and linear assembly chains with shared drives."""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass
from fractions import Fraction
from statistics import mean, pstdev

from . import engine, model
from ._variation import COMMON, TEMP, Inputs, entries, finite, number
from .motion import _count


@dataclass(frozen=True)
class _Chain:
    name: str
    terms: dict[str, Fraction]
    offset: Fraction
    minimum: Fraction | None
    maximum: Fraction | None

    def value(self, dims):
        return self.offset + sum(coef * dims[key] for key, coef in self.terms.items())

    def verdict(self, low, high):
        if self.minimum is None and self.maximum is None:
            return "ok"
        if self.minimum is not None and low < self.minimum:
            return "fail"
        if self.maximum is not None and high > self.maximum:
            return "fail"
        return "pass"

    def coefficients(self, inputs, temperature):
        # Aggregate contributions to the SAME drive before choosing either endpoint.
        origin = self.offset
        slopes = defaultdict(Fraction)
        for key, coef in self.terms.items():
            dim = inputs.dims[key]
            a, b = dim.ends(temperature - inputs.ref)
            if dim.reverse:
                a, b = b, a
            origin += a * coef
            if a != b:
                slopes[dim.source] += (b - a) * coef
        return origin, dict(slopes)


def _chains(doc, inputs):
    def ref(obj, key, path):
        name = model._name(obj[key], path + "." + key)
        if name not in inputs.dims:
            raise model.ModelError("unknown_dimension", path + "." + key, "Missing dimension")
        return name

    seen = set()
    for kind in ("fits", "stacks"):
        for path, obj in entries(doc, kind):
            name = model._new_id(obj, path, seen)
            seen.add(name)
            limits = ("minimum_mm", "maximum_mm")
            terms = defaultdict(Fraction)
            if kind == "fits":
                model._fields(obj, path, ("id", "hole", "shaft"), limits)
                hole, shaft = (ref(obj, key, path) for key in ("hole", "shaft"))
                if hole == shaft or min(inputs.dims[k].low for k in (hole, shaft)) <= 0:
                    raise model.ModelError(
                        "invalid_fit", path, "Expected distinct positive diameters"
                    )
                terms[hole], terms[shaft] = Fraction(1), Fraction(-1)
            else:
                model._fields(obj, path, ("id", "terms"), (*limits, "offset_mm"))
                for i, raw in enumerate(model._array(obj["terms"], path + ".terms")):
                    loc = f"{path}.terms[{i}]"
                    term = model._object(raw, loc)
                    model._fields(term, loc, ("dimension", "coefficient"))
                    terms[ref(term, "dimension", loc)] += number(
                        term["coefficient"], loc + ".coefficient"
                    )
            offset = number(obj.get("offset_mm", 0), path + ".offset_mm")
            low, high = (number(obj[k], path + "." + k) if k in obj else None for k in limits)
            if low is not None and high is not None and low > high:
                raise model.ModelError("invalid_limits", path, "Inverted acceptance limits")
            yield kind, _Chain(name, dict(terms), offset, low, high)


def _end(origin, slopes, upper):
    chosen = {key: int((v > 0) if upper else (v < 0)) for key, v in slopes.items()}
    return origin + sum(v for key, v in slopes.items() if chosen[key]), chosen


def _interval(chain, inputs):
    # At fixed temperature, each bounded source enters affinely. At fixed
    # deviations the expression is affine in temperature. Two slices suffice.
    cold = chain.coefficients(inputs, inputs.cold)
    hot = chain.coefficients(inputs, inputs.hot)
    ends = []
    for upper in (False, True):
        lo = _end(*cold, upper)
        hi = _end(*hot, upper)
        use_hot = hi[0] > lo[0] if upper else hi[0] < lo[0]
        value, source = hi if use_hot else lo
        witness = {"sources": source}
        if inputs.thermal:
            witness["temperature_c"] = float(inputs.hot if use_hot else inputs.cold)
        ends.append((value, witness))
    spans = {key: max(abs(cold[1][key]), abs(hot[1][key])) for key in cold[1]}
    if inputs.hot != inputs.cold:
        diff = {key: hot[1][key] - cold[1][key] for key in cold[1]}
        spans[TEMP] = max(abs(_end(hot[0] - cold[0], diff, upper)[0]) for upper in (False, True))
    ranking = [
        {"source": k, "max_swing_mm": finite(v, chain.name)}
        for k, v in sorted(spans.items(), key=lambda item: (-item[1], item[0]))
    ]
    return *ends, ranking


def _fit_type(low, high):
    if low == high == 0:
        return "line_to_line"
    if low >= 0:
        return "clearance"
    if high <= 0:
        return "interference"
    return "transition"


def _show(kind, chain, inputs, nominal):
    (low, a), (high, b), sensitivity = _interval(chain, inputs)
    result = {
        "id": chain.name,
        "nominal_mm": finite(chain.value(nominal), chain.name),
        "lower_mm": finite(low, chain.name),
        "upper_mm": finite(high, chain.name),
        "lower_case": a,
        "upper_case": b,
        "sensitivity": sensitivity,
        "status": chain.verdict(low, high),
    }
    if chain.minimum is not None:
        result["minimum_mm"] = float(chain.minimum)
    if chain.maximum is not None:
        result["maximum_mm"] = float(chain.maximum)
    if kind == "fits":
        result["fit"] = _fit_type(low, high)
        result["radial_limits_mm"] = [float(low / 2), float(high / 2)]
    return result


def _statistics(samples):
    return {
        "minimum_mm": min(samples),
        "maximum_mm": max(samples),
        "mean_mm": mean(samples),
        "population_stddev_mm": pstdev(samples),
    }


def _simulate(inputs, pairs, dimensions):
    # Keep exact fractions through the comparisons, even for a zero-width
    # acceptance interval formed by opposing contributions from a shared drive.
    n = inputs.samples
    work = len(inputs.dims) + sum(len(chain.terms) for chain, _ in pairs)
    if inputs.factor:
        work += len(inputs.sources) ** 2
    _count(n * work, "samples", 0, 2_000_000)
    measured = {key: [] for key in dimensions}
    observed = {chain.name: [] for chain, _ in pairs}
    failures = defaultdict(int)
    checked = any(row["status"] != "ok" for _, row in pairs)
    failed = 0
    for sample in inputs.draws():
        q = {k: Fraction(str(v)) for k, v in sample.items()}
        delta = inputs.cold + (inputs.hot - inputs.cold) * q.get(TEMP, 0) - inputs.ref
        values = {}
        for name, dim in inputs.dims.items():
            lo, hi = dim.ends(delta)
            u = q.get(dim.source, 0)
            values[name] = lo + (hi - lo) * (1 - u if dim.reverse else u)
            measured[name].append(float(values[name]))
        bad = False
        for chain, _ in pairs:
            value = chain.value(values)
            observed[chain.name].append(float(value))
            if chain.verdict(value, value) == "fail":
                failures[chain.name] += 1
                bad = True
        failed += bad
    for name, values in measured.items():
        dimensions[name]["sample"] = _statistics(values)
    for chain, result in pairs:
        result["sample"] = _statistics(observed[chain.name])
        if result["status"] != "ok":
            result["sample"]["pass_fraction"] = (n - failures[chain.name]) / n
    return {
        "samples": n,
        "seed": inputs.seed,
        "failures": failed if checked else None,
        "pass_fraction": (n - failed) / n if checked else None,
        "scope": "sampled_only",
    }


def analyze(doc, inputs, *, simulate):
    nominal = {key: dim.nominal for key, dim in inputs.dims.items()}
    dimensions = {}
    for key, dim in inputs.dims.items():
        lo, hi = dim.ends(inputs.cold - inputs.ref), dim.ends(inputs.hot - inputs.ref)
        dimensions[key] = {
            "nominal_mm": float(dim.nominal),
            "lower_mm": float(min(lo[0], hi[0])),
            "upper_mm": float(max(lo[1], hi[1])),
            "source": dim.source,
            "reverse": dim.reverse,
        }
    data = {"dimensions": dimensions, "fits": [], "stacks": [], "scope": "analytic_linear_chains"}
    pairs = []
    for kind, chain in _chains(doc, inputs):
        result = _show(kind, chain, inputs, nominal)
        data[kind].append(result)
        pairs.append((chain, result))
    states = {row["status"] for _, row in pairs}
    data["status"] = next((s for s in ("fail", "pass") if s in states), "ok")
    if inputs.samples and simulate:
        data["sample_summary"] = _simulate(inputs, pairs, dimensions)
    return data


def tolerance_report(spec: dict) -> dict:
    """Compute analytic operating limits. Optional Monte Carlo summarizes the same sources."""
    doc = model._document(
        spec, "", "os-mech/tolerances/1", ("dimensions",), (*COMMON, "fits", "stacks")
    )
    inputs = Inputs(doc)
    if not inputs.dims:
        raise model.ModelError("missing_dimension", "dimensions", "Expected at least one dimension")
    report = {
        "schema": "os-mech/tolerance-report/1",
        "units": "mm",
        "study_id": engine._identity(doc),
        **analyze(doc, inputs, simulate=True),
    }
    return {**report, "evidence_id": engine._identity(report)}
