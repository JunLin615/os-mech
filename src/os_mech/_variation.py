"""Bounded manufacturing sources shared by analytic and rebuilt studies."""

from __future__ import annotations

import math
from dataclasses import dataclass
from fractions import Fraction
from itertools import product
from random import Random
from statistics import NormalDist

from . import model
from .motion import _count

COMMON = ("materials", "temperature", "distributions", "correlations", "samples", "seed")
TEMP = "temperature_c"
_NORMAL = NormalDist()


def number(value, path):
    """Use the round-trip decimal spelling for exact dimensional chain arithmetic."""
    return Fraction(str(model._literal(value, path)))


def finite(value, path):
    try:
        return model._literal(float(value), path)
    except OverflowError as exc:
        raise model.ModelError("invalid_number", path, "Result exceeds numeric range") from exc


def flag(value, path):
    if type(value) is not bool:
        raise model.ModelError("invalid_type", path, "Expected true or false")
    return value


def entries(obj, key):
    if key in obj:
        for i, raw in enumerate(model._array(obj[key], key)):
            path = f"{key}[{i}]"
            yield path, model._object(raw, path)


@dataclass(frozen=True)
class Dimension:
    nominal: Fraction
    low: Fraction
    high: Fraction
    source: str
    reverse: bool
    alpha: Fraction

    def ends(self, delta_c):
        scale = 1 + self.alpha * delta_c
        return self.low * scale, self.high * scale


def _dimension(name, raw, parameters, materials):
    path = "dimensions." + name
    model._name(name, path)
    obj = model._object(raw, path)
    required = ("minus_mm", "plus_mm") + (("nominal_mm",) if parameters is None else ())
    model._fields(obj, path, required, ("source", "reverse", "material"))
    if parameters is None:
        nominal = number(obj["nominal_mm"], path + ".nominal_mm")
    else:
        if name not in parameters:
            raise model.ModelError("unknown_parameter", path, "Expected an independent drive")
        if type(parameters[name]) is dict:
            raise model.ModelError("derived_parameter", path, "Vary the inputs to this expression")
        nominal = number(parameters[name], path)
    minus, plus = (number(obj[k], f"{path}.{k}") for k in ("minus_mm", "plus_mm"))
    if min(minus, plus) < 0:
        raise model.ModelError("invalid_limits", path, "Use nonnegative deviation magnitudes")
    lo, hi = nominal - minus, nominal + plus
    if (finite(lo, path) == float(nominal) and minus) or (
        finite(hi, path) == float(nominal) and plus
    ):
        raise model.ModelError("precision", path, "Deviation cannot be resolved at this scale")
    source = model._name(obj.get("source", name), path + ".source")
    if source == TEMP:
        raise model.ModelError("invalid_id", path + ".source", f"{TEMP} is reserved")
    reverse = flag(obj.get("reverse", False), path + ".reverse")
    alpha = Fraction(0)
    if "material" in obj:
        key = model._name(obj["material"], path + ".material")
        if key not in materials:
            raise model.ModelError("unknown_material", path + ".material", "Missing expansion data")
        alpha = materials[key]
    return Dimension(nominal, lo, hi, source, reverse, alpha)


def _thermal(doc):
    materials = {}
    for key, obj in model._object(doc.get("materials", {}), "materials").items():
        path = "materials." + key
        model._name(key, path)
        model._fields(model._object(obj, path), path, ("alpha_ppm_per_k",))
        materials[key] = number(obj["alpha_ppm_per_k"], path + ".alpha_ppm_per_k") / 1_000_000
    if not materials and "temperature" not in doc:
        return {}, (Fraction(0),) * 3
    obj = model._object(model._required(doc, "temperature", ""), "temperature")
    keys = ("reference_c", "minimum_c", "maximum_c")
    model._fields(obj, "temperature", keys)
    ref, lo, hi = (number(obj[k], "temperature." + k) for k in keys)
    if lo > hi or min(ref, lo) < Fraction("-273.15"):
        raise model.ModelError("invalid_limits", "temperature", "Invalid Celsius interval")
    return materials, (ref, lo, hi)


def _distribution(raw, path):
    obj = model._object(raw, path)
    kind = model._required(obj, "kind", path)
    if kind == "uniform":
        model._fields(obj, path, ("kind",))
        return lambda u: u
    if kind == "triangular":
        model._fields(obj, path, ("kind",), ("mode",))
        mode = model._literal(obj.get("mode", 0.5), path + ".mode")
        if not 0 <= mode <= 1:
            raise model.ModelError("invalid_limits", path + ".mode", "Expected mode in [0,1]")
        return lambda u: math.sqrt(u * mode) if u < mode else 1 - math.sqrt((1 - u) * (1 - mode))
    if kind == "truncated_normal":
        model._fields(obj, path, ("kind",), ("mean", "sigma"))
        mean = model._literal(obj.get("mean", 0.5), path + ".mean")
        sigma = model._literal(obj.get("sigma", 1 / 6), path + ".sigma")
        if not 0 <= mean <= 1 or sigma <= 0:
            raise model.ModelError("invalid_limits", path, "Expected mean in [0,1], positive sigma")
        dist = NormalDist(mean, sigma)
        a, b = dist.cdf(0.0), dist.cdf(1.0)
        if b - a < 1e-10:
            raise model.ModelError("precision", path, "Truncated probability cannot be resolved")

        def quantile(u):
            p = a + u * (b - a)
            if p <= a:
                return 0.0
            if p >= b:
                return 1.0
            return max(0.0, min(1.0, dist.inv_cdf(p)))

        return quantile
    raise model.ModelError("unsupported_distribution", path + ".kind", "Unknown distribution")


def _factor(doc, sources):
    """Cholesky factor for a Gaussian copula. Perfect dependence uses shared sources."""
    if "correlations" not in doc:
        return None
    n = len(sources)
    rows = [[0.0] * (i + 1) for i in range(n)]
    seen = set()
    for path, item in entries(doc, "correlations"):
        model._fields(item, path, ("left", "right", "rho"))
        pair = []
        for key in ("left", "right"):
            name = model._name(item[key], path + "." + key)
            if name not in sources:
                raise model.ModelError("unknown_source", path + "." + key, "No varying source")
            pair.append(sources.index(name))
        i, j = sorted(pair, reverse=True)
        if i == j or (i, j) in seen:
            raise model.ModelError("invalid_pair", path, "Expected two distinct sources once")
        seen.add((i, j))
        rho = model._literal(item["rho"], path + ".rho")
        if abs(rho) >= 1:
            raise model.ModelError("invalid_limits", path + ".rho", "Use a shared source for ±1")
        rows[i][j] = rho
    for i, row in enumerate(rows):
        for j in range(i):
            residual = row[j] - math.fsum(row[k] * rows[j][k] for k in range(j))
            row[j] = residual / rows[j][j]
        d = 1 - math.fsum(x * x for x in row[:i])
        if d <= 1e-14:
            raise model.ModelError(
                "invalid_correlation", "correlations", "Expected positive definite matrix"
            )
        row[i] = math.sqrt(d)
    return rows


class Inputs:
    def __init__(self, doc, parameters=None):
        materials, thermal = _thermal(doc)
        self.ref, self.cold, self.hot = thermal
        self.thermal = "temperature" in doc
        raw = model._object(doc["dimensions"], "dimensions")
        _count(len(raw), "dimensions", 0, 128)
        self.dims = {k: _dimension(k, raw[k], parameters, materials) for k in sorted(raw)}
        # Fractions preserve exact dimensional sums but lose the sign of zero.
        # Keep it when a rebuilt drive with a zero nominal is unchanged.
        self._negative_zero = {
            k
            for k, d in self.dims.items()
            if not d.nominal
            and math.copysign(1, parameters[k] if parameters is not None else raw[k]["nominal_mm"])
            < 0
        }
        if self.thermal and not any("material" in dim for dim in raw.values()):
            raise model.ModelError(
                "unused_temperature", "temperature", "Assign a material to at least one dimension"
            )
        sources = set()
        for name, d in self.dims.items():
            if d.low != d.high:
                sources.add(d.source)
            for temp in (self.cold, self.hot):
                if 1 + d.alpha * (temp - self.ref) <= 0:
                    raise model.ModelError(
                        "invalid_limits", "temperature", "Nonpositive thermal scale"
                    )
                for value in d.ends(temp - self.ref):
                    finite(value, "dimensions." + name)
        if self.cold != self.hot:
            sources.add(TEMP)
        self.sources = sorted(sources)
        self.seed = _count(doc.get("seed", 0), "seed", 0, 2**63 - 1)
        self.samples = _count(doc.get("samples", 0), "samples", 0, 100_000)
        if self.samples and not self.sources:
            raise model.ModelError("no_variation", "samples", "No varying source to sample")
        self.quantiles = {}
        for name, obj in model._object(doc.get("distributions", {}), "distributions").items():
            path = "distributions." + name
            if name not in sources:
                raise model.ModelError("unknown_source", path, "No varying source")
            self.quantiles[name] = _distribution(obj, path)
        self.factor = _factor(doc, self.sources)

    def corners(self):
        for values in product((0.0, 1.0), repeat=len(self.sources)):
            yield dict(zip(self.sources, values, strict=True))

    def draws(self):
        rng = Random(self.seed)
        for _ in range(self.samples):
            u = [rng.random() for _ in self.sources]
            if self.factor:
                z = [_NORMAL.inv_cdf(max(v, 2**-53)) for v in u]
                u = [
                    _NORMAL.cdf(math.fsum(a * z[k] for k, a in enumerate(row)))
                    for row in self.factor
                ]
            yield {
                name: self.quantiles[name](v) if name in self.quantiles else v
                for name, v in zip(self.sources, u, strict=True)
            }

    def exact(self, ratios):
        """Realize identical physical inputs for both analysis and CAD replay."""
        q = {k: Fraction(str(v)) for k, v in ratios.items()}
        temp = self.cold + (self.hot - self.cold) * q.get(TEMP, 0)
        values = {}
        for name, dim in self.dims.items():
            ratio = q.get(dim.source, 0)
            lo, hi = dim.ends(temp - self.ref)
            values[name] = lo + (hi - lo) * (1 - ratio if dim.reverse else ratio)
        return values, temp

    def realize(self, ratios):
        values, temp = self.exact(ratios)
        realized = {
            k: -0.0 if not v and k in self._negative_zero else float(v) for k, v in values.items()
        }
        return realized, float(temp) if self.thermal else None
