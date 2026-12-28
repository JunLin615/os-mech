"""Sparse first derivatives for the sketch and assembly residual functions."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(slots=True)
class Dual:
    value: float
    # Each derivative travels with a roundoff allowance in derivative units.
    # A small unopposed gain has a proportionately small allowance.
    partials: dict[int, tuple[float, float]]
    # For a transported coordinate, also retain the uncertainty of its value.
    # That value can later multiply a genuine velocity in a dot/cross product.
    error: float = 0.0

    def __add__(self, other):
        return _combine(self.value + real(other), (self, 1), (other, 1))

    __radd__ = __add__

    def __sub__(self, other):
        return _combine(self.value - real(other), (self, 1), (other, -1))

    def __rsub__(self, other):
        return _combine(real(other) - self.value, (other, 1), (self, -1))

    def __neg__(self):
        return _combine(-self.value, (self, -1))

    def __mul__(self, other):
        return _combine(
            self.value * real(other),
            (self, real(other), _error(other)),
            (other, self.value, self.error),
        )

    __rmul__ = __mul__

    def __truediv__(self, other):
        return _divide(self, other)

    def __rtruediv__(self, other):
        return _divide(other, self)

    def __abs__(self):
        if self.value == 0:
            return 0.0  # Symmetric derivative at the cusp.
        return self if self.value > 0 else -self


def real(x: float | Dual) -> float:
    return x.value if isinstance(x, Dual) else x


def _error(x: float | Dual) -> float:
    return x.error if isinstance(x, Dual) else 0.0


def coordinate(x: float) -> Dual:
    """Carry input spacing through only those operations using this coordinate."""
    return Dual(x, {}, math.ulp(x))


def _divide(a, b):
    denominator = real(b)
    result = real(a) / denominator
    divisor = abs(denominator)
    relative = _error(b) / divisor
    return _combine(
        result,
        (a, 1 / denominator, relative / divisor),
        (b, -result / denominator, (_error(a) / divisor + 2 * abs(result) * relative) / divisor),
    )


def _combine(value: float, *terms: tuple) -> float | Dual:
    """Chain rule with a first-order error estimate for each coefficient."""
    partials = {}
    error = 0.0
    for term in terms:
        item, factor = term[:2]
        if not isinstance(item, Dual):
            continue
        spread = term[2] if len(term) == 3 else 0.0
        error += abs(factor) * item.error
        for index, (slope, noise) in item.partials.items():
            s, n = partials.get(index, (0.0, 0.0))
            partials[index] = (
                s + factor * slope,
                n + abs(factor) * noise + abs(slope) * spread,
            )
    if error:
        error += math.ulp(value)
    return Dual(value, partials, error) if partials or error else value


def variables(x: list[float]) -> list[Dual]:
    return [Dual(value, {i: (1.0, 128 * math.ulp(1.0))}) for i, value in enumerate(x)]


def resolved(value: float | Dual) -> float | Dual:
    """Remove cancelled components before a rotation mixes orthogonal axes."""
    if not isinstance(value, Dual):
        return value
    keep = {}
    for index, (slope, noise) in value.partials.items():
        if not math.isfinite(slope) or not math.isfinite(noise):
            raise ArithmeticError("Nonfinite derivative")
        if abs(slope) > noise:
            keep[index] = slope, noise
    return Dual(value.value, keep, value.error) if keep or value.error else value.value


class Gradient(list[float]):
    """One Jacobian row with a sparse error estimate for each derivative."""

    __slots__ = ("uncertainty",)

    uncertainty: dict[int, float]


def row(value: float | Dual, width: int) -> Gradient:
    result = Gradient([0.0] * width)
    result.uncertainty = {}
    if isinstance(value, Dual):
        # For a component rounded to zero, retain the size of the discarded
        # contribution. An exactly cancelled term adds no directional noise.
        result.uncertainty = {
            i: min(abs(slope), noise) for i, (slope, noise) in value.partials.items()
        }
    value = resolved(value)
    if isinstance(value, Dual):
        for index, (slope, _) in value.partials.items():
            result[index] = slope
        if not math.isfinite(math.hypot(*result)):
            raise ArithmeticError("Nonfinite derivative norm")
    return result


def fsum(values):
    items = tuple(values)
    return _combine(math.fsum(map(real, items)), *((item, 1) for item in items))


def hypot(*values):
    length = math.hypot(*map(real, values))
    if length == 0:
        return 0.0
    relative = math.hypot(*map(_error, values)) / length
    return _combine(
        length,
        *(
            (v, real(v) / length, _error(v) / length + abs(real(v) / length) * relative)
            for v in values
        ),
    )


def dist(a, b):
    return hypot(*(x - y for x, y in zip(a, b, strict=True)))


def degrees(y, x):
    """Signed direction of (x, y) in degrees, differentiated on a local branch."""
    u, v = real(x), real(y)
    radius = math.hypot(u, v)
    angle = math.degrees(math.atan2(v, u))
    if not radius:
        return angle
    relative = math.hypot(_error(x), _error(y)) / radius

    def coefficient_error(component):
        return (
            math.degrees((_error(component) + 2 * abs(real(component)) * relative) / radius)
            / radius
        )

    return _combine(
        angle,
        (x, -math.degrees(v / radius) / radius, coefficient_error(y)),
        (y, math.degrees(u / radius) / radius, coefficient_error(x)),
    )


def remainder(angle, period):
    return _combine(math.remainder(real(angle), period), (angle, 1))
