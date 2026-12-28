"""Sparse first derivatives for the sketch and assembly residual functions."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(slots=True)
class Dual:
    value: float
    # Each derivative travels with the sum of magnitudes of its contributions.
    # This distinguishes cancellation from a physically small scale factor.
    partials: dict[int, tuple[float, float]]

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
        return _combine(self.value * real(other), (self, real(other)), (other, self.value))

    __rmul__ = __mul__

    def __truediv__(self, other):
        denominator = real(other)
        result = self.value / denominator
        return _combine(result, (self, 1 / denominator), (other, -result / denominator))

    def __rtruediv__(self, other):
        result = real(other) / self.value
        return _combine(result, (other, 1 / self.value), (self, -result / self.value))

    def __abs__(self):
        if self.value == 0:
            return 0.0  # Symmetric derivative at the cusp.
        return self if self.value > 0 else -self


def real(x: float | Dual) -> float:
    return x.value if isinstance(x, Dual) else x


def _combine(value: float, *terms: tuple[float | Dual, float]) -> float | Dual:
    partials = {}
    for item, factor in terms:
        if isinstance(item, Dual) and factor:
            for index, (slope, scale) in item.partials.items():
                s, m = partials.get(index, (0.0, 0.0))
                partials[index] = (s + factor * slope, m + abs(factor) * scale)
    return Dual(value, partials) if partials else value


def variables(x: list[float]) -> list[Dual]:
    return [Dual(value, {i: (1.0, 1.0)}) for i, value in enumerate(x)]


def row(value: float | Dual, width: int) -> list[float]:
    result = [0.0] * width
    if isinstance(value, Dual):
        for index, (slope, scale) in value.partials.items():
            if not math.isfinite(slope) or not math.isfinite(scale):
                raise ArithmeticError("Nonfinite derivative")
            # Filter arithmetic cancellation before rank normalization. A joint
            # with a very small but unopposed gain retains its full sensitivity.
            if abs(slope) > 128 * math.ulp(1.0) * scale:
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
    return _combine(length, *((v, real(v) / length) for v in values))


def dist(a, b):
    return hypot(*(x - y for x, y in zip(a, b, strict=True)))


def degrees(y, x):
    """Signed direction of (x, y) in degrees, differentiated on a local branch."""
    u, v = real(x), real(y)
    radius = math.hypot(u, v)
    angle = math.degrees(math.atan2(v, u))
    if not radius:
        return angle
    return _combine(
        angle,
        (x, -math.degrees(v / radius) / radius),
        (y, math.degrees(u / radius) / radius),
    )


def remainder(angle, period):
    return _combine(math.remainder(real(angle), period), (angle, 1))
