"""Local stock bounds shared by rigid occurrences and successive assembly poses."""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import cached_property

from . import engine
from .errors import KernelError

# Keep both the gauge and its accepted paths well away from the contact guard.
_MARGIN = 0.0005
_SEED = 0.01


@dataclass(frozen=True)
class Bore:
    radius: float
    gap: float
    seed_gap: float
    low: float
    high: float

    def evidence(self) -> dict:
        return {
            "axis": "local_z",
            "z_mm": [self.low, self.high],
            "seed_radius_mm": _SEED,
            "seed_gap_mm": self.seed_gap,
            "radius_mm": self.radius,
            "gap_mm": self.gap,
        }

    def contains(self, a, b) -> bool:
        # Restrict to the finite segment inside the padded stock Z slab. The
        # radius is convex along any straight line, so both ends suffice.
        start, end = 0.0, 1.0
        dz = b[2] - a[2]
        if abs(dz) > _MARGIN:
            left = (self.low - _MARGIN - a[2]) / dz
            right = (self.high + _MARGIN - a[2]) / dz
            start = max(start, min(left, right))
            end = min(end, max(left, right))
            if start > end:
                return False
        for t in (start, end):
            x = a[0] + t * (b[0] - a[0])
            y = a[1] + t * (b[1] - a[1])
            if math.hypot(x, y) >= self.radius - 2 * engine.CONTACT_GUARD_MM:
                return False
        return True


@dataclass(frozen=True)
class Stock:
    part: engine.Part
    low: tuple
    high: tuple

    def _gauge_gap(self, radius: float) -> float:
        from . import _kernel

        pin = engine.build(
            {
                "schema": "os-mech/design/1",
                "units": "mm",
                "features": [
                    {
                        "id": "gauge",
                        "op": "cylinder",
                        "origin": [0, 0, self.low[2] - 1],
                        "radius": radius,
                        "height": self.high[2] - self.low[2] + 2,
                    }
                ],
                "result": "gauge",
            }
        )
        result = _kernel.measure(self.part._shape, pin._shape)
        return result["gap_mm"] if result["interference_mm3"] == 0 else 0.0

    @cached_property
    def bore(self) -> Bore | None:
        # A pilot cylinder proposes a through-bore radius. Independently
        # check the larger cylinder against the actual solid, including any
        # shoulders, crossbars or tilted features. Never trust a feature name.
        if max(self.low[:2]) >= 0 or min(self.high[:2]) <= 0:
            return None
        try:
            seed_gap = self._gauge_gap(_SEED)
            if not math.isfinite(seed_gap) or seed_gap <= 3 * _MARGIN:
                return None
            radius = _SEED + seed_gap - _MARGIN
            gap = self._gauge_gap(radius)
        except KernelError:
            return None
        if math.isfinite(gap) and gap > _MARGIN / 2:
            return Bore(radius, gap, seed_gap, self.low[2], self.high[2])
        return None


def stock_for(scene, part: str) -> Stock:
    """Keep only part-local evidence on the immutable assembly, never a world pose."""
    from ._surfaces import bounds

    cache = vars(scene).setdefault("_probe_stock", {})
    if part not in cache:
        obj = scene._parts[part]
        box = bounds(obj._shape)
        cache[part] = Stock(obj, tuple(box["min"]), tuple(box["max"]))
    return cache[part]
