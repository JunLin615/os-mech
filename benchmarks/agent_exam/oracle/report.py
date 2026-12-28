"""Small fail-closed measurement ledger shared by the seven examinations."""

import math
from dataclasses import dataclass, field

from .geometry import AREA, EPS, VOL, Uncertain, common, contact_area, cut, gap, volume


@dataclass
class Report:
    checks: dict = field(default_factory=dict)

    @property
    def status(self):
        states = {check["status"] for check in self.checks.values()}
        if "fail" in states:
            return "fail"
        return "pass" if states == {"pass"} else "unresolved"

    def record(self, name, ok, **details):
        if name in self.checks:
            raise Uncertain(f"Duplicate measurement {name}")
        status = "unresolved" if ok is None else ("pass" if ok else "fail")
        self.checks[name] = {"status": status, **details}
        return ok

    def near(self, name, observed, expected, tol=EPS, **details):
        return self.record(
            name,
            abs(observed - expected) <= tol,
            observed=observed,
            expected=expected,
            tolerance=tol,
            **details,
        )

    def minimum(self, name, observed, limit, **details):
        return self.record(
            name, observed >= limit - EPS, observed=observed, minimum=limit, **details
        )

    def same(self, name, observed, expected):
        # Signed mass agreement can hide a moved feature, even a complete reversal.
        added = volume(cut(observed, expected))
        lost = volume(cut(expected, observed))
        a, b = volume(observed), volume(expected)
        consistent = abs((a - b) - (added - lost)) <= max(1e-3, 1e-7 * max(a, b))
        return self.record(
            name,
            (max(added, lost, abs(a - b)) <= VOL) if consistent else None,
            mass_balance_consistent=consistent,
            volume_mm3=a,
            reference_mm3=b,
            excess_mm3=added,
            missing_mm3=lost,
        )

    def clearance(self, name, moving, fixed, minimum, **details):
        distance = gap(moving, fixed)
        overlap = volume(common(moving, fixed))
        return self.record(
            name,
            distance >= minimum - EPS and overlap <= VOL,
            gap_mm=distance,
            minimum_mm=minimum,
            intersection_mm3=overlap,
            **details,
        )

    def contact(self, name, a, b, axis, plane, target):
        observed = contact_area(a, b, axis, plane)
        overlap = volume(common(a, b))
        distance = gap(a, b)
        return self.record(
            name,
            distance <= EPS and overlap <= VOL and abs(observed - target) <= AREA,
            gap_mm=distance,
            intersection_mm3=overlap,
            area_mm2=observed,
            expected_area_mm2=target,
            plane_mm=plane,
            axis="xyz"[axis],
        )

    def vector(self, name, observed, expected, tol=EPS):
        return self.record(
            name,
            math.dist(observed, expected) <= tol,
            observed=observed,
            expected=expected,
            tolerance=tol,
        )
