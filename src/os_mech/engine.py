"""Build a single solid and check it against separate, fixed requirements."""

import hashlib
import json
import math
from dataclasses import dataclass, field
from importlib.metadata import version
from typing import Any

from . import model
from .interfaces import Query

# Conservative reporting guard near contact, not a bound on OCCT error.
CONTACT_GUARD_MM = 1e-6
# Maximum representation residual at a nominal join, in mm.
NOMINAL_RESIDUAL_MM = 1e-12
# Absolute cap for the analytic sphere/plane roundoff check alone.
SPHERE_PLANE_LIMIT_MM = 1e-12


def _identity(data: object) -> str:
    try:
        encoded = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False)
    except (TypeError, ValueError, RecursionError) as exc:
        raise model.ModelError("invalid_type", "$", "Expected finite JSON data") from exc
    return "sha256:" + hashlib.sha256(encoded.encode("ascii")).hexdigest()


def _versions() -> dict[str, str]:
    return {"os-mech": version("os-mech"), "cadquery-ocp-novtk": version("cadquery-ocp-novtk")}


def capabilities() -> dict:
    """Describe this installation without loading the native CAD backend."""
    from . import _operating_inputs, contacts, intervals, service, stations
    from ._advanced_fields import OPTIONAL
    from .samples import DOCUMENTS
    from .tasks import MAX_BYTES, MAX_STEPS, TASK, WORKFLOW, guides, task_index

    versions = _versions()
    return {
        "versions": versions,
        "kit": {
            "version": versions["os-mech"],
            "python": "os_mech.kit",
            "capabilities": ["os-mech", "kit", "capabilities"],
            "guide": ["os-mech", "kit", "guide", "skill"],
            "example": ["os-mech", "kit", "example", "fastener_group"],
            "tasks": [
                "fastener_group",
                "tapped_joint",
                "driver_access",
                "machining_access",
                "mass",
                "thermal_gap",
                "annotate",
            ],
        },
        "design": "os-mech/design/1",
        "requirements": "os-mech/requirements/1",
        "report": "os-mech/report/1",
        "units": "mm",
        "operations": {op: list(fields) for op, fields in model.OPERATIONS.items()},
        "optional_fields": {op: list(fields) for op, fields in OPTIONAL.items()},
        "project": "os-mech/project/1",
        "audit": "os-mech/audit/1",
        "imports": ["step", "brep"],
        "examples": {
            "documents": list(DOCUMENTS),
            "feature": "example FEATURE produces a design except brep, which needs import",
            "task": "example TASK produces a task or workflow",
        },
        "tasks": {
            "schema": TASK,
            "workflow": WORKFLOW,
            "max_steps": MAX_STEPS,
            "workflow_bytes": MAX_BYTES,
            "operations": task_index(),
            "guides": guides(),
            "discovery": ["describe OP", "guide TOPIC", "example NAME", "task REQUEST"],
        },
        "checks": ["clearance", "interface", "wall"],
        "rules": "os-mech/rules/1",
        "profiles": ["polygon", "line", "arc"],
        "section": "os-mech/section/1",
        "probe": "os-mech/material-intervals/1",
        "axial_profile": "os-mech/axial-profile/1",
        "paths": {
            "input": "os-mech/polyline-set/1",
            "report": "os-mech/path-report/1",
            "world_segments": "os-mech/probe-report/1",
            "roles": ["obstacle", "optical", "reference"],
            "verdicts": {"clear": "pass", "blocked": "fail", "unknown": "unknown"},
            "scope": "Supplied finite segments at one assembly pose",
        },
        "placement": {"optional_field": "frame", "axes": ["origin", "x", "z"]},
        "datums": ["plane", "cylinder"],
        "datum_selection": {"plane": "interior_point_mm", "cylinder": "axial_range_mm"},
        "machine_checks": {
            "check_contacts": {
                "report": contacts.SCHEMA,
                "max_pairs": contacts.MAX_PAIRS,
                "max_stations": contacts.MAX_STATIONS,
                "scope": "One pose and the specified pairs and samples",
            },
            "analyze_intervals": {
                "request": intervals.REQUEST_SCHEMA,
                "report": intervals.REPORT_SCHEMA,
                "metrics": list(intervals.METRICS),
                "limits": dict(intervals.LIMITS),
            },
            "check_group_motion": {
                "translation_proof": "straight",
                "seat_selector": "station_datums",
            },
            "check_service": {
                "request": service.SCHEMA,
                "report": service.REPORT,
                "max_steps": service.MAX_STEPS,
                "max_pairs": service.MAX_PAIRS,
            },
            "run_stations": {
                "request": stations.SCHEMA,
                "report": stations.REPORT,
                "max_stations": stations.MAX_STATIONS,
                "checks": sorted(stations._CHECKS),
            },
            "operating_envelope": {
                "request": _operating_inputs.STUDY,
                "report": "os-mech/operating-envelope-report/1",
                "max_trials": _operating_inputs.MAX_TRIALS,
                "max_cases": _operating_inputs.MAX_CASES,
                "max_path_samples": _operating_inputs.MAX_PATH_SAMPLES,
            },
        },
        "queries": [
            "inspect",
            "diff",
            "section",
            "probe",
            "axial-profile",
            "probes",
            "paths",
            "group-motion",
            "contacts",
            "intervals",
            "service",
            "stations",
            "operating-envelope",
            "gauges",
            "observe",
            "pick",
        ],
        "batch": {
            "schema": "os-mech/batch/1",
            "report": "os-mech/batch-report/1",
            "summary": "os-mech/batch-summary/1",
            "candidate_fields": ["id", "overrides"],
            "defaults": {
                "isolated": True,
                "max_features": 256,
                "timeout_s": 30.0,
                "max_output_bytes": 8388608,
            },
            "status_priority": ["error", "fail", "unknown", "pass", "not_run"],
        },
        "observation": {
            "schema": "os-mech/observation/1",
            "summary": "os-mech/observation-summary/1",
            "pick": "os-mech/pick/1",
            "subjects": ["part", "assembly"],
            "defaults": {"deflection_mm": 0.05, "angle_deg": 15},
        },
        "contact_guard_mm": CONTACT_GUARD_MM,
        "exports": ["step", "observation"],
        "assembly": {
            "schema": "os-mech/assembly/1",
            "requirements": "os-mech/assembly-requirements/1",
            "report": "os-mech/assembly-report/1",
            "group_motion": "os-mech/group-motion-report/1",
            "gauges": "os-mech/gauge-report/1",
            "joints": ["prismatic", "revolute"],
            "checks": ["clearance", "path"],
            "angles": "deg",
        },
        "scope": "headless solid design, assembly, engineering checks and bounded studies",
    }


def _sphere_plane_limit(scale: float) -> float:
    unit = math.ulp(scale)
    if scale < 1.0 or unit > SPHERE_PLANE_LIMIT_MM:
        return 0.0
    return min(64 * unit, SPHERE_PLANE_LIMIT_MM)


def _matches_section(size: float, signed: float, radius: float, limit: float) -> bool:
    # A point tangency can round to a tiny circular section. Check its
    # sagittal depth without subtracting nearly equal squared radii.
    return size == 0 or (
        -limit <= signed < 0
        and 0 < size <= math.sqrt(2 * radius * limit)
        and abs(signed + size**2 / (2 * radius + signed)) <= min(limit, 8 * math.ulp(radius))
    )


def _axis_precision(high, low):
    """Only the projected coordinates can contribute to support roundoff."""
    return min(1e-12, 64 * math.ulp(max(1.0, abs(high), abs(low))))


def _valid_contact(measurement: dict) -> bool:
    """Validate the additional evidence without loading the native backend."""

    def finite(value):
        try:
            model.finite_number(value, "contact_evidence")
        except model.ModelError:
            return False
        return True

    def vector(values, n):
        return type(values) is list and len(values) == n and all(map(finite, values))

    gap = measurement.get("gap_mm")
    overlap = measurement.get("interference_mm3")
    nearest = measurement.get("nearest_mm")
    data = measurement.get("contact_evidence")
    if (
        not finite(gap)
        or not 0 <= gap <= CONTACT_GUARD_MM
        or not finite(overlap)
        or overlap != 0
        or type(nearest) is not list
        or len(nearest) != 2
        or not all(vector(p, 3) for p in nearest)
        or abs(math.dist(*nearest) - gap) > CONTACT_GUARD_MM
        or type(data) is not dict
    ):
        return False
    method = data.get("method")
    if method == "sphere_plane":
        if data.keys() != {
            "method",
            "sphere_index",
            "sphere_center_mm",
            "radius_mm",
            "normal",
            "point_mm",
            "section_radius_mm",
            "signed_gap_mm",
            "limits_mm",
            "limit_mm",
            "scale_mm",
        }:
            return False
        side, centre, point = data["sphere_index"], data["sphere_center_mm"], data["point_mm"]
        normal, limits = data["normal"], data["limits_mm"]
        radius, circle = data["radius_mm"], data["section_radius_mm"]
        signed, limit, scale = data["signed_gap_mm"], data["limit_mm"], data["scale_mm"]
        if not (
            type(side) is int
            and side in (0, 1)
            and all(vector(p, 3) for p in (centre, point, normal))
            and vector(limits, 2)
            and all(map(finite, (radius, circle, signed, limit, scale)))
            and radius > 4 * CONTACT_GUARD_MM
            and max(map(math.ulp, (*centre, radius))) <= SPHERE_PLANE_LIMIT_MM
            and 0 < limit == _sphere_plane_limit(scale)
            and max(map(abs, point)) <= scale + limit
            and abs(math.hypot(*normal) - 1) <= 64 * math.ulp(1.0)
            and _matches_section(circle, signed, radius, limit)
        ):
            return False
        projection = [c - n * radius for c, n in zip(centre, normal, strict=True)]
        foot = [x - n * signed for x, n in zip(projection, normal, strict=True)]
        hi, lo = limits
        return (
            max(abs(hi), abs(lo), abs(hi - lo), abs(lo - signed), abs(signed), gap) <= limit
            and math.dist(point, foot) <= limit
            and math.dist(point, nearest[1 - side]) <= limit
            and math.dist(projection, nearest[side]) <= limit
            and abs(math.dist(*nearest) - gap) <= limit
        )
    if method == "common_interior":
        distances, guard = data.get("boundary_distances_mm"), data.get("guard_mm")
        return (
            data.keys() == {"method", "point_mm", "boundary_distances_mm", "guard_mm"}
            and vector(data["point_mm"], 3)
            and vector(distances, 2)
            and finite(guard)
            and min(distances) > guard >= CONTACT_GUARD_MM
            # Each reported nearest point lies on its own boundary. The
            # minimum shell distance cannot exceed the distance to that point.
            and all(
                math.isfinite(upper := math.dist(data["point_mm"], point))
                and distance <= upper + _axis_precision(distance, upper)
                for distance, point in zip(distances, nearest, strict=True)
            )
        )
    if method == "separating_axis":
        limits = data.get("limits_mm")
        if not (
            data.keys() == {"method", "axis", "limits_mm"}
            and data["axis"] in ("X", "Y", "Z")
            and vector(limits, 2)
            and 0 <= limits[1] - limits[0] <= gap + _axis_precision(*limits)
        ):
            return False
        index = "XYZ".index(data["axis"])
        low, high = sorted(p[index] for p in nearest)
        precision = _axis_precision(*limits)
        return low <= limits[0] + precision and high >= limits[1] - precision
    if method == "opposed_faces":
        counts, error = data.get("faces"), data.get("support_error_mm")
        return (
            data.keys() == {"method", "faces", "support_error_mm"}
            and type(counts) is dict
            and bool(counts)
            and counts.keys() <= {"plane", "cylinder", "sphere"}
            and all(type(n) is int and n > 0 for n in counts.values())
            and finite(error)
            and 0 <= error <= 1e-9
        )
    return (
        method == "unresolved"
        and data.keys() == {"method", "reason"}
        and type(data["reason"]) is str
        and bool(data["reason"])
    )


def _contact_candidate(check: dict) -> bool:
    """Only an independently supported zero-minimum check may enter a local recheck."""
    return (
        type(check) is dict
        and check.get("status") == "unknown"
        and check.get("reason") == "unresolved_contact"
        and type(check.get("minimum_mm")) in (int, float)
        and check.get("minimum_mm") == 0
        and "error" not in check
        and _valid_contact(check)
        and check["contact_evidence"]["method"]
        in ("separating_axis", "opposed_faces", "sphere_plane")
    )


def can_allow_contact(check: dict) -> bool:
    """Whether the supplied report alone supports a static contact permission."""
    return _contact_candidate(check) and (
        check["contact_evidence"].get("support_error_mm", 0.0) <= NOMINAL_RESIDUAL_MM
    )


def _verdict(measurement: dict, minimum: float) -> str:
    if measurement["interference_mm3"] > 0:
        return "interference"
    if (
        "contact_evidence" in measurement
        and _valid_contact(measurement)
        and measurement["contact_evidence"]["method"] == "common_interior"
    ):
        return "common_interior"
    if max(minimum, measurement["gap_mm"]) <= CONTACT_GUARD_MM:
        return "unresolved_contact"
    # Limit float comparison slack both relatively and absolutely. No allowance at zero.
    if minimum - measurement["gap_mm"] > min(1e-9, minimum * 1e-12):
        return "insufficient_gap"
    return "clear"


def _check(shape: Any, check: dict) -> dict:
    from . import _kernel

    minimum = check["minimum_mm"]
    record = {"id": check["id"], "kind": check["kind"], "minimum_mm": minimum}
    try:
        obstacle = _kernel.build(check["against"])
        measurement = _kernel.measure(shape, obstacle)
    except _kernel.KernelError as exc:
        return {
            **record,
            "status": "unknown",
            "error": {"code": exc.code, "feature": exc.feature, "message": str(exc)},
        }
    return _clearance_result(record, measurement)


def _placed_result(measurement: dict, minimum: float, noise: float) -> dict:
    """Use the same evidence margins for motion, static pairs, gauges and regions."""
    reason = _verdict(measurement, minimum)
    if reason == "common_interior":
        proof = measurement["contact_evidence"]
        margin = min(proof["boundary_distances_mm"]) - proof["guard_mm"]
        if not 0 <= noise < margin:
            reason = "placement_precision"
    elif reason == "unresolved_contact" and _valid_contact(measurement):
        proof = measurement["contact_evidence"]
        # The sum covers two pose chains, each contributing one support.
        if proof["method"] == "sphere_plane" and not 0 <= noise <= 2 * proof["limit_mm"]:
            reason = "placement_precision"
    elif (
        reason == "clear" and noise > CONTACT_GUARD_MM and measurement["gap_mm"] - minimum <= noise
    ):
        reason = "placement_precision"
    status = {
        "clear": "pass",
        "unresolved_contact": "unknown",
        "placement_precision": "unknown",
    }.get(reason, "fail")
    return {**measurement, "status": status, "reason": reason}


def _clearance_result(record: dict, measurement: dict, *, noise: float = 0.0) -> dict:
    return {**record, **_placed_result(measurement, record["minimum_mm"], noise)}


@dataclass(frozen=True, slots=True)
class Part:
    """A built solid. Use build() to construct one from a design."""

    _shape: Any = field(repr=False)
    _design: dict = field(repr=False)
    volume_mm3: float

    @property
    def design_id(self) -> str:
        """Identify the resolved geometry request independently of its checks."""
        return _identity(self._design)

    def inspect(self) -> dict:
        """Describe the final solid. Face order is local to this query."""
        query = Query(self._shape, self._design.get("datums", {}))
        return {**self._report(None, query), **query.describe()}

    def step_bytes(self) -> bytes:
        """Return STEP exchange data for this solid, independent of any acceptance policy."""
        from . import _kernel

        return _kernel.step_bytes(self._shape)

    def report(self, requirements: dict | None = None) -> dict:
        """Measure all requested checks, keeping failures and unresolved checks distinct."""
        return self._report(requirements)

    def _report(self, requirements: dict | None, query: Query | None = None) -> dict:
        checks = []
        datums = self._design.get("datums", {})
        if datums and query is None:
            query = Query(self._shape, datums)
        criteria_id = None
        pack = {}
        if requirements is not None:
            criteria = model.resolve_requirements(requirements)
            criteria_id = _identity(criteria)
            if criteria["schema"] == "os-mech/rules/1":
                pack["rules"] = {key: value for key, value in criteria.items() if key != "checks"}
            for check in criteria["checks"]:
                if check["kind"] == "interface":
                    if query is None:
                        query = Query(self._shape, datums)
                    checks.append(query.check(check))
                elif check["kind"] == "wall":
                    from .rules import wall_check

                    checks.append(wall_check(self, check))
                else:
                    checks.append(_check(self._shape, check))
        statuses = {c["status"] for c in checks}
        status = next((s for s in ("fail", "unknown", "pass") if s in statuses), "not_run")
        return {
            "schema": "os-mech/report/1",
            "versions": _versions(),
            "status": status,
            "design_id": self.design_id,
            "requirements_id": criteria_id,
            "result": self._design["result"],
            "parameters": self._design["parameters"].copy(),
            "volume_mm3": self.volume_mm3,
            "checks": checks,
            **pack,
            **({"datums": query.inspect()} if datums else {}),
        }


def build(design: dict, *, overrides: dict | None = None) -> Part:
    """Resolve a candidate without mutating its source, then evaluate its feature sequence."""
    resolved = model.resolve(design, overrides)
    from . import _kernel

    shape = _kernel.build(resolved)
    return Part(shape, resolved, _kernel.volume(shape))
