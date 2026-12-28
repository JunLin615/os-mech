"""Build a single solid and check it against separate, fixed requirements."""

import hashlib
import json
from dataclasses import dataclass, field
from importlib.metadata import version
from typing import Any

from . import model
from .interfaces import Query

# Conservative reporting guard near contact, not a bound on OCCT error.
CONTACT_GUARD_MM = 1e-6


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
    from ._advanced_fields import OPTIONAL
    from .samples import DOCUMENTS
    from .tasks import MAX_BYTES, MAX_STEPS, TASK, WORKFLOW, guides, task_index

    return {
        "versions": _versions(),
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
        "queries": [
            "inspect",
            "diff",
            "section",
            "probe",
            "axial-profile",
            "probes",
            "paths",
            "group-motion",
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


def _verdict(measurement: dict, minimum: float) -> str:
    if measurement["interference_mm3"] > 0:
        return "interference"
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


def _clearance_result(record: dict, measurement: dict) -> dict:
    reason = _verdict(measurement, record["minimum_mm"])
    return {
        **record,
        **measurement,
        "reason": reason,
        "status": {"clear": "pass", "unresolved_contact": "unknown"}.get(reason, "fail"),
    }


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
