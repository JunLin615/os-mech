"""Compare evaluated designs and try edits against fixed external requirements."""

from copy import deepcopy
from dataclasses import dataclass

from .engine import Part, build
from .errors import KernelError
from .model import ModelError, normalize_numbers, resolve_requirements
from .solids import dependencies


def _changes(old: dict, new: dict) -> dict:
    return {
        key: {"before": old.get(key), "after": new.get(key)}
        for key in sorted(old.keys() | new.keys())
        if old.get(key) != new.get(key)
    }


def _features(before: list[dict], after: list[dict]) -> tuple[dict, list[str]]:
    old = {f["id"]: f for f in before}
    new = {f["id"]: f for f in after}
    added = [name for name in new if name not in old]
    removed = [name for name in old if name not in new]
    changed = {
        name: _changes(old[name], feature)
        for name, feature in new.items()
        if name in old and old[name] != feature
    }
    # Each feature can only depend on earlier nodes. Walk both graphs so rewiring
    # and removal cannot discard dependencies in the previous design.
    affected = set(added) | set(removed) | set(changed)
    for graph in (old, new):
        for name, node in graph.items():
            if any(key in affected for key in dependencies(node).values()):
                affected.add(name)
    changes = {"added": added, "removed": removed, "changed": changed}
    if [key for key in old if key in new] != [key for key in new if key in old]:
        changes["order"] = {"before": list(old), "after": list(new)}
    return changes, [name for name in new if name in affected] + removed


def _compare(before: Part, after: Part, previous: dict, current: dict) -> dict:
    from ._changes import difference

    old, new = before._design, after._design
    features, affected = _features(old["features"], new["features"])
    volumes, material = difference(before._shape, after._shape, before.volume_mm3, after.volume_mm3)
    checks = _changes(
        {c["id"]: c for c in previous["checks"]}, {c["id"]: c for c in current["checks"]}
    )
    return deepcopy(
        {
            "schema": "os-mech/diff/1",
            "versions": current["versions"],
            "before_id": previous["design_id"],
            "after_id": current["design_id"],
            "requirements_id": current["requirements_id"],
            "before_status": previous["status"],
            "status": current["status"],
            "result": {"before": old["result"], "after": new["result"]},
            "parameters": _changes(old["parameters"], new["parameters"]),
            "frames": _changes(old.get("frames", {}), new.get("frames", {})),
            "features": features,
            "affected_features": affected,
            "volume_mm3": volumes,
            "material": material,
            "datums": _changes(previous.get("datums", {}), current.get("datums", {})),
            "checks": checks,
        }
    )


def compare(before: Part, after: Part, requirements: dict | None = None) -> dict:
    """Measure both parts against the same criteria and compare their resolved geometry."""
    return _compare(before, after, before.report(requirements), after.report(requirements))


def _rejection(report: dict) -> dict | None:
    unresolved = {
        name: datum["status"]
        for name, datum in report.get("datums", {}).items()
        if datum["status"] != "resolved"
    }
    if unresolved:
        return {
            "code": "unresolved_datums",
            "message": "Every declared datum must resolve uniquely",
            "datums": unresolved,
        }
    if report["status"] not in ("pass", "not_run"):
        return {
            "code": "verification_failed" if report["status"] == "fail" else "verification_unknown",
            "message": "The candidate did not pass all required checks",
        }
    return None


@dataclass(frozen=True, slots=True, eq=False, repr=False)
class Revision:
    """An immutable attempt. Create with revision() and branch with edit()."""

    part: Part | None
    _design: dict
    _requirements: dict | None
    _report: dict | None = None
    _candidate_report: dict | None = None
    _diff: dict | None = None
    _error: dict | None = None

    @property
    def accepted(self) -> bool:
        """Whether this attempt became the new baseline."""
        return self.part is not None and self._error is None

    @property
    def design(self) -> dict:
        """Editable source for the next attempt, including earlier accepted overrides."""
        return deepcopy(self._design)

    @property
    def report(self) -> dict | None:
        """Report of the last accepted part, if any."""
        return deepcopy(self._report)

    @property
    def candidate_report(self) -> dict | None:
        """Report of this attempt, including failed and inconclusive checks."""
        return deepcopy(self._candidate_report)

    @property
    def diff(self) -> dict | None:
        """Comparison to the previous baseline when both parts could be compared."""
        return deepcopy(self._diff)

    @property
    def error(self) -> dict | None:
        """Reason for rejecting this particular attempt."""
        return deepcopy(self._error)

    def edit(self, design: dict | None = None, *, overrides: dict | None = None) -> "Revision":
        """Try a complete replacement or parameter edits, keeping the criteria fixed."""
        source = self._design if design is None else deepcopy(design)
        report = diff = None
        try:
            part = build(source, overrides=overrides)
            report = part.report(self._requirements)
            if self.part is not None:
                diff = _compare(self.part, part, self._report, report)
            error = _rejection(report)
        except ModelError as exc:
            error = {"code": exc.code, "path": exc.path, "message": str(exc)}
        except KernelError as exc:
            error = {"code": exc.code, "feature": exc.feature, "message": str(exc)}
        if error is not None:
            return Revision(
                self.part, self._design, self._requirements, self._report, report, diff, error
            )
        if overrides:
            # Keep the source expressions so subsequent edits still drive those features.
            source = {**source, "parameters": {**source["parameters"], **overrides}}
        return Revision(part, normalize_numbers(source), self._requirements, report, report, diff)


def revision(
    design: dict, requirements: dict | None = None, *, overrides: dict | None = None
) -> Revision:
    """Start an edit sequence. Invalid fixed requirements raise ModelError."""
    if requirements is not None:
        resolve_requirements(requirements)
    return Revision(None, deepcopy(design), deepcopy(requirements)).edit(overrides=overrides)
