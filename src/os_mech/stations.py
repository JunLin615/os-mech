"""Evaluate named discrete configurations without carrying old geometry across moves."""

from __future__ import annotations

from . import engine, model, motion
from ._configuration import Builder, configurations
from .audit import audit
from .contacts import check_contacts
from .errors import KernelError
from .intervals import analyze_intervals
from .planning import check_group_motion
from .project import _bind
from .service import check_service

SCHEMA = "os-mech/stations/1"
REPORT = "os-mech/station-report/1"
MAX_STATIONS = 256
_CHECKS = {
    "audit": audit,
    "contacts": check_contacts,
    "intervals": analyze_intervals,
    "service": check_service,
    "group_motion": check_group_motion,
    "requirements": lambda scene, request, *, positions: scene.report(request, positions=positions),
}


def _requests(raw, path):
    items = model._object(raw, path)
    model._fields(items, path, (), tuple(_CHECKS))
    for kind, request in items.items():
        (model._array if kind == "contacts" else model._object)(request, path + "." + kind)
    return items


def _measure(scene, pose, params, requests, source):
    for kind, raw in requests.items():
        bound = _bind(raw, params, {}, source + "." + kind)
        try:
            report = _CHECKS[kind](scene, bound, positions=pose)
            status = report["status"]
            if status not in ("pass", "fail"):
                status = "unknown"
            yield dict(
                kind=kind,
                source=source,
                request_id=engine._identity(bound),
                status=status,
                report=report,
            )
        except (KernelError, ArithmeticError) as exc:
            yield dict(
                kind=kind,
                source=source,
                status="unknown",
                reason="measurement_failed",
                message=str(exc),
            )


def _run(document, spec, builder, table, always, raw, path, known):
    row = model._object(raw, path)
    model._fields(
        row, path, ("id",), ("positions", "overrides", "configuration", "linkage", "checks")
    )
    name = model._new_id(row, path, known)
    known.add(name)
    for key in ("positions", "overrides"):
        if key in row:
            model._object(row[key], path + "." + key)
    checks = _requests(row.get("checks", {}), path + ".checks")
    if not always and not checks:
        raise model.ModelError("missing_field", path + ".checks", "Specify an active check")
    item = dict(id=name, checks=[])
    try:
        scene, pose, params = builder.resolve(document, spec, table, row, item)
    except (KernelError, ArithmeticError) as exc:
        return {**item, "status": "unknown", "reason": "geometry_failed", "message": str(exc)}
    if scene is None:
        return item
    records = item["checks"]
    for source, requests in (("always", always), ("station", checks)):
        records.extend(_measure(scene, pose, params, requests, source))
    item["status"] = motion._status(records)
    item["reason"] = "checks_completed" if item["status"] == "pass" else "check_" + item["status"]
    return item


def run_stations(document: dict, plan: dict) -> dict:
    """Bind project inputs, current follower shapes, coordinates and checks per discrete station."""
    source = model.normalize_numbers(document, "document")
    plan = model._document(
        model.normalize_numbers(plan, "plan"),
        "plan",
        SCHEMA,
        ("stations",),
        ("configurations", "always", "include_documents"),
    )
    if type(plan.get("include_documents", False)) is not bool:
        raise model.ModelError("invalid_type", "include_documents", "Expected a boolean")
    entries = model._array(plan["stations"], "stations")
    if len(entries) > MAX_STATIONS:
        raise model.ModelError("resource_limit", "stations", "Too many stations")
    table = configurations(plan)
    always = _requests(plan.get("always", {}), "always")
    known = set()
    builder = Builder()
    rows = [
        _run(source, plan, builder, table, always, row, f"stations[{i}]", known)
        for i, row in enumerate(entries)
    ]
    status = motion._status(rows)
    return dict(
        schema=REPORT,
        units="mm",
        versions=engine._versions(),
        document_id=engine._identity(source),
        plan_id=engine._identity(plan),
        query_id=engine._identity([source, plan]),
        status=status,
        coverage="listed_stations",
        continuous_transition_checked=False,
        first_problem=next((r["id"] for r in rows if r["status"] != "pass"), None),
        counts={s: sum(r["status"] == s for r in rows) for s in ("pass", "fail", "unknown")},
        stations=rows,
    )
