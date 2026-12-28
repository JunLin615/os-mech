"""Audit coverage beyond the declared pairs, features and probe locations."""

from __future__ import annotations

from copy import deepcopy

from . import engine, model, motion
from ._pairs import all_pairs
from .assembly import Assembly
from .errors import KernelError
from .planning import _nonnegative, _world, check_tool, plan_assembly
from .project import AUDIT, instantiate, materialize

_COMMON = ("requirements", "regions", "screen", "tools", "required")
_ASSEMBLY = (
    "minimum_mm",
    "contacts",
    "paths",
    "sequence",
    "part_requirements",
    "max_pairs",
    "mates",
)
_SCOPE = {
    "solid_validity",
    "interfaces",
    "material",
    "keepouts",
    "extent",
    "tool_access",
    "sealed_cavities",
    "small_edges",
    "sampled_walls",
    "global_walls",
    "manufacturing_variation",
    "loads",
}
_MOTION = {"static_pairs", "path_pairs", "assembly_sequence", "mates"}


def _entries(doc, key):
    seen = set()
    for i, row in enumerate(model._array(doc[key], key) if key in doc else []):
        location = f"{key}[{i}]"
        row = model._object(row, location)
        name = model._new_id(row, location, seen)
        seen.add(name)
        yield location, row


def _contacts(scene, doc):
    pairs = {}
    if "contacts" in doc:
        for i, entry in enumerate(model._array(doc["contacts"], "contacts")):
            path = f"contacts[{i}]"
            obj = model._object(entry, path)
            model._fields(obj, path, ("left", "right", "reason"))
            left, right = (model._name(obj[k], f"{path}.{k}") for k in ("left", "right"))
            if left == right or left not in scene._nodes or right not in scene._nodes:
                raise model.ModelError("invalid_pair", path, "Expected two distinct instances")
            pair = tuple(sorted((left, right)))
            if pair in pairs:
                raise model.ModelError("duplicate_pair", path, "Contact was already specified")
            pairs[pair] = model._name(obj["reason"], path + ".reason")
    return pairs


def _screen_settings(doc):
    raw = model._object(doc.get("screen", {}), "screen")
    model._fields(
        raw,
        "screen",
        (),
        ("minimum_wall_mm", "minimum_edge_mm", "sealed", "grid", "budget", "sample_walls"),
    )
    if raw.get("sealed", "report") not in ("report", "forbid", "allow"):
        raise model.ModelError("unsupported_check", "screen.sealed", "Use report, forbid or allow")
    if "minimum_wall_mm" not in raw and ("budget" in raw or "grid" in raw):
        raise model.ModelError(
            "missing_field", "screen.minimum_wall_mm", "Grid checks need a threshold"
        )
    sample = raw.get("sample_walls", True)
    if type(sample) is not bool or (not sample and "minimum_wall_mm" in raw):
        raise model.ModelError(
            "invalid_option",
            "screen.sample_walls",
            "Use a boolean. A wall limit requires measurement",
        )
    return {
        "sample_walls": sample,
        "edge": _nonnegative(raw.get("minimum_edge_mm", 0), "screen.minimum_edge_mm"),
        "sealed": raw.get("sealed", "report"),
        "minimum": model._number(raw["minimum_wall_mm"], "screen.minimum_wall_mm", {}, True)
        if "minimum_wall_mm" in raw
        else None,
        "grid": motion._count(raw.get("grid", 3), "screen.grid", 0, 32),
        "budget": motion._count(raw.get("budget", 256), "screen.budget", 1, 4096),
    }


def _screen(part, settings):
    from ._screen import topology, walls

    raw = topology(part, settings["edge"])
    closed = bool(raw["cavities"])
    seal = settings["sealed"]
    state = {"forbid": "fail", "allow": "pass", "report": "unknown"}[seal] if closed else "pass"
    result = [
        {"kind": "sealed_cavities", "status": state, "policy": seal, "bounds_mm": raw["cavities"]},
        {
            "kind": "small_edges",
            "minimum_mm": settings["edge"],
            "status": "fail" if raw["short_edges"] else "pass" if settings["edge"] else "not_run",
            "shortest": raw["shortest_edge"],
            "violations": raw["short_edges"],
        },
    ]
    if settings["sample_walls"]:
        try:
            if settings["minimum"]:
                metrics = walls(part, settings["minimum"], settings["grid"], settings["budget"])
            else:
                metrics = walls(part, 0.0, 2, 64)
                metrics.update(
                    measurement_status=metrics["status"], status="not_run", minimum_mm=None
                )
            result.append({"kind": "sampled_walls", **metrics})
        except KernelError as exc:
            problem = _problem("sampled_walls", exc)
            if not settings["minimum"]:
                problem.update(measurement_status="unknown", status="not_run")
            result.append(problem)
    return result


def _scope(record, verified, sampled):
    if record["status"] == "not_run":
        return
    kind = record["kind"]
    if kind in ("path_pairs", "static_pairs") and record["pair_count"] == 0:
        return
    if kind == "assembly_sequence" and record.get("path_checks") == 0:
        return
    if record["status"] == "unknown" or record.get("complete", True) is False:
        return
    if kind == "sampled_walls" or kind == "wall":
        sampled.add("sampled_walls")
    elif kind == "mate":
        if record.get("scope") == "support_and_sampled_trim":
            sampled.add("mates")
        else:
            verified.add("mates")
    elif kind == "interface":
        verified.add("interfaces")
    elif kind == "clearance" and ("left" in record or "right" in record):
        return
    elif kind in ("keep_material", "keep_empty", "inside", "clearance"):
        verified.add({"keep_material": "material", "inside": "extent"}.get(kind, "keepouts"))
    elif kind in _SCOPE | _MOTION:
        verified.add(kind)


def _problem(kind, exc, **fields):
    return {
        "kind": kind,
        **fields,
        "status": "unknown",
        "error": {"code": exc.code, "feature": exc.feature, "message": str(exc)},
    }


def _assemblies(subject, doc, pose, records):
    minimum = _nonnegative(doc.get("minimum_mm", 0), "minimum_mm")
    choices = _contacts(subject, doc)
    budget = motion._count(doc.get("max_pairs", 10000), "max_pairs", 1, 1_000_000)
    records.append(all_pairs(subject, pose, minimum, choices, budget))
    if "mates" in doc:
        from .mates import check_mate

        frames = subject.frames(pose)
        queries = {}
        for path, rule in _entries(doc, "mates"):
            try:
                records.append(check_mate(subject, pose, frames, rule, path, queries))
            except KernelError as exc:
                records.append(_problem("mate", exc, id=rule["id"]))
    future = []
    for path, obj in _entries(doc, "paths"):
        model._fields(obj, path, ("id", "start", "end", "segments"), ("refine", "minimum_mm"))
        future.append(
            (
                obj["id"],
                motion._path_fields(subject, obj, path),
                _nonnegative(obj.get("minimum_mm", minimum), path + ".minimum_mm"),
            )
        )
    # Explicit pair requirements also initiate a scene-wide sweep for every trajectory.
    if "requirements" in doc:
        for check in motion.resolve_requirements(subject, doc["requirements"])["checks"]:
            if check["kind"] == "path":
                future.append(
                    (
                        check["id"],
                        {k: check[k] for k in ("start", "end", "segments", "refine")},
                        minimum,
                    )
                )
    memo = {}
    for name, trajectory, threshold in future:
        token = engine._identity([trajectory, threshold])
        if token not in memo:
            memo[token] = all_pairs(subject, pose, threshold, choices, budget, trajectory)
        records.append({"id": name, **deepcopy(memo[token])})
    if "sequence" in doc:
        settings = model._object(doc["sequence"], "sequence")
        try:
            records.append(
                plan_assembly(subject, {"minimum_mm": minimum, **settings}, positions=pose)
            )
        except KernelError as exc:
            records.append(_problem("assembly_sequence", exc))


def audit(subject, policy: dict | None = None, *, overrides=None, positions=None) -> dict:
    """Evaluate a fixed policy. Coverage records the scope of every positive claim."""
    context = {}
    if type(subject) is dict:
        concrete, context = materialize(subject, overrides)
        subject = instantiate(concrete)
    elif overrides is not None:
        raise model.ModelError(
            "invalid_target", "overrides", "Supply editable source for overrides"
        )
    if not isinstance(subject, (engine.Part, Assembly)):
        raise model.ModelError("invalid_target", "subject", "Expected a design or assembly")
    multi = isinstance(subject, Assembly)
    scopes = _SCOPE | (_MOTION if multi else set())
    if policy is None:
        policy = {"schema": AUDIT, "units": "mm"}
    doc = model._document(policy, "", AUDIT, (), _COMMON + (_ASSEMBLY if multi else ()))
    doc = model.normalize_numbers(doc)
    required = set()
    if "required" in doc:
        for i, name in enumerate(model._array(doc["required"], "required")):
            if model._name(name, f"required[{i}]") not in scopes or name in required:
                raise model.ModelError(
                    "invalid_scope", f"required[{i}]", "Unknown or duplicate topic"
                )
            required.add(name)
    settings = _screen_settings(doc)
    parts = subject.parts if multi else {"part": subject}
    active_parts = {node["part"] for node in subject._nodes.values()} if multi else {"part"}
    criteria = model._object(doc.get("part_requirements", {}), "part_requirements")
    for name, value in criteria.items():
        if name not in parts:
            raise model.ModelError("unknown_part", "part_requirements." + name, "No such part")
        model._object(value, "part_requirements." + name)
    if "requirements" in doc:
        model._object(doc["requirements"], "requirements")
    if not multi and positions is not None and model._object(positions, "positions"):
        raise model.ModelError("unknown_joint", "positions", "A part has no joints")
    pose = subject.positions(positions) if multi else None
    base = (
        subject.report(doc.get("requirements"), positions=pose)
        if multi
        else subject.report(doc.get("requirements"))
    )
    records = list(base["checks"])
    declared_count = len(records)
    if multi:
        _assemblies(subject, doc, pose, records)
    for key, part in parts.items():
        records.append(
            {
                "kind": "solid_validity",
                "status": "pass",
                "part": key,
                "design_id": part.design_id,
                "volume_mm3": part.volume_mm3,
            }
        )
        assessed = part.report(criteria.get(key)) if multi else base
        if multi:
            records.extend({"part": key, **row} for row in assessed["checks"])
        for name, datum in assessed.get("datums", {}).items():
            if datum["status"] != "resolved":
                records.append(
                    {
                        "kind": "reference",
                        "part": key,
                        "datum": name,
                        "status": "unknown",
                        "reason": datum["status"],
                    }
                )
        try:
            records.extend({"part": key, **item} for item in _screen(part, settings))
        except KernelError as exc:
            records.append(_problem("topology", exc, part=key))
    if "regions" in doc:
        from ._regions import check_region

        shapes, noise, _ = _world(subject, pose)
        for path, rule in _entries(doc, "regions"):
            try:
                records.append(check_region(shapes, rule, path, noise))
            except KernelError as exc:
                records.append(_problem(rule["kind"], exc, id=rule["id"]))
    for _, rule in _entries(doc, "tools"):
        try:
            records.append(check_tool(subject, rule, positions=pose))
        except KernelError as exc:
            records.append(_problem("tool_access", exc, id=rule["id"]))
    verified, sampled = set(), set()
    for record in records:
        if "part" in record and record["part"] not in active_parts:
            record["unused_definition"] = True
        else:
            _scope(record, verified, sampled)
    missing = sorted(required - verified - sampled)
    state = motion._status(records)
    if missing and state != "fail":
        state = "unknown"
    coverage = {
        "evaluated": sorted(verified - sampled),
        "sampled": sorted(sampled),
        "unchecked": sorted(scopes - verified - sampled),
        "required_missing": missing,
        "unresolved": sum(row["status"] == "unknown" for row in records),
        "unused_definitions": sorted(set(parts) - active_parts),
    }
    return {
        "schema": "os-mech/audit-report/1",
        "units": "mm",
        "versions": engine._versions(),
        "status": state,
        "scope": "listed_checks",
        "declared_checks": declared_count,
        "subject_id": base["pose_id" if multi else "design_id"],
        **({"project": context} if context else {}),
        "requirements_id": engine._identity(doc),
        "coverage": coverage,
        "checks": records,
        "findings": [
            {"index": i, "kind": r["kind"], "status": r["status"]}
            for i, r in enumerate(records)
            if r["status"] in ("fail", "unknown")
        ],
    }
