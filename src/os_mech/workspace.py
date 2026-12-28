"""Serializable, content-addressed design branches with a separate acceptance policy."""

from __future__ import annotations

import json
from copy import deepcopy

from . import engine, model
from ._structural import lookup, patched, reconcile
from .assembly import Assembly
from .audit import audit
from .errors import KernelError
from .impact import _coupled, change_impact
from .isolation import _check_json
from .project import AUDIT, instantiate

SNAPSHOT = "os-mech/snapshot/1"


def _plain(obj):
    # Detach any shared Python containers exactly as on the process boundary.
    try:
        _check_json(obj, "$")
        return model.loads(json.dumps(obj, allow_nan=False, sort_keys=True))
    except (TypeError, ValueError, RecursionError) as exc:
        raise model.ModelError("invalid_source", "document", "Expected finite JSON") from exc


def _bindings(subject):
    if isinstance(subject, Assembly):
        return {
            "parts": {
                k: sorted(part._design.get("datums", {})) for k, part in subject.parts.items()
            },
            "instances": {
                k: {
                    "part": row["part"],
                    "parent": row.get("parent"),
                    "joint": row.get("joint", {}).get("type"),
                }
                for k, row in subject._nodes.items()
            },
        }
    return {"parts": {"part": sorted(subject._design.get("datums", {}))}, "instances": {}}


def _check_members(before, after):
    new = _bindings(after)
    for part, names in before["parts"].items():
        if part not in new["parts"] or not set(names) <= set(new["parts"][part]):
            raise model.ModelError(
                "missing_definition",
                f"parts.{part}",
                "Existing parts and published datums must survive",
            )
    for key, value in before["instances"].items():
        if new["instances"].get(key) != value:
            raise model.ModelError(
                "lost_occurrence", f"instances.{key}", "Missing or reassigned occurrence"
            )


def _lock(path, source, index):
    p = f"locks[{index}]"
    tokens = model._array(path, p)
    return {"path": tokens, "value_id": engine._identity(lookup(source, tokens, p))}


def _pack(source, contract, parents):
    ids = sorted({p["revision_id"] for p in parents})
    ancestors = sorted(set(ids).union(*(set(p["ancestors"]) for p in parents)))
    data = {
        "schema": SNAPSHOT,
        "units": "mm",
        "source": source,
        "contract": contract,
        "parents": ids,
        "ancestors": ancestors,
    }
    return {**deepcopy(data), "revision_id": engine._identity(data)}


def workspace(document, policy=None, *, positions=None, locks=None):
    """Open a verified root snapshot. A failing starting point belongs in repair first."""
    source = _plain(document)
    bound = instantiate(source)
    pose = {} if positions is None else _plain(model._object(positions, "positions"))
    policy = {"schema": AUDIT, "units": "mm"} if policy is None else _plain(policy)
    checked = audit(bound, policy, positions=pose)
    if checked["status"] != "pass":
        raise model.ModelError("unverified_base", "document", "A workspace requires an audit pass")
    locks = [] if locks is None else _plain(locks)
    if type(locks) is not list:
        raise model.ModelError("invalid_type", "locks", "Expected a list of document paths")
    locked = [_lock(t, source, i) for i, t in enumerate(locks)]
    contract = {
        "schema": source["schema"],
        "policy": policy,
        "positions": pose,
        "locks": locked,
        "bindings": _bindings(bound),
    }
    return _pack(source, contract, [])


def _load(raw, path):
    obj = model._document(
        _plain(raw), path, SNAPSHOT, ("source", "contract", "parents", "ancestors", "revision_id")
    )
    rid = model._name(obj["revision_id"], path + ".revision_id")
    if rid != engine._identity({k: v for k, v in obj.items() if k != "revision_id"}):
        raise model.ModelError("stale_snapshot", path, "Snapshot identity changed")
    for key in ("parents", "ancestors"):
        items = obj[key]
        if (
            type(items) is not list
            or any(type(x) is not str for x in items)
            or items != sorted(set(items))
        ):
            raise model.ModelError(
                "invalid_history", path + "." + key, "Expected unique sorted revision IDs"
            )
    if not set(obj["parents"]) <= set(obj["ancestors"]) or rid in obj["ancestors"]:
        raise model.ModelError("invalid_history", path, "Inconsistent snapshot ancestry")
    model._object(obj["source"], path + ".source")
    contract = model._object(obj["contract"], path + ".contract")
    model._fields(
        contract, path + ".contract", ("schema", "policy", "positions", "locks", "bindings")
    )
    model._object(contract["positions"], path + ".contract.positions")
    model._object(contract["policy"], path + ".contract.policy")
    if type(contract["locks"]) is not list:
        raise model.ModelError("invalid_type", path + ".contract.locks", "Expected a list")
    return obj


def _rebuild(source, contract):
    source = model._object(source, "source")
    if source.get("schema") != contract["schema"]:
        raise model.ModelError("model_type", "source.schema", "The input type is frozen")
    for i, lock in enumerate(contract["locks"]):
        path = f"locks[{i}]"
        model._fields(model._object(lock, path), path, ("path", "value_id"))
        if _lock(lock["path"], source, i) != lock:
            raise model.ModelError("locked_value", path, "A fixed input was changed")
    subject = instantiate(source)
    members = model._object(contract["bindings"], "bindings")
    model._fields(members, "bindings", ("parts", "instances"))
    for key in members:
        model._object(members[key], "bindings." + key)
    for key, values in members["parts"].items():
        if type(values) is not list or not all(type(v) is str for v in values):
            raise model.ModelError(
                "invalid_binding", "bindings.parts." + key, "Expected named datums"
            )
    _check_members(members, subject)
    return subject, audit(subject, contract["policy"], positions=contract["positions"])


def _base(snapshot):
    root = _load(snapshot, "base")
    before, proof = _rebuild(root["source"], root["contract"])
    if proof["status"] != "pass":
        raise model.ModelError("unverified_base", "base", "Base did not pass independent replay")
    return root, before


def _decision(
    base, candidate=None, *, proof=None, impact=None, conflicts=None, parents=(), unknown=False
):
    problems = conflicts or []
    accepted = not unknown and not problems and proof is not None and proof["status"] == "pass"
    active = _pack(candidate, base["contract"], parents) if accepted else deepcopy(base)
    return {
        "schema": "os-mech/decision/1",
        "units": "mm",
        "base_id": base["revision_id"],
        "accepted": accepted,
        "status": "pass" if accepted else ("unknown" if unknown else "fail"),
        "snapshot": active,
        "conflicts": problems,
        "candidate_report": proof,
        "impact": impact,
    }


def _reject(base, exc):
    kernel = isinstance(exc, KernelError)
    issue = {
        "kind": "unresolved_geometry" if kernel else "invalid_design",
        "code": exc.code,
        "message": str(exc),
        "feature" if kernel else "path": exc.feature if kernel else exc.path,
    }
    return _decision(base, conflicts=[issue], unknown=kernel)


def _verify(base, before, source, parents, branches=None):
    contract = base["contract"]
    try:
        after, proof = _rebuild(source, contract)
        _check_members(_bindings(before), after)
        impact = change_impact(before, after, positions=contract["positions"])
        conflicts = []
        if proof["status"] != "pass":
            conflicts.append({"kind": "acceptance", "findings": proof["findings"]})
        if impact["status"] != "ok":
            conflicts.append({"kind": "unresolved_impact"})
        if branches and not conflicts:
            conflicts.extend(_coupled(before, branches, after, contract["positions"]))
        return _decision(
            base,
            source,
            proof=proof,
            impact=impact,
            conflicts=conflicts,
            parents=parents,
            unknown=proof["status"] == "unknown"
            or (proof["status"] == "pass" and impact["status"] != "ok"),
        )
    except (model.ModelError, KernelError) as exc:
        return _reject(base, exc)


def propose(base, document=None, *, edits=None):
    """Submit a whole replacement or an atomic ordered list of structural edits."""
    root, before = _base(base)
    if (document is None) == (edits is None):
        raise model.ModelError(
            "invalid_request", "edits", "Supply exactly one of document or edits"
        )
    try:
        source = patched(root["source"], _plain(edits)) if edits is not None else _plain(document)
    except model.ModelError as exc:
        return _reject(root, exc)
    return _verify(root, before, source, [root])


def merge_designs(base, branches):
    """Re-evaluate branches and their common result against the caller's frozen base."""
    root, before = _base(base)
    branches = model._array(branches, "branches")
    if len(branches) < 2:
        raise model.ModelError("invalid_request", "branches", "Expected at least two branches")
    states = []
    parts = []
    seen = set()
    lineage = set()
    known = set(root["ancestors"]) | {root["revision_id"]}
    try:
        for i, raw in enumerate(branches):
            branch = _load(raw, f"branches[{i}]")
            if branch["revision_id"] in seen:
                raise model.ModelError("duplicate_branch", f"branches[{i}]", "Duplicate revision")
            seen.add(branch["revision_id"])
            if root["revision_id"] not in branch["ancestors"]:
                raise model.ModelError("unrelated_branch", f"branches[{i}]", "Missing common base")
            # Two tips with a newer shared node need a merge at that node
            # first. Otherwise an explicit reversal could compare equal to
            # the old root, disappearing from the edit set.
            trail = (set(branch["ancestors"]) | {branch["revision_id"]}) - known
            if not known <= set(branch["ancestors"]) or lineage & trail:
                raise model.ModelError(
                    "stale_merge_base",
                    f"branches[{i}]",
                    "Use the most recent common revision for each pair of branches",
                )
            lineage.update(trail)
            if engine._identity(branch["contract"]) != engine._identity(root["contract"]):
                raise model.ModelError(
                    "contract_mismatch", f"branches[{i}]", "Fixed acceptance changed"
                )
            subject, checked = _rebuild(branch["source"], root["contract"])
            _check_members(_bindings(before), subject)
            if checked["status"] != "pass":
                return _decision(
                    root,
                    proof=checked,
                    conflicts=[{"kind": "branch_rejected", "branch": i}],
                    unknown=checked["status"] == "unknown",
                )
            states.append(branch)
            parts.append(subject)
        merged, conflicts = reconcile(root["source"], [b["source"] for b in states])
        if conflicts:
            return _decision(root, conflicts=conflicts)
        return _verify(root, before, merged, states, parts)
    except (model.ModelError, KernelError) as exc:
        return _reject(root, exc)


def rollback(current, ancestor):
    """Create a new, independently verified descendant with an earlier source."""
    root, before = _base(current)
    try:
        past = _load(ancestor, "ancestor")
        if past["revision_id"] not in root["ancestors"] or engine._identity(
            past["contract"]
        ) != engine._identity(root["contract"]):
            raise model.ModelError(
                "unrelated_branch", "ancestor", "Expected an ancestor with the same contract"
            )
        # Only rollback may deliberately undo the creation of new parts.
        subject, checked = _rebuild(past["source"], root["contract"])
        impact = change_impact(before, subject, positions=root["contract"]["positions"])
        conflicts = []
        if checked["status"] != "pass":
            conflicts.append({"kind": "acceptance", "findings": checked["findings"]})
        if impact["status"] != "ok":
            conflicts.append({"kind": "unresolved_impact"})
        return _decision(
            root,
            past["source"],
            proof=checked,
            impact=impact,
            conflicts=conflicts,
            parents=[root],
            unknown=checked["status"] == "unknown"
            or (checked["status"] == "pass" and impact["status"] != "ok"),
        )
    except (model.ModelError, KernelError) as exc:
        return _reject(root, exc)
