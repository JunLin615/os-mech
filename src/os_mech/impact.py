"""Propagate resolved changes and compare the physical deltas of concurrent edits."""

from __future__ import annotations

import math
from copy import deepcopy

from . import engine, model
from .assembly import Assembly
from .errors import KernelError
from .project import instantiate
from .revisions import _features


def _inventory(subject, positions):
    if isinstance(subject, engine.Part):
        if positions is not None and model._object(positions, "positions"):
            raise model.ModelError("unknown_joint", "positions", "A part has no joints")
        return {"part": subject}, {}
    if not isinstance(subject, Assembly):
        raise model.ModelError("invalid_target", "document", "Expected part or assembly")
    info = subject.summary(positions)
    rows = {row["id"]: row for row in info["instances"]}
    # The same world frame at one pose can conceal a different path. Include
    # each ancestor's local transform, pivot, limits and declared rest pose.
    for name in subject._order:
        node = subject._nodes[name]
        parent = node.get("parent")
        rows[name]["motion_id"] = engine._identity(
            {
                "parent": parent,
                "inherited": rows[parent]["motion_id"] if parent else None,
                "local": node["frame"],
                "joint": node.get("joint"),
            }
        )
    return subject.parts, rows


def _pieces(before, after):
    from ._changes import difference

    volumes, pieces = difference(before._shape, after._shape, before.volume_mm3, after.volume_mm3)
    return {"volume_mm3": volumes, "material": pieces}


def _part_changes(old, new):
    affected = []
    for name in sorted(old.keys() | new.keys()):
        if name not in old or name not in new:
            added = name in new
            part = new[name] if added else old[name]
            affected.append(
                {
                    "part": name,
                    "change": "added" if added else "removed",
                    "after_id" if added else "before_id": part.design_id,
                    "solid_volume_mm3": part.volume_mm3,
                }
            )
            continue
        a, b = old[name], new[name]
        if a.design_id == b.design_id:
            continue
        _, ids = _features(a._design["features"], b._design["features"])
        change = {
            "part": name,
            "change": "modified",
            "before_id": a.design_id,
            "after_id": b.design_id,
            "affected_features": ids,
            "result_changed": a._design["result"] != b._design["result"],
        }
        try:
            change.update(_pieces(a, b))
        except KernelError as exc:
            change["unresolved"] = {"code": exc.code, "message": str(exc)}
        affected.append(change)
    return affected


def change_impact(before, after, *, positions=None):
    """Report body-level material changes and every affected occurrence, including descendants."""
    a = instantiate(before) if type(before) is dict else before
    b = instantiate(after) if type(after) is dict else after
    if isinstance(a, Assembly) != isinstance(b, Assembly):
        raise model.ModelError("model_type", "after", "Cannot compare a part to an assembly")
    old, origin = _inventory(a, positions)
    new, current = _inventory(b, positions)
    affected = _part_changes(old, new)
    changed = {x["part"] for x in affected}
    affected_instances = []
    for name in sorted(origin.keys() | current.keys()):
        left, right = origin.get(name), current.get(name)
        if not left or not right:
            row = right or left
            definition = (new if right else old)[row["part"]]
            affected_instances.append(
                {
                    "instance": name,
                    "change": "added" if right else "removed",
                    "part": row["part"],
                    "after" if right else "before": row["frame"],
                    "design_id": definition.design_id,
                    "solid_volume_mm3": definition.volume_mm3,
                }
            )
        elif left != right or right["part"] in changed:
            affected_instances.append(
                {
                    "instance": name,
                    "change": "modified",
                    "part": right["part"],
                    "definition_changed": left["part"] != right["part"] or right["part"] in changed,
                    "placement_changed": left["frame"] != right["frame"],
                    "motion_changed": left["motion_id"] != right["motion_id"],
                    "before_motion_id": left["motion_id"],
                    "after_motion_id": right["motion_id"],
                    "before_joint": deepcopy(a._nodes[name].get("joint")),
                    "after_joint": deepcopy(b._nodes[name].get("joint")),
                    "before": left["frame"],
                    "after": right["frame"],
                }
            )
    return {
        "schema": "os-mech/impact/1",
        "units": "mm",
        "status": "unknown" if any("unresolved" in x for x in affected) else "ok",
        "parts": affected,
        "instances": affected_instances,
    }


def _residuals(parent, independent, merged):
    """Disjoint geometric edits must be preserved and additive in each stock direction."""
    from ._changes import difference
    from ._kernel import _boolean, _occt_errors, _solids, volume

    actual, _ = difference(parent._shape, merged._shape, parent.volume_mm3, merged.volume_mm3)
    result = {}
    with _occt_errors("merge_difference"):
        for op in ("added", "removed"):
            adding = op == "added"
            by_branch = []
            for edited in independent:
                a, b = (edited, parent) if adding else (parent, edited)
                pieces = list(_solids(_boolean("cut", a._shape, b._shape)))
                by_branch.append(pieces)

            def total(solids):
                return math.fsum(volume(s) for s in solids)

            expected = math.fsum(total(pieces) for pieces in by_branch)
            # Matching aggregate volumes alone can hide a relocated feature.
            lost = math.fsum(
                total(_solids(_boolean("cut" if adding else "common", piece, merged._shape)))
                for items in by_branch
                for piece in items
            )
            overlap = math.fsum(
                total(_solids(_boolean("common", a, b)))
                for index, items in enumerate(by_branch)
                for others in by_branch[:index]
                for a in items
                for b in others
            )
            tol = 1e-8 * max(expected, actual[op], 1e-9)
            result[op] = {
                "individual_mm3": expected,
                "combined_mm3": actual[op],
                "lost_mm3": lost,
                "overlap_mm3": overlap,
                "tolerance_mm3": tol,
                "consistent": abs(actual[op] - expected) <= tol and max(lost, overlap) <= tol,
            }
    return result


def _coupled(before, variants, merged, positions):
    """Identify unreviewed coupled material changes or shared occurrence motion."""
    old, nodes = _inventory(before, positions)
    versions = [_inventory(item, positions) for item in variants]
    new, current = _inventory(merged, positions)
    conflicts = []
    modified = set()
    for name in sorted(old.keys() & new.keys()):
        inputs = {
            parts[name].design_id: parts[name]
            for parts, _ in versions
            if name in parts and parts[name].design_id != old[name].design_id
        }
        if not inputs:
            if old[name].design_id != new[name].design_id:
                conflicts.append({"kind": "unexpected_change", "part": name})
            continue
        modified.add(name)
        if len(inputs) == 1 and new[name].design_id in inputs:
            continue
        result = _residuals(old[name], list(inputs.values()), new[name])
        if not all(value["consistent"] for value in result.values()):
            conflicts.append({"kind": "coupled_geometry", "part": name, "residuals": result})
    for name in sorted(new.keys() - old.keys()):
        seen = [parts[name].design_id for parts, _ in versions if name in parts]
        if not seen or any(value != new[name].design_id for value in seen):
            conflicts.append({"kind": "unreviewed_definition", "part": name})
    for name in sorted(current.keys() - nodes.keys()):
        node = current[name]
        key = node["part"]
        seen = [
            (instances[name], parts[instances[name]["part"]].design_id)
            for parts, instances in versions
            if name in instances
        ]
        # Another branch may change the parent, a shared definition or a project
        # input, even if the added occurrence itself merged without conflict.
        if not seen or any(row != node or body_id != new[key].design_id for row, body_id in seen):
            conflicts.append(
                {
                    "kind": "unreviewed_occurrence",
                    "instance": name,
                    "part": key,
                    "merged_frame": node["frame"],
                    "merged_design_id": new[key].design_id,
                    "proposed": [
                        {"frame": row["frame"], "design_id": identity} for row, identity in seen
                    ],
                }
            )
    for name in sorted(nodes.keys() & current.keys()):
        initial = nodes[name]
        moved = {
            i: items[name]
            for i, (_, items) in enumerate(versions)
            if name in items and items[name] != initial
        }
        expected = current[name]
        if any(item != expected for item in moved.values()) or (not moved and expected != initial):
            conflicts.append(
                {
                    "kind": "coupled_motion",
                    "instance": name,
                    "frame": expected["frame"],
                    "merged_motion_id": expected["motion_id"],
                    "proposed_motion_ids": sorted({item["motion_id"] for item in moved.values()}),
                }
            )
        elif moved:
            part = expected["part"]
            if part in modified and not any(
                v_nodes.get(name) == expected and v_parts[part].design_id == new[part].design_id
                for v_parts, v_nodes in versions
            ):
                conflicts.append({"kind": "moved_and_reshaped", "instance": name, "part": part})
    return conflicts
