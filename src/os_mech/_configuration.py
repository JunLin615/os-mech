"""Resolve matching follower geometry, added fixtures and pose from one station row."""

import math
from collections import OrderedDict

from . import engine, model
from .linkage import _Linkage
from .project import ASSEMBLY, _bind, materialize
from .session import _SessionAssembly


def configurations(spec):
    table = model._object(spec.get("configurations", {}), "configurations")
    if "configurations" in spec and not table:
        raise model.ModelError(
            "invalid_type", "configurations", "Expected at least one configuration"
        )
    keys = None
    for name, row in table.items():
        model._name(name, "configurations")
        path = "configurations." + name
        obj = model._object(row, path)
        model._fields(obj, path, ("at", "parts"), ("add_parts", "add_instances"))
        parts = model._object(obj["parts"], path + ".parts")
        for key, value in parts.items():
            model._name(key, path + ".parts")
            if value != "original":
                model._object(value, path + ".parts." + key)
        if not parts and not obj.get("add_instances"):
            raise model.ModelError(
                "missing_field", path, "A configuration needs a follower or fixture"
            )
        at = model._object(obj["at"], path + ".at")
        model._fields(at, path + ".at", (), ("positions", "parameters"))
        signature = [set(parts)]
        for group in ("positions", "parameters"):
            entries = model._object(at.get(group, {}), path + ".at." + group)
            for key, value in entries.items():
                model._name(key, path + ".at." + group)
                model.finite_number(value, path + ".at." + group + "." + key)
            signature.append(set(entries))
        if not any(signature[1:]):
            raise model.ModelError(
                "missing_field", path + ".at", "Declare at least one drive value"
            )
        if keys is not None and signature != keys:
            raise model.ModelError(
                "inconsistent_binding",
                path,
                "Every configuration must cover the same follower parts and drive names",
            )
        keys = signature
    return table


def _apply(doc, record, params, path):
    # A discrete shape belongs to a literal drive value, never a nearest neighbour.
    for key, value in record["parts"].items():
        if key not in doc["parts"]:
            raise model.ModelError("unknown_part", path + ".parts." + key, "Unknown follower")
        if value != "original":
            doc["parts"][key] = _bind(value, params, {}, path + ".parts." + key)
    extra = model._object(record.get("add_parts", {}), path + ".add_parts")
    for key, row in extra.items():
        if key in doc["parts"]:
            raise model.ModelError(
                "duplicate_id", path + ".add_parts." + key, "Fixture hides a part"
            )
        doc["parts"][key] = _bind(row, params, {}, path + ".add_parts." + key)
    rows = model._array(record.get("add_instances", []), path + ".add_instances", allow_empty=True)
    doc["instances"] = [*doc["instances"], *_bind(rows, params, {}, path + ".add_instances")]


def _off_drive(record, params, pose):
    issues = []
    for group, resolved in (("positions", pose), ("parameters", params)):
        for key, value in record.get("at", {}).get(group, {}).items():
            if key not in resolved:
                raise model.ModelError(
                    "unknown_drive", "at." + group + "." + key, "Unknown configuration drive"
                )
            # atan2 can put signed zero on opposite branches of a mechanism.
            if resolved[key] != value or (
                value == 0 and math.copysign(1, resolved[key]) != math.copysign(1, value)
            ):
                issues.append(dict(group=group, name=key, expected=value, actual=resolved[key]))
    return issues


class Builder:
    """Cache only resolved, unplaced parts for the duration of this call."""

    def __init__(self):
        self.cache = OrderedDict()

    def _part(self, name, source):
        key = engine._identity(source)
        if key in self.cache:
            self.cache.move_to_end(key)
            return self.cache[key]
        part = engine.build(source)
        self.cache[key] = part
        if len(self.cache) > 128:
            self.cache.popitem(last=False)
        return part

    def resolve(self, document, spec, table, row, item):
        doc, context = materialize(document, row.get("overrides"))
        if doc["schema"] != ASSEMBLY:
            raise model.ModelError("unsupported_schema", "document", "Stations require an assembly")
        params = context.get("parameters", {})
        record = {}
        if table or "configuration" in row:
            model._document(doc, "assembly", ASSEMBLY, ("parts", "instances"))
            model._object(doc["parts"], "assembly.parts")
            model._array(doc["instances"], "assembly.instances")
            key = model._name(model._required(row, "configuration", "station"), "configuration")
            if key not in table:
                raise model.ModelError(
                    "unknown_configuration", "configuration", "No such configuration"
                )
            record = table[key]
            # Fixtures must not repair missing instance definitions or hide a
            # malformed base part by replacing it before the first validation.
            # Unchanged solids come from this call's bounded part cache.
            _SessionAssembly(doc, self._part)
            _apply(doc, record, params, "configurations." + key)
            item["configuration"] = key
        if context:
            item["project"] = context
        item["document_id"] = engine._identity(doc)
        if spec.get("include_documents", False):
            item["document"] = doc
        if "linkage" in row:
            if "positions" in row:
                raise model.ModelError(
                    "conflicting_pose", "positions", "Choose linkage or direct coordinates"
                )
            link = model._object(row["linkage"], "linkage")
            if "assembly" in link:
                raise model.ModelError(
                    "conflicting_assembly", "linkage.assembly", "Use the station assembly"
                )
            solver = _Linkage({**_bind(link, params, {}, "linkage"), "assembly": doc})
            result = solver.solve(None)
            scene = solver.assembly
            item["linkage"] = result
            item["branch_search"] = solver.doc.get("search_branches", True)
            if not result["solved"] or result["ambiguous"] or result["dof"] != 0:
                item.update(status="unknown", reason="unresolved_linkage")
                return None, None, params
            pose = scene.positions(result["positions"])
        else:
            scene = _SessionAssembly(doc, self._part)
            pose = scene.positions(_bind(row.get("positions", {}), params, {}, "positions"))
        report = scene.report(positions=pose)
        item.update(
            positions=pose,
            pose_id=report["pose_id"],
            assembly_id=report["assembly_id"],
            part_ids={name: part.design_id for name, part in scene.parts.items()},
        )
        mismatch = _off_drive(record, params, pose)
        if mismatch:
            item.update(status="fail", reason="configuration_mismatch", mismatch=mismatch)
            return None, None, params
        return scene, pose, params
