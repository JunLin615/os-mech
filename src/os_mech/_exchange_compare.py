"""Compare replayed solids in supplied part frames and named assembly poses."""

import math
from collections import Counter

from . import model
from .assembly import Assembly
from .engine import Part
from .errors import KernelError
from .exchange import _unstable_instance
from .frames import Frame, _dot
from .references import _bind, _inventory, catalog


def _subject(value):
    if isinstance(value, (Part, Assembly)):
        return value
    value = model._object(value, "")
    if value.get("schema") == "os-mech/import/1":
        # Replay the editable document. Never take cached measurements as evidence.
        value = model._object(model._required(value, "document", ""), "document")
    if value.get("schema") == "os-mech/assembly/1":
        return Assembly(value)
    from .engine import build

    return build(value)


def _change(a, b):
    """Compact dimensions of a uniquely identified edit."""
    delta = {}
    for name in ("area_mm2", "radius_mm", "length_mm", "sweep_rad"):
        if (
            name in a
            and name in b
            and not math.isclose(a[name], b[name], rel_tol=1e-9, abs_tol=1e-8)
        ):
            delta[name] = {"before": a[name], "after": b[name]}
    for name in ("centroid_mm", "start_mm", "end_mm"):
        if name in a and name in b and math.dist(a[name], b[name]) > 1e-6:
            delta[name] = {"before": a[name], "after": b[name]}
    for name in ("access", "start_open", "end_open", "neighbors"):
        if a.get(name) != b.get(name):
            delta[name] = {"before": a.get(name), "after": b.get(name)}
    return delta


def _references(before, after):
    from ._references import Geometry

    old = catalog(before)["references"]
    geometry = Geometry(after._shape)
    current = _inventory(after, None, geometry)
    new = sorted(
        (ref for items in current.values() for ref in items), key=lambda r: r["reference_id"]
    )
    bindings = [_bind(ref, current[ref["kind"]], 1e-5, geometry) for ref in old]
    used = Counter(
        candidate["reference_id"] for binding in bindings for candidate in binding["candidates"]
    )
    changes, counts = [], Counter()
    for ref, binding in zip(old, bindings, strict=True):
        status, match = binding["status"], binding["match"]
        dimensions = {}
        if match is not None:
            if used[match["reference_id"]] > 1:
                status = "possible_merge"
            else:
                dimensions = _change(ref["signature"], match["signature"])
                if dimensions:
                    status = "modified"
        counts[status] += 1
        if status != "matched":
            changes.append(
                {
                    "kind": ref["kind"],
                    "status": status,
                    "before": ref["reference_id"],
                    "candidates": [item["reference_id"] for item in binding["candidates"]],
                    "changes": dimensions,
                }
            )
    for ref in new:
        if not used[ref["reference_id"]]:
            changes.append(
                {
                    "kind": ref["kind"],
                    "status": "added",
                    "before": None,
                    "candidates": [ref["reference_id"]],
                    "changes": {},
                }
            )
            counts["added"] += 1
    return {"counts": dict(counts), "changes": changes}


def _parts(before, after):
    from ._changes import difference

    result = {
        "before": before.design_id,
        "after": after.design_id,
        "references": _references(before, after),
    }
    try:
        volumes, regions = difference(
            before._shape, after._shape, before.volume_mm3, after.volume_mm3
        )
    except KernelError as exc:
        return {
            **result,
            "status": "unknown",
            "volume_mm3": None,
            "material": None,
            "error": {"code": exc.code, "message": str(exc)},
        }
    changed = volumes["added"] > 0 or volumes["removed"] > 0
    return {
        **result,
        "status": "changed" if changed else "unchanged",
        "volume_mm3": volumes,
        "material": regions,
    }


def _pose_change(before, after):
    old = Frame.from_dict(before["frame"])
    new = Frame.from_dict(after["frame"])
    angle = (_dot(old.x, new.x) + _dot(old.y, new.y) + _dot(old.z, new.z) - 1.0) / 2
    # atan2 retains small rotations that are lost by acos near 1.
    rotation = old.inverse().compose(new)
    sine = (
        math.hypot(
            rotation.y[2] - rotation.z[1],
            rotation.z[0] - rotation.x[2],
            rotation.x[1] - rotation.y[0],
        )
        / 2
    )
    return {
        "translation_mm": math.dist(old.origin, new.origin),
        "rotation_deg": math.degrees(math.atan2(sine, angle)),
    }


def _assemblies(before, after):
    left, right = before.parts, after.parts
    parts = {
        "removed": sorted(left.keys() - right.keys()),
        "added": sorted(right.keys() - left.keys()),
        "retained": {
            key: _parts(left[key], right[key]) for key in sorted(left.keys() & right.keys())
        },
    }
    old, new = before.summary(), after.summary()
    a, b = [{item["id"]: item for item in side["instances"]} for side in (old, new)]
    uncertain_a = {key for key in a if _unstable_instance(key)}
    uncertain_b = {key for key in b if _unstable_instance(key)}
    # If a formerly unique source ID became non-unique, an unmatched part
    # occurrence can be one of those siblings. Withhold additions/removals too.
    unclear_a = {a[key]["part"] for key in uncertain_a}
    unclear_b = {b[key]["part"] for key in uncertain_b}
    uncertain_a.update(key for key in a.keys() - b.keys() if a[key]["part"] in unclear_b)
    uncertain_b.update(key for key in b.keys() - a.keys() if b[key]["part"] in unclear_a)
    moves = []
    for key in sorted((a.keys() & b.keys()) - uncertain_a - uncertain_b):
        diff = _pose_change(a[key], b[key])
        if (
            diff["translation_mm"] > 1e-7
            or diff["rotation_deg"] > 1e-7
            or a[key]["part"] != b[key]["part"]
        ):
            moves.append({"id": key, "before": a[key], "after": b[key], **diff})
    occurrences = {
        "added": sorted(b.keys() - a.keys() - uncertain_b),
        "removed": sorted(a.keys() - b.keys() - uncertain_a),
        "changed": moves,
    }
    statuses = {item["status"] for item in parts["retained"].values()}
    if uncertain_a or uncertain_b:
        statuses.add("unknown")
        occurrences["ambiguous"] = {"before": sorted(uncertain_a), "after": sorted(uncertain_b)}
    changed = (
        parts["removed"] or parts["added"] or any(occurrences.values()) or "changed" in statuses
    )
    return {
        "before": old["assembly_id"],
        "after": new["assembly_id"],
        "status": "unknown" if "unknown" in statuses else "changed" if changed else "unchanged",
        "parts": parts,
        "instances": occurrences,
    }


def compare(before, after):
    before, after = _subject(before), _subject(after)
    if isinstance(before, Assembly) != isinstance(after, Assembly):
        raise model.ModelError("subject_mismatch", "after", "Expected two parts or two assemblies")
    assembly = isinstance(before, Assembly)
    return {
        "schema": "os-mech/cad-comparison/1",
        "units": "mm",
        "subject": "assembly" if assembly else "part",
        **(_assemblies(before, after) if assembly else _parts(before, after)),
    }
