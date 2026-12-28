"""Serializable geometric references with explicit, conservative rebinding outcomes."""

from __future__ import annotations

import math
from copy import deepcopy

from . import model
from .assembly import Assembly
from .engine import Part, _identity
from .exchange import _part, _unstable_instance
from .frames import _cross, _dot
from .isolation import _check_json

_SCHEMA = "os-mech/reference/1"
_ANGLE = 1e-8
_KINDS = ("face", "edge", "axis", "hole")


def _subject(subject, instance):
    if type(subject) is dict and subject.get("schema") == "os-mech/assembly/1":
        subject = Assembly(subject)
    if isinstance(subject, Assembly):
        if instance is None:
            raise model.ModelError("missing_instance", "instance", "Choose one occurrence")
        node = subject._instance(instance)
        scope = {"part": node["part"], "path": list(reversed(subject._chain(instance)))}
        return subject.parts[node["part"]], scope
    if instance is not None:
        raise model.ModelError("unknown_instance", "instance", "A single part has no instances")
    return _part(subject), None


def _reference(design_id, scope, kind, signature):
    document = {
        "schema": _SCHEMA,
        "units": "mm",
        "design_id": design_id,
        "scope": scope,
        "kind": kind,
        "signature": signature,
    }
    return {**document, "reference_id": _identity(document)}


def _inventory(part, scope, geometry):
    design_id = part.design_id
    return {
        kind: [_reference(design_id, scope, kind, item) for item in entries]
        for kind, entries in geometry.signatures().items()
    }


def catalog(subject: Part | Assembly | dict, *, instance: str | None = None) -> dict:
    """Capture face, edge, cylindrical axis and bore references in part coordinates."""
    from ._references import Geometry

    part, scope = _subject(subject, instance)
    indexed = _inventory(part, scope, Geometry(part._shape))
    return {
        "schema": "os-mech/references/1",
        "units": "mm",
        "design_id": part.design_id,
        "scope": scope,
        "references": [
            deepcopy(ref)
            for items in indexed.values()
            for ref in sorted(items, key=lambda r: r["reference_id"])
        ],
    }


def _verify(value):
    obj = model._document(
        value, "reference", _SCHEMA, ("design_id", "scope", "kind", "signature", "reference_id")
    )
    try:
        _check_json(obj, "reference")
    except RecursionError as exc:
        raise model.ModelError("invalid_reference", "reference", "Expected finite JSON") from exc
    model._name(obj["design_id"], "reference.design_id")
    if obj["kind"] not in _KINDS:
        raise model.ModelError("invalid_reference", "reference.kind", "Unknown reference kind")
    if obj["scope"] is not None:
        scope = model._object(obj["scope"], "reference.scope")
        model._fields(scope, "reference.scope", ("part", "path"))
        model._name(scope["part"], "reference.scope.part")
        for item in model._array(scope["path"], "reference.scope.path"):
            model._name(item, "reference.scope.path")
    claimed = obj["reference_id"]
    actual = _identity({k: v for k, v in obj.items() if k != "reference_id"})
    if claimed != actual:
        raise model.ModelError("invalid_reference", "reference.reference_id", "Reference changed")
    sig = model._object(obj["signature"], "reference.signature")
    kind = obj["kind"]
    try:
        # The digest catches accidental edits. Independently validate the
        # measurements used by binding, even if the digest was recomputed.
        model._name(sig["type"], "reference.signature.type")
        if kind == "face":
            model._number(sig["area_mm2"], "reference.signature.area_mm2", {}, positive=True)
        if kind != "face" or sig["type"] == "cylinder":
            model._number(sig["length_mm"], "reference.signature.length_mm", {}, positive=True)
        if sig["type"] in ("cylinder", "circle", "hole"):
            model._number(sig["radius_mm"], "reference.signature.radius_mm", {}, positive=True)
        if sig["type"] == "hole":
            if sig["access"] not in ("blind", "through", "enclosed", "unknown"):
                raise ValueError
            for key in ("start_open", "end_open"):
                if sig[key] is not None and type(sig[key]) is not bool:
                    raise ValueError
        if sig["type"] in ("cylinder", "circle"):
            model._number(sig["sweep_rad"], "reference.signature.sweep_rad", {}, positive=True)
            model._vector(sig["mid_radial"], "reference.signature.mid_radial", {}, 3)
        if sig["type"] in ("axis", "hole", "cylinder", "line", "circle", "plane"):
            key = "normal" if sig["type"] == "plane" else "axis"
            axis = model._vector(sig[key], "reference.signature." + key, {}, 3)
            if abs(math.hypot(*axis) - 1) > 1e-9:
                raise ValueError
        if sig["type"] in ("plane", "cylinder"):
            # Early cylinder references did not carry interior evidence.
            # They remain readable, but cannot certify a trim in a new design.
            points = sig.get("interior_mm", [])
            if type(points) not in (list, tuple):
                raise ValueError
            for point in points:
                point = model._vector(point, "reference.signature.interior_mm", {}, 3)
                if sig["type"] == "plane":
                    if abs(_dot(axis, _delta(point, sig["centroid_mm"]))) > 1e-6:
                        raise ValueError
                else:
                    offset = _delta(point, sig["start_mm"])
                    radius = math.hypot(*_cross(offset, axis))
                    if (
                        radius <= 0
                        or abs(radius - sig["radius_mm"]) > 1e-6
                        or not -1e-6 <= _dot(offset, axis) <= sig["length_mm"] + 1e-6
                    ):
                        raise ValueError
        if sig["type"] == "axis" and "intervals_mm" in sig:
            for item in model._array(sig["intervals_mm"], "reference.signature.intervals_mm"):
                lo, hi = model._vector(item, "reference.signature.intervals_mm", {}, 2)
                if not -1e-6 <= lo < hi <= sig["length_mm"] + 1e-6:
                    raise ValueError
        if (kind in ("hole", "axis") and sig["type"] != kind) or not _compatible(sig, sig, 0):
            raise ValueError
        if kind == "edge" and sig["type"] in ("plane", "cylinder", "hole", "axis"):
            raise ValueError
        if kind == "face" and sig["type"] in ("line", "circle", "hole", "axis"):
            raise ValueError
    except (KeyError, TypeError, ValueError, ArithmeticError, IndexError) as exc:
        raise model.ModelError(
            "invalid_reference", "reference.signature", "Invalid geometric signature"
        ) from exc
    return obj


def _delta(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def _parallel(a, b):
    return math.hypot(*_cross(a, b)) <= _ANGLE


def _range(sig, origin, axis):
    return sorted(_dot(_delta(sig[key], origin), axis) for key in ("start_mm", "end_mm"))


def _shared_span(a, b, tol):
    axis = a["axis"]
    if not _parallel(axis, b["axis"]):
        return False
    offset = _delta(b["start_mm"], a["start_mm"])
    if math.hypot(*_cross(axis, offset)) > tol:
        return False
    lo, hi = _range(b, a["start_mm"], axis)
    # Adjacent counterbore stages meet at a shoulder without sharing length.
    return min(hi, a["length_mm"]) - max(lo, 0) > 1e-9


def _axis_overlap(a, b):
    offset = _dot(_delta(b["start_mm"], a["start_mm"]), a["axis"])
    scale = _dot(a["axis"], b["axis"])
    for u, v in b.get("intervals_mm", [[0, b["length_mm"]]]):
        low, high = sorted((offset + scale * u, offset + scale * v))
        for lo, hi in a.get("intervals_mm", [[0, a["length_mm"]]]):
            if min(high, hi) - max(low, lo) > 1e-9:
                return True
    return False


def _box_overlap(a, b, tol):
    overlaps = [
        min(hi, high) - max(lo, low)
        for lo, hi, low, high in zip(a["min"], a["max"], b["min"], b["max"], strict=True)
    ]
    return min(overlaps) >= -tol and sum(x > 1e-9 for x in overlaps) >= 2


def _arc_overlap(a, b):
    if max(a["sweep_rad"], b["sweep_rad"]) >= math.tau - _ANGLE:
        return True
    u, v = a["mid_radial"], b["mid_radial"]
    separation = math.atan2(math.hypot(*_cross(u, v)), _dot(u, v))
    return separation < (a["sweep_rad"] + b["sweep_rad"]) / 2 - _ANGLE


def _compatible(old, new, tol):
    kind = old["type"]
    if kind != new["type"]:
        return False
    if kind == "plane":
        normal = old["normal"]
        return (
            _dot(normal, new["normal"]) > 0
            and _parallel(normal, new["normal"])
            and abs(_dot(normal, _delta(old["centroid_mm"], new["centroid_mm"]))) <= tol
            and _box_overlap(old["bounds_mm"], new["bounds_mm"], tol)
        )
    if kind in ("hole", "axis", "line", "cylinder"):
        if kind == "cylinder" and old["side"] != new["side"]:
            return False
        if not _shared_span(old, new, tol):
            return False
        if kind == "axis":
            return _axis_overlap(old, new)
        return kind != "cylinder" or _arc_overlap(old, new)
    if kind == "circle":
        if (
            not _parallel(old["axis"], new["axis"])
            or math.dist(old["center_mm"], new["center_mm"]) > tol
            or old["rims"] != new["rims"]
        ):
            return False
        if abs(old["radius_mm"] - new["radius_mm"]) > tol:
            # Distinguish the inner and outer rims of a hollow shaft.
            if old["neighbors"] != new["neighbors"] or not old["rims"]:
                return False
        return _arc_overlap(old, new)
    return old["geometry_sha256"] == new["geometry_sha256"]


def _partition(old, candidates, tol):
    """Report a possible subdivision only if the pieces fit inside the original span."""
    kind = old["type"]
    # A broad search radius must never turn nearby, independent holes into
    # subdivisions of a single axis.
    tol = min(tol, 1e-5)
    if not all(_compatible(old, candidate, tol) for candidate in candidates):
        return False
    if kind in ("line", "hole", "cylinder"):
        intervals = [_range(c, old["start_mm"], old["axis"]) for c in candidates]
        if (
            min(lo for lo, _ in intervals) < -tol
            or max(hi for _, hi in intervals) > old["length_mm"] + tol
        ):
            return False
        if kind == "cylinder":
            original = old["area_mm2"] / old["radius_mm"]
            amount = math.fsum(c["area_mm2"] / c["radius_mm"] for c in candidates)
        else:
            original = old["length_mm"]
            amount = math.fsum(c["length_mm"] for c in candidates)
        return amount <= original + tol
    if kind == "plane":
        box = old["bounds_mm"]
        for candidate in candidates:
            other = candidate["bounds_mm"]
            if any(
                lo < low - tol or hi > high + tol
                for low, high, lo, hi in zip(
                    box["min"], box["max"], other["min"], other["max"], strict=True
                )
            ):
                return False
        return math.fsum(c["area_mm2"] for c in candidates) <= old["area_mm2"] + tol**2
    if kind == "circle":
        return math.fsum(c["sweep_rad"] for c in candidates) <= old["sweep_rad"] + _ANGLE
    return False


def _stage_conflict(original, candidate, tol):
    # A pure diameter change preserves the axial stations. If both change,
    # the surviving section might instead belong to a different bore stage.
    if original["type"] not in ("hole", "cylinder"):
        return False
    if original.get("access") == candidate.get("access") == "blind":
        end = "start_open" if _dot(original["axis"], candidate["axis"]) > 0 else "end_open"
        if original["start_open"] != candidate[end]:
            return True
    guard = min(1e-5, max(1e-7, tol))
    if abs(original["radius_mm"] - candidate["radius_mm"]) <= guard:
        return False
    lo, hi = _range(candidate, original["start_mm"], original["axis"])
    return abs(lo) > guard or abs(hi - original["length_mm"]) > guard


def _trim_overlap(reference, candidate, geometry, tolerance):
    original = reference["signature"]
    if original["type"] not in ("plane", "cylinder"):
        return True
    target = candidate["signature"]
    if reference["design_id"] == candidate["design_id"] and all(
        target.get(key) == value for key, value in original.items()
    ):
        return True
    return geometry.intersects_witnesses(target, original, tolerance)


def _bind(reference: dict, entries: list, tolerance: float, geometry, *, uncertain_scope=False):
    original = reference["signature"]
    candidates = [
        item
        for item in entries
        if item["kind"] == reference["kind"]
        and item["scope"] == reference["scope"]
        and _compatible(original, item["signature"], tolerance)
    ]
    candidates.sort(key=lambda item: item["reference_id"])
    if uncertain_scope or (
        geometry is not None
        and original["type"] == "hole"
        and any(_shared_span(original, wall, tolerance) for wall in geometry.other_inner_walls)
    ):
        status = "ambiguous"
    elif not candidates:
        status = "deleted"
    elif not all(_trim_overlap(reference, item, geometry, tolerance) for item in candidates):
        # A missing witness cannot exclude a thin surviving piece. Never
        # promote another candidate to a unique match on that basis.
        status = "ambiguous"
    elif len(candidates) == 1:
        conflict = _stage_conflict(original, candidates[0]["signature"], tolerance)
        status = "ambiguous" if conflict else "matched"
    elif _partition(original, [item["signature"] for item in candidates], tolerance):
        status = "split"
    else:
        status = "ambiguous"
    return {
        "schema": "os-mech/reference-binding/1",
        "units": "mm",
        "reference_id": reference["reference_id"],
        "tolerance_mm": tolerance,
        "status": status,
        "candidates": candidates,
        "match": deepcopy(candidates[0]) if status == "matched" else None,
    }


def resolve_reference(
    subject: Part | Assembly | dict,
    reference: dict,
    *,
    tolerance_mm: float = 1e-5,
) -> dict:
    """Find the unique compatible entity or withhold a choice and return candidates."""
    reference = _verify(reference)
    tol = model._literal(tolerance_mm, "tolerance_mm")
    if tol < 0:
        raise model.ModelError("invalid_number", "tolerance_mm", "Expected a nonnegative tolerance")
    scope = reference["scope"]
    instance = scope["path"][-1] if scope is not None else None
    uncertain = bool(scope and any(_unstable_instance(name) for name in scope["path"]))
    if type(subject) is dict and subject.get("schema") == "os-mech/assembly/1":
        subject = Assembly(subject)
    from ._references import Geometry

    try:
        part, new_scope = _subject(subject, instance)
    except model.ModelError as exc:
        if exc.code != "unknown_instance":
            raise
        if scope and isinstance(subject, Assembly):
            uncertain |= any(
                _unstable_instance(name) and row["part"] == scope["part"]
                for name, row in subject.instances.items()
            )
        return _bind(reference, [], tol, None, uncertain_scope=uncertain)
    if new_scope != scope:
        return _bind(reference, [], tol, None, uncertain_scope=uncertain)
    geometry = Geometry(part._shape)
    entries = _inventory(part, new_scope, geometry)[reference["kind"]]
    return _bind(reference, entries, tol, geometry, uncertain_scope=uncertain)
