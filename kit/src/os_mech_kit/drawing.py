"""Geometry-bound drawing data. The caller supplies design intent and tolerances."""

from __future__ import annotations

import math
from copy import deepcopy

from os_mech import Part, build, resolve_reference

from ._base import array, choice, digest, fields, invalid, name, number, packet, positive, status

_OPERATIONS = (
    "drill",
    "tap",
    "ream",
    "bore",
    "counterbore",
    "countersink",
    "mill",
    "turn",
    "finish",
    "print",
)
_MEASURES = {
    "diameter": ("circle", "cylinder", "hole"),
    "radius": ("circle", "cylinder", "hole"),
    "length": ("line", "circle", "axis", "hole", "cylinder"),
    "plane_distance": ("plane",),
    "axis_distance": ("axis", "hole", "cylinder"),
    "normal_angle": ("plane",),
}
_BINARY = ("plane_distance", "axis_distance", "normal_angle")


def _dot(u, v):
    return math.fsum(a * b for a, b in zip(u, v, strict=True))


def _measure(key, a, b):
    if key in ("diameter", "radius"):
        return a["radius_mm"] * (2 if key == "diameter" else 1)
    if key == "length":
        return a["length_mm"]
    if key == "normal_angle":
        return math.degrees(math.acos(max(-1, min(1, _dot(a["normal"], b["normal"])))))
    direction, keypoint = (
        ("normal", "centroid_mm") if key == "plane_distance" else ("axis", "start_mm")
    )
    u, v = a[direction], b[direction]
    sign = -1 if _dot(u, v) < 0 else 1
    if math.dist(u, [sign * x for x in v]) > 1e-8:
        return None
    delta = [p - q for p, q in zip(a[keypoint], b[keypoint], strict=True)]
    axial = _dot(u, delta)
    if key == "plane_distance":
        return abs(axial)
    return math.dist(delta, [axial * x for x in u])


def _limits(row, path, value):
    if "nominal" not in row and "deviations" not in row:
        return {"limits": None, "within_limits": None}
    if not {"nominal", "deviations"} <= row.keys():
        invalid(path, "Supply nominal and signed deviations together")
    nominal = number(row["nominal"], path + ".nominal", nonnegative=True)
    deviations = array(row["deviations"], path + ".deviations")
    if len(deviations) != 2:
        invalid(path + ".deviations", "Expected a lower and upper deviation")
    low, high = (nominal + number(x, path + ".deviations") for x in deviations)
    if low < 0 or low > high:
        invalid(path + ".deviations", "Expected increasing, nonnegative resulting limits")
    # Allow a single floating-point spacing for decimal addition at the limits.
    within = (
        None
        if value is None
        else math.nextafter(low, -math.inf) <= value <= math.nextafter(high, math.inf)
    )
    return {"limits": [low, high], "within_limits": within}


def _compile(rows):
    ids, labels = set(), {}
    for index, row in enumerate(array(rows, "annotations")):
        path = f"annotations[{index}]"
        if type(row) is not dict or "kind" not in row:
            invalid(path, "Expected an annotation with a kind")
        kind = choice(row["kind"], ("datum", "dimension", "machining"), path + ".kind")
        required = ("id", "kind", "target")
        if kind == "datum":
            fields(row, path, (*required, "label"))
            label = name(row["label"], path + ".label")
            if label in labels:
                invalid(path + ".label", "Duplicate datum label", "duplicate_id")
            labels[label] = index
        elif kind == "machining":
            fields(row, path, (*required, "operation", "note"), ("datums", "roughness_ra_um"))
            choice(row["operation"], _OPERATIONS, path + ".operation")
            name(row["note"], path + ".note")
            if "roughness_ra_um" in row:
                positive(row["roughness_ra_um"], path + ".roughness_ra_um")
        else:
            fields(
                row, path, (*required, "measurement"), ("other", "nominal", "deviations", "datums")
            )
            metric = choice(row["measurement"], _MEASURES, path + ".measurement")
            if (metric in _BINARY) != ("other" in row):
                invalid(path, "Supply other exactly for two-target dimensions")
            _limits(row, path, None)
        if name(row["id"], path + ".id") in ids:
            invalid(path + ".id", "Duplicate annotation", "duplicate_id")
        ids.add(row["id"])
    for row in rows:
        if "datums" in row:
            seen = set()
            for label in array(row["datums"], "datums"):
                if name(label, "datums") not in labels or label in seen:
                    invalid("datums", "Expected unique declared datum labels")
                seen.add(label)
    return labels


def annotate(design, annotations, *, source, revision, tolerance_mm=1e-5):
    """Rebind full OS Mech reference records and remeasure dimensions on a single part."""
    name(source, "source")
    name(revision, "revision")
    tolerance = number(tolerance_mm, "tolerance_mm", nonnegative=True)
    labels = _compile(annotations)
    part = design if isinstance(design, Part) else build(design)
    cache = {}
    rows = []
    for index, row in enumerate(annotations):
        path = f"annotations[{index}]"
        bindings = []
        for field in ("target", "other"):
            if field not in row:
                continue
            ref = row[field]
            # Cache by all submitted fields. A claimed reference_id alone
            # must not let a modified second reference bypass validation.
            key = digest(ref)
            if key not in cache:
                cache[key] = resolve_reference(part, ref, tolerance_mm=tolerance)
            bindings.append(cache[key])
            support = ref["signature"]["type"]
            if row["kind"] == "datum" and support not in ("plane", "cylinder", "hole", "axis"):
                invalid(path + ".target", "Choose a plane or cylindrical support for a datum")
            if row["kind"] == "dimension" and support not in _MEASURES[row["measurement"]]:
                invalid(path + "." + field, "Target does not support the requested measurement")
        matched = all(b["status"] == "matched" for b in bindings)
        result = {
            "annotation": deepcopy(row),
            "bindings": deepcopy(bindings),
            "status": "pass" if matched else "unknown",
            "reason": "bound" if matched else "unresolved_reference",
        }
        if row["kind"] == "dimension":
            metric = row["measurement"]
            value = None
            if matched:
                a = bindings[0]["match"]["signature"]
                b = bindings[1]["match"]["signature"] if len(bindings) > 1 else None
                value = _measure(metric, a, b)
                if value is None:
                    result.update(status="unknown", reason="nonparallel_supports")
            result.update(
                value=value,
                unit="deg" if metric == "normal_angle" else "mm",
                **_limits(row, path, value),
            )
            if result["within_limits"] is False:
                result.update(status="fail", reason="outside_limits")
        rows.append(result)
    for item in rows:
        missing = [
            label
            for label in item["annotation"].get("datums", [])
            if rows[labels[label]]["status"] != "pass"
        ]
        if missing:
            item["unresolved_datums"] = missing
            if item["status"] == "pass":
                item.update(status="unknown", reason="unresolved_datums")
    return packet(
        "drawing",
        source=source,
        revision=revision,
        design_id=part.design_id,
        drawing_id=digest([source, revision, annotations]),
        tolerance_mm=tolerance,
        status=status(rows),
        annotations=rows,
        scope="part coordinates, unique bindings and nominal dimensions",
        unchecked=["manufactured variation", "process execution", "finish", "GD&T conformance"],
    )
