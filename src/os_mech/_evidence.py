"""Reapply nominal policies to worker evidence without trusting a verdict label."""

import math

from . import engine, interfaces, model, rules
from .frames import _cross, _unit


def _clearance(item: dict, check: dict) -> bool:
    base = {k: check[k] for k in ("id", "kind", "minimum_mm")}
    if "error" in item:
        return item == {**base, "status": "unknown", "error": item["error"]}
    values = {k: item[k] for k in ("gap_mm", "interference_mm3", "nearest_mm")}
    gap = model._literal(values["gap_mm"], "gap_mm")
    overlap = model._literal(values["interference_mm3"], "interference_mm3")
    nearest = values["nearest_mm"]
    if min(gap, overlap) < 0:
        return False
    if overlap:
        if gap or nearest is not None:
            return False
    else:
        left, right = (model._vector(p, "nearest_mm", {}, 3) for p in nearest)
        if not math.isclose(math.dist(left, right), gap, abs_tol=engine.CONTACT_GUARD_MM):
            return False
        if gap <= engine.CONTACT_GUARD_MM:
            if not engine._valid_contact(item):
                return False
            values["contact_evidence"] = item["contact_evidence"]
    return item == engine._clearance_result(base, values)


def _wall(item: dict, check: dict, design_id: str) -> bool:
    probe = item["measurement"]
    if (
        probe["schema"] != "os-mech/material-intervals/1"
        or probe["design_id"] != design_id
        or probe["start"] != check["start"]
        or probe["end"] != check["end"]
        or probe["length_mm"] != math.dist(check["start"], check["end"])
        or probe["status"] not in ("ok", "unknown", "empty")
        or type(probe["intervals"]) is not list
        or bool(probe["intervals"]) != (probe["status"] == "ok")
    ):
        return False
    a, b, length = probe["start"], probe["end"], probe["length_mm"]
    direction = [(y - x) / length for x, y in zip(a, b, strict=True)]
    tolerance = 64 * max(map(math.ulp, (*a, *b, length)))
    last = 0.0
    for span in probe["intervals"]:
        start = model._literal(span["start_mm"], "start_mm")
        end = model._literal(span["end_mm"], "end_mm")
        if not last < start < end < probe["length_mm"] or end - start != span["thickness_mm"]:
            return False
        for distance, key in ((start, "entry_mm"), (end, "exit_mm")):
            point = model._vector(span[key], key, {}, 3)
            expected = [x + distance * d for x, d in zip(a, direction, strict=True)]
            if math.dist(point, expected) > tolerance:
                return False
        last = end
    return item == rules._wall_result(check, probe)


def _support_distance(face, point):
    """Lower bound on distance to the trim from its infinite analytic support."""
    base = model._vector(face["point"], "point", {}, 3)
    axis_key = "normal" if face["type"] == "plane" else "axis"
    axis = _unit(model._vector(face[axis_key], axis_key, {}, 3))
    delta = [p - a for p, a in zip(point, base, strict=True)]
    height = math.fsum(x * n for x, n in zip(delta, axis, strict=True))
    if axis_key == "normal":
        return abs(height)
    radial = math.hypot(*(x - height * n for x, n in zip(delta, axis, strict=True)))
    return abs(radial - model._literal(face["radius"], "radius"))


def _possible_distances(face, points, values, datum):
    selector = datum["selector"]
    witnesses = []
    band = "axial_range_mm" in selector
    if band or "interior_point_mm" in selector:
        records = datum["trim_measurements"]
        (index,) = interfaces._trim_indices(selector, records)
        record = records[index]
        if band:
            origin, axis = selector["point"], _unit(selector["axis"])
            start, end = record["axial_span_mm"]
            witnesses = record["axial_endpoints_mm"]
            sine = math.hypot(*_cross(axis, _unit(face["axis"])))
        else:
            witnesses = [record["closest_point_mm"]]
    low, high = _trim_box(face)
    if any(a > b for a, b in zip(low, high, strict=True)):
        return False
    for point, value in zip(points, values, strict=True):
        box_distance = math.hypot(
            *(max(a - p, p - b, 0.0) for p, a, b in zip(point, low, high, strict=True))
        )
        support = _support_distance(face, point)
        lower = max(box_distance, support)
        if band:
            # A rotated world box can enclose points on a different coaxial
            # band. Use the selected trim's measured extent in selector
            # coordinates, even for an offset or reversed selector.
            t = math.fsum((p - o) * n for p, o, n in zip(point, origin, axis, strict=True))
            axial = max(start - t, t - end, 0.0)
            # Axial and radial contributions are orthogonal on the cylinder.
            # The selector may differ slightly from the actual cylinder axis.
            along = max(0.0, axial - (value + interfaces.BIND_MM) * sine)
            lower = max(lower, axial, math.hypot(along, support))
        upper = math.hypot(
            *(max(abs(a - p), abs(b - p)) for p, a, b in zip(point, low, high, strict=True))
        )
        for witness in witnesses:
            upper = min(upper, math.dist(point, witness))
        if not lower - interfaces.BIND_MM <= value <= upper + interfaces.BIND_MM:
            return False
    return True


def _interface(item: dict, check: dict, report: dict) -> bool:
    if "error" in item:
        return item["status"] == "unknown" and item["reason"] == "measurement_failed"
    datum = report.get("datums", {}).get(check["datum"])
    binding = datum["status"] if datum else "missing"
    base = {**check, "datum_status": binding}
    if binding != "resolved":
        verdict = "unknown" if binding == "ambiguous" else "fail"
        return item == {**base, "status": verdict, "reason": f"datum_{binding}"}
    (actual,) = datum["candidates"]
    if not interfaces.matches(actual, datum["selector"]):
        return False

    def distances(points):
        values = item["surface_distances_mm"]
        if (
            len(values) != len(points)
            or any(model._literal(d, "distance") < 0 for d in values)
            or not _possible_distances(actual, points, values, datum)
        ):
            raise ValueError("Invalid witness measurements")
        return values

    return item == interfaces._face_result(base, actual, distances)


def _trim_box(record):
    box = model._object(record["bounds_mm"], "bounds_mm")
    return tuple(model._vector(box[key], key, {}, 3) for key in ("min", "max"))


def _plausible_span(selector, record, low, high):
    """A projected box can exclude a claim, but cannot select an axial band."""
    start, end = model._vector(record["axial_span_mm"], "axial_span_mm", {}, 2)
    origin, axis = selector["point"], _unit(selector["axis"])
    tolerance = 64 * max(map(math.ulp, (1.0, *low, *high, *origin, start, end)))
    if start >= end or tolerance > interfaces.BIND_MM:
        return False
    endpoints = model._array(record["axial_endpoints_mm"], "axial_endpoints_mm")
    if len(endpoints) != 2:
        return False
    for position, value in zip(endpoints, (start, end), strict=True):
        point = model._vector(position, "endpoint", {}, 3)
        if not all(
            a - interfaces.BIND_MM <= p <= b + interfaces.BIND_MM
            for p, a, b in zip(point, low, high, strict=True)
        ):
            return False
        projection = math.fsum((p - o) * n for p, o, n in zip(point, origin, axis, strict=True))
        if abs(projection - value) > tolerance:
            return False
    intervals = [
        sorted(((a - p) * n, (b - p) * n))
        for a, b, p, n in zip(low, high, origin, axis, strict=True)
    ]
    left, right = (math.fsum(values) for values in zip(*intervals, strict=True))
    return start >= left - tolerance and end <= right + tolerance


def _plausible_pick(selector, record, face):
    """Project the requested pick onto the claimed plane and check its enclosure."""
    pick = selector["interior_point_mm"]
    anchor = model._vector(face["point"], "point", {}, 3)
    normal = model._vector(face["normal"], "normal", {}, 3)
    if abs(math.hypot(*normal) - 1) > 1e-9:
        return False
    direction = _unit(normal)
    offset = math.fsum((p - a) * n for p, a, n in zip(pick, anchor, direction, strict=True))
    low, high = _trim_box(face)
    closest = model._vector(record["closest_point_mm"], "closest_point_mm", {}, 3)
    if math.dist(pick, closest) > 2 * interfaces.BIND_MM:
        return False
    tolerance = min(interfaces.BIND_MM, 64 * max(map(math.ulp, (1.0, *low, *high, *pick, *anchor))))
    if not math.isfinite(offset) or abs(abs(offset) - record["plane_distance_mm"]) > tolerance:
        return False
    return all(
        a - tolerance <= p - offset * n <= b + tolerance
        for p, n, a, b in zip(pick, direction, low, high, strict=True)
    )


def _trim_binding(datum):
    """Repeat the worker's trim decision without importing Open CASCADE."""
    selector = datum["selector"]
    if "axial_range_mm" not in selector and "interior_point_mm" not in selector:
        return True
    if datum["status"] == "unknown":
        return not datum["candidates"] and "error" in datum
    measurements = model._array(datum["trim_measurements"], "trim_measurements", allow_empty=True)
    for record in measurements:
        low, high = _trim_box(record)
        if any(a > b for a, b in zip(low, high, strict=True)):
            return False
        if "axial_range_mm" in selector:
            if not _plausible_span(selector, record, low, high):
                return False
        elif (
            list(model._vector(record["sample_point_mm"], "sample_point_mm", {}, 3))
            != list(selector["interior_point_mm"])
            or type(record["interior"]) is not bool
            or model._literal(record["plane_distance_mm"], "plane_distance_mm") < 0
        ):
            return False
    indices = interfaces._trim_indices(selector, measurements)
    expected = {0: "not_found", 1: "resolved"}.get(len(indices), "ambiguous")
    candidates = model._array(datum["candidates"], "candidates", allow_empty=True)
    if datum["status"] != expected or len(candidates) != len(indices):
        return False
    for face, i in zip(candidates, indices, strict=True):
        record = measurements[i]
        if _trim_box(face) != _trim_box(record) or not interfaces.matches(face, selector):
            return False
        if "axial_range_mm" in selector and any(
            _support_distance(face, p) > interfaces.BIND_MM for p in record["axial_endpoints_mm"]
        ):
            return False
        if "interior_point_mm" in selector and not _plausible_pick(selector, record, face):
            return False
    return True


def consistent(report: dict, design: dict, criteria: dict | None) -> bool:
    """Check identity and measured claims. Geometry is still measured in the child."""
    selectors = design.get("datums", {})
    actual = {
        k: v["selector"] for k, v in model._object(report.get("datums", {}), "datums").items()
    }
    if actual != selectors:
        return False
    if not all(_trim_binding(entry) for entry in report.get("datums", {}).values()):
        return False
    if criteria is None:
        return not report["checks"] and "rules" not in report
    if criteria["schema"] == "os-mech/rules/1":
        if report.get("rules") != {k: v for k, v in criteria.items() if k != "checks"}:
            return False
    elif "rules" in report:
        return False
    for item, check in zip(report["checks"], criteria["checks"], strict=True):
        if item["kind"] != check["kind"] or item["id"] != check["id"]:
            return False
        if check["kind"] == "clearance":
            ok = _clearance(item, check)
        elif check["kind"] == "wall":
            ok = _wall(item, check, report["design_id"])
        else:
            ok = _interface(item, check, report)
        if not ok:
            return False
    return True
