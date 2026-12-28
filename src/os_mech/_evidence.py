"""Reapply nominal policies to worker evidence without trusting a verdict label."""

import math

from . import engine, interfaces, model, rules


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
        if len(values) != len(points) or any(model._literal(d, "distance") < 0 for d in values):
            raise ValueError("Invalid witness measurements")
        return values

    return item == interfaces._face_result(base, actual, distances)


def _trim_binding(datum):
    """Repeat the worker's trim decision without importing Open CASCADE."""
    selector = datum["selector"]
    if "axial_range_mm" not in selector and "interior_point_mm" not in selector:
        return True
    if datum["status"] == "unknown":
        return not datum["candidates"] and "error" in datum
    measurements = datum["trim_measurements"]
    for record in measurements:
        if "axial_range_mm" in selector:
            lo, hi = model._vector(record["axial_span_mm"], "axial_span_mm", {}, 2)
            if lo >= hi:
                return False
        elif (
            type(record["interior"]) is not bool
            or model._literal(record["plane_distance_mm"], "plane_distance_mm") < 0
        ):
            return False
    indices = interfaces._trim_indices(selector, measurements)
    expected = {0: "not_found", 1: "resolved"}.get(len(indices), "ambiguous")
    return (
        datum["status"] == expected
        and [face["bounds_mm"] for face in datum["candidates"]]
        == [measurements[i]["bounds_mm"] for i in indices]
        and all(interfaces.matches(face, selector) for face in datum["candidates"])
    )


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
