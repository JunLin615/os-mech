"""Bind named datums to physical faces and compare them with independent criteria."""

import math
from copy import deepcopy
from typing import Any

from . import model
from .errors import KernelError

# Binding is a geometric identity test. A requirement cannot relax this search.
BIND_MM = 1e-7
BIND_DEG = 1e-7


def resolve_selector(value: object, path: str, params: dict, *, datum: bool = False) -> dict:
    """Validate a plane or cylinder support in world coordinates."""
    obj = model._object(value, path)
    kind = model._required(obj, "type", path)
    if type(kind) is not str or kind not in ("plane", "cylinder"):
        raise model.ModelError("unsupported_surface", f"{path}.type", "Expected plane or cylinder")
    key = "normal" if kind == "plane" else "axis"
    extra = () if kind == "plane" else ("radius", "side")
    qualifier = "interior_point_mm" if kind == "plane" else "axial_range_mm"
    model._fields(obj, path, ("type", "point", key, *extra), (qualifier,) if datum else ())
    point = model._vector(obj["point"], f"{path}.point", params, 3)
    direction = model._vector(obj[key], f"{path}.{key}", {}, 3)
    if abs(math.hypot(*direction) - 1) > 1e-9:
        raise model.ModelError("invalid_direction", f"{path}.{key}", "Expected a unit vector")
    result = {"type": kind, "point": point, key: direction}
    if kind == "cylinder":
        side = obj["side"]
        if type(side) is not str or side not in ("inner", "outer"):
            raise model.ModelError("invalid_side", f"{path}.side", "Expected inner or outer")
        result["side"] = side
        result["radius"] = model._number(obj["radius"], f"{path}.radius", params, positive=True)
    if qualifier in obj:
        location = f"{path}.{qualifier}"
        values = model._vector(obj[qualifier], location, params, 3 if kind == "plane" else 2)
        if kind == "cylinder" and values[0] >= values[1]:
            raise model.ModelError("invalid_limits", location, "Expected increasing axial limits")
        result[qualifier] = values
    return result


def resolve_datums(value: object, path: str, params: dict) -> dict:
    """Resolve named selectors without importing the CAD backend."""
    result = {}
    for name, spec in model._object(value, path).items():
        location = model._child(path, name)
        model._name(name, location)
        result[name] = resolve_selector(spec, location, params, datum=True)
    return result


def resolve_check(check: object, path: str) -> dict:
    """Resolve a literal interface check in the requirements document."""
    obj = model._object(check, path)
    required = ("id", "kind", "datum", "expect", "tolerance_mm", "tolerance_deg")
    model._fields(obj, path, required, ("surface_points",))
    model._name(obj["id"], f"{path}.id")
    if type(obj["kind"]) is not str or obj["kind"] != "interface":
        raise model.ModelError("unsupported_check", f"{path}.kind", "Expected 'interface'")
    model._name(obj["datum"], f"{path}.datum")
    result = {**obj, "expect": resolve_selector(obj["expect"], f"{path}.expect", {})}
    for key in ("tolerance_mm", "tolerance_deg"):
        number = model._literal(obj[key], f"{path}.{key}")
        if number < 0 or (key == "tolerance_deg" and number > 180):
            raise model.ModelError("invalid_number", f"{path}.{key}", "Invalid tolerance")
        result[key] = number
    if "surface_points" in obj:
        location = f"{path}.surface_points"
        result["surface_points"] = [
            model._vector(point, f"{location}[{i}]", {}, 3)
            for i, point in enumerate(model._array(obj["surface_points"], location))
        ]
    return result


def _dot(a: list, b: list) -> float:
    return sum(x * y for x, y in zip(a, b, strict=True))


def _cross_length(a: list, b: list) -> float:
    return math.hypot(
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _deviation(actual: dict, expected: dict) -> dict:
    """Measure position at the expected anchor and direction independently."""
    cylinder = actual["type"] == "cylinder"
    direction = "axis" if cylinder else "normal"
    a, b = actual[direction], expected[direction]
    dot = _dot(a, b)
    angle = math.degrees(math.atan2(_cross_length(a, b), abs(dot) if cylinder else dot))
    delta = [x - y for x, y in zip(expected["point"], actual["point"], strict=True)]
    result = {
        "offset_mm": _cross_length(delta, a) if cylinder else abs(_dot(delta, a)),
        "angle_deg": angle,
    }
    if cylinder:
        result["radius_error_mm"] = abs(actual["radius"] - expected["radius"])
    if not all(map(math.isfinite, result.values())):
        raise KernelError("surface_failed", "Non-finite support deviation")
    return result


def _at_most(measured: float, limit: float) -> bool:
    # Subtracting two world coordinates can round a boundary value upward.
    # Cap both relative and absolute slack. A zero limit stays exact.
    return measured - limit <= min(1e-9, limit * 1e-11)


def _within(deviation: dict, mm: float, degrees: float) -> bool:
    return (
        _at_most(deviation["offset_mm"], mm)
        and _at_most(deviation["angle_deg"], degrees)
        and _at_most(deviation.get("radius_error_mm", 0), mm)
    )


def matches(actual: dict, selector: dict) -> bool:
    """Test an analytic support without consulting its centroid, area or traversal order."""
    return (
        actual["type"] == selector["type"]
        and actual.get("side") == selector.get("side")
        and _within(_deviation(actual, selector), BIND_MM, BIND_DEG)
    )


def _trim_indices(selector, measurements):
    """Filter only by explicit trim evidence. Preserve ties before testing coverage."""
    if "interior_point_mm" in selector:
        return [
            i
            for i, row in enumerate(measurements)
            if row["interior"] is True and 0 <= row["plane_distance_mm"] <= BIND_MM
        ]
    lo, hi = selector["axial_range_mm"]
    hits = []
    for i, row in enumerate(measurements):
        start, end = row["axial_span_mm"]
        overlap = min(end, hi) - max(start, lo)
        if overlap > 0:
            hits.append(i)
    if len(hits) == 1:
        start, end = measurements[hits[0]]["axial_span_mm"]
        if start > lo + BIND_MM or end < hi - BIND_MM:
            return []
        if min(end, hi) - max(start, lo) <= BIND_MM:
            raise KernelError("datum_precision", "Insufficient shared axial span")
    return hits


def _error(exc: KernelError) -> dict:
    return {"code": exc.code, "feature": exc.feature, "message": str(exc)}


def _face_result(record: dict, actual: dict, measure) -> dict:
    """Compare a bound face with a fixed target and any trim witnesses."""
    expected = record["expect"]
    record["actual"] = deepcopy(actual)
    if actual["type"] != expected["type"]:
        return {**record, "status": "fail", "reason": "type_mismatch"}
    deviation = _deviation(actual, expected)
    record.update(deviation)
    if actual.get("side") != expected.get("side"):
        return {**record, "status": "fail", "reason": "side_mismatch"}
    if not _within(deviation, record["tolerance_mm"], record["tolerance_deg"]):
        return {**record, "status": "fail", "reason": "support_mismatch"}
    if "surface_points" in record:
        distances = measure(record["surface_points"])
        record["surface_distances_mm"] = distances
        if not _at_most(max(distances), record["tolerance_mm"]):
            return {**record, "status": "fail", "reason": "surface_point_mismatch"}
    return {**record, "status": "pass", "reason": "interface_preserved"}


class Query:
    """One immutable shape and one set of resolved selectors for a report."""

    def __init__(self, shape: Any, datums: dict):
        from . import _surfaces

        self._datums = deepcopy(datums)
        self._matches = {}
        self._trims = {}
        self._failure = None
        try:
            self._catalog = _surfaces.Catalog(shape)
        except KernelError as exc:
            self._failure = exc

    def describe(self) -> dict:
        if self._failure:
            raise self._failure
        return self._catalog.describe()

    def _binding(self, name: str) -> tuple[str, list]:
        if name not in self._datums:
            return "missing", []
        if self._failure:
            raise self._failure
        if name not in self._matches:
            selector = self._datums[name]
            faces = self._catalog.matching(selector)
            if "interior_point_mm" in selector or "axial_range_mm" in selector:
                measures = [face.measure_trim(selector) for face in faces]
                faces = [faces[i] for i in _trim_indices(selector, measures)]
                self._trims[name] = measures
            self._matches[name] = faces
        faces = self._matches[name]
        return {0: "not_found", 1: "resolved"}.get(len(faces), "ambiguous"), faces

    def inspect(self) -> dict:
        """Report every candidate, withholding a selection when several match."""
        result = {}
        for name, selector in self._datums.items():
            record = {"selector": deepcopy(selector)}
            try:
                status, faces = self._binding(name)
                candidates = [deepcopy(face.info) for face in faces]
                record.update(status=status, candidates=candidates)
                if name in self._trims:
                    record["trim_measurements"] = deepcopy(self._trims[name])
            except KernelError as exc:
                record.update(status="unknown", candidates=[], error=_error(exc))
            result[name] = record
        return result

    def check(self, check: dict) -> dict:
        """Test the unique physical face, independently of the candidate's selector."""
        record = deepcopy(check)
        try:
            status, faces = self._binding(check["datum"])
            record["datum_status"] = status
            if status != "resolved":
                verdict = "unknown" if status == "ambiguous" else "fail"
                return {**record, "status": verdict, "reason": f"datum_{status}"}
            face = faces[0]
            return _face_result(record, face.info, face.point_distances)
        except KernelError as exc:
            record.setdefault("datum_status", "unknown")
            return {
                **record,
                "status": "unknown",
                "reason": "measurement_failed",
                "error": _error(exc),
            }


def inspect(shape: Any, datums: dict) -> dict:
    return Query(shape, datums).inspect()


def check(shape: Any, datums: dict, check: dict) -> dict:
    return Query(shape, datums).check(check)
