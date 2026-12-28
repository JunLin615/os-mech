"""Validate OS Mech documents and resolve parameters before calling the kernel."""

import json
import math
from itertools import pairwise

from . import solids

BASE_OPERATIONS: dict[str, tuple[str, ...]] = {
    "box": ("origin", "size"),
    "cylinder": ("origin", "radius", "height"),
    "extrude": ("profile", "z", "height"),
    "revolve": ("profile",),
    "cut": ("left", "right"),
    "fuse": ("left", "right"),
    "common": ("left", "right"),
    "transform": ("source", "frame"),
    "loft": ("sections", "ruled"),
    "sweep": ("profile", "path"),
    "shell": ("source", "openings", "thickness"),
    "fillet": ("source", "edges", "radius"),
    "chamfer": ("source", "edges", "distance"),
}

OPERATIONS = {**BASE_OPERATIONS, **solids.OPERATIONS}


class ModelError(ValueError):
    """An invalid input with a stable error code and a path in the input document."""

    def __init__(self, code: str, path: str, message: str):
        super().__init__(message)
        self.code = code
        self.path = path or "$"


def _pairs(pairs: list[tuple[str, object]]) -> dict:
    result = {}
    for key, value in pairs:
        if key in result:
            raise ModelError("duplicate_key", "$", f"Duplicate JSON key {key!r}")
        result[key] = value
    return result


def _literal(value: object, path: str) -> float:
    if type(value) in (int, float):
        try:
            if math.isfinite(value):
                return float(value)
        except OverflowError:
            pass  # An arbitrary-precision Python integer may exceed the kernel's range.
    raise ModelError("invalid_number", path, "Expected a finite number")


def _json_float(token: str) -> float:
    return _literal(float(token), "$")


def loads(text: str) -> object:
    """Decode strict JSON, including nested duplicate-key and float overflow checks."""
    if type(text) is not str:
        raise ModelError("invalid_json", "$", "Expected JSON text")
    try:
        return json.loads(
            text, object_pairs_hook=_pairs, parse_float=_json_float, parse_constant=_json_float
        )
    except ModelError:
        raise
    except (ValueError, RecursionError) as exc:
        raise ModelError("invalid_json", "$", str(exc)) from exc


def _child(path: str, key: str) -> str:
    return f"{path}.{key}" if path else key


def _object(value: object, path: str) -> dict:
    if type(value) is not dict or any(type(key) is not str for key in value):
        raise ModelError("invalid_type", path, "Expected an object with string keys")
    # A raw Python surrogate pair could silently become a different parameter
    # name when the JSON document crosses a process boundary.
    try:
        for key in value:
            if not key.isascii():
                key.encode("utf-8")
    except UnicodeEncodeError as exc:
        raise ModelError("invalid_text", path, "Expected Unicode scalar values in keys") from exc
    return value


def _array(value: object, path: str) -> list | tuple:
    if type(value) not in (list, tuple) or not value:
        raise ModelError("invalid_type", path, "Expected a nonempty array")
    return value


def _required(obj: dict, key: str, path: str) -> object:
    if key not in obj:
        raise ModelError("missing_field", _child(path, key), f"Missing field {key!r}")
    return obj[key]


def _fields(obj: dict, path: str, required: tuple, optional: tuple = ()) -> None:
    for key in required:
        _required(obj, key, path)
    for key in obj:
        if key not in required and key not in optional:
            raise ModelError("unknown_field", _child(path, key), f"Unexpected field {key!r}")


def _document(value: object, path: str, schema: str, fields: tuple, optional: tuple = ()) -> dict:
    obj = _object(value, path)
    _fields(obj, path, ("schema", "units", *fields), optional)
    if type(obj["schema"]) is not str or obj["schema"] != schema:
        raise ModelError("unsupported_schema", _child(path, "schema"), f"Expected {schema!r}")
    if type(obj["units"]) is not str or obj["units"] != "mm":
        raise ModelError("unsupported_units", _child(path, "units"), "Expected 'mm'")
    return obj


def _name(value: object, path: str) -> str:
    if type(value) is not str or not value.strip() or not value.isprintable():
        raise ModelError("invalid_id", path, "Expected a nonblank printable name")
    return value


def _new_id(obj: dict, path: str, seen: set[str]) -> str:
    name = _name(_required(obj, "id", path), f"{path}.id")
    if name in seen:
        raise ModelError("duplicate_id", f"{path}.id", f"Duplicate ID {name!r}")
    return name


def _reference(value: object, path: str, seen: set[str]) -> str:
    name = _name(value, path)
    if name not in seen:
        raise ModelError("unknown_feature", path, f"No preceding feature named {name!r}")
    return name


def _number(value: object, path: str, params: dict, positive: bool = False) -> float:
    if type(value) is str and value.startswith("$"):
        if value[1:] not in params:
            raise ModelError("unknown_parameter", path, f"Undeclared parameter {value[1:]!r}")
        value = params[value[1:]]
    number = _literal(value, path)
    if positive and number <= 0:
        raise ModelError("invalid_number", path, "Expected a positive dimension")
    return number


def _vector(value: object, path: str, params: dict, length: int, positive: bool = False) -> list:
    values = _array(value, path)
    if len(values) != length:
        raise ModelError("invalid_type", path, f"Expected {length} coordinates")
    return [_number(v, f"{path}[{i}]", params, positive) for i, v in enumerate(values)]


def _profile(value: object, path: str, params: dict, revolve: bool) -> list:
    points = []
    for i, raw in enumerate(_array(value, path)):
        point = _vector(raw, f"{path}[{i}]", params, 2)
        if revolve and point[0] < 0:
            raise ModelError("invalid_number", f"{path}[{i}][0]", "Radius must be nonnegative")
        points.append(point)
    if len(points) < 3 or len(set(map(tuple, points))) != len(points):
        raise ModelError("invalid_profile", path, "Expected at least three points, no repeats")
    # Translate to the first vertex to reduce cancellation. The closing term is then zero.
    x0, y0 = points[0]
    area2 = sum((x - x0) * (v - y0) - (y - y0) * (u - x0) for (x, y), (u, v) in pairwise(points))
    if not math.isfinite(area2) or area2 == 0:
        raise ModelError("invalid_profile", path, "Expected a finite, nonzero polygon area")
    return points


def _placement(value: object, path: str, params: dict, frames: dict) -> dict:
    from .frames import resolve_frame

    if type(value) is str:
        if value not in frames:
            raise ModelError("unknown_frame", path, f"No frame named {value!r}")
        value = frames[value]
    return resolve_frame(value, path, params)


def _feature(raw: object, path: str, params: dict, seen: set[str], frames: dict) -> dict:
    obj = _object(raw, path)
    name = _new_id(obj, path, seen)
    op = _required(obj, "op", path)
    if type(op) is not str or op not in OPERATIONS:
        raise ModelError("unsupported_op", f"{path}.op", "Unsupported feature operation")
    _fields(obj, path, ("id", "op", *OPERATIONS[op]), ("frame",))
    node = {"id": name, "op": op}
    if "frame" in obj:
        node["frame"] = _placement(obj["frame"], f"{path}.frame", params, frames)
    if op in solids.OPERATIONS:
        return {**node, **solids.resolve_feature(obj, path, params, seen, frames)}
    if op in ("loft", "sweep"):
        from .profiles import resolve_feature

        return {**node, **resolve_feature(obj, path, params)}
    if op in ("shell", "fillet", "chamfer"):
        from .finishing import resolve_feature

        node["source"] = _reference(obj["source"], f"{path}.source", seen)
        return {**node, **resolve_feature(obj, path, params)}
    for field in OPERATIONS[op]:
        value, location = obj[field], f"{path}.{field}"
        if field == "frame":
            continue
        if field in ("left", "right", "source"):
            node[field] = _reference(value, location, seen)
        elif field in ("origin", "size"):
            node[field] = _vector(value, location, params, 3, positive=field == "size")
        elif field == "profile":
            from .profiles import resolve_profile

            node[field] = resolve_profile(value, location, params, revolve=op == "revolve")
        else:
            node[field] = _number(value, location, params, positive=field in ("radius", "height"))
    return node


def _resolve(design: dict, overrides: dict | None, path: str) -> dict:
    doc = _document(
        design, path, "os-mech/design/1", ("features", "result"), ("parameters", "frames", "datums")
    )
    param_path = _child(path, "parameters")
    params = {}
    for name, value in _object(doc.get("parameters", {}), param_path).items():
        location = f"{param_path}.{name}"
        _name(name, location)
        if "=" in name:
            raise ModelError("invalid_id", location, "Parameter names cannot contain '='")
        params[name] = _literal(value, location)
    if overrides is not None:
        for name, value in _object(overrides, "overrides").items():
            if name not in params:
                raise ModelError("unknown_parameter", f"overrides.{name}", "Undeclared parameter")
            params[name] = _literal(value, f"overrides.{name}")

    resolved = {**doc, "parameters": params}
    if "frames" in doc:
        from .frames import resolve_frames

        resolved["frames"] = resolve_frames(doc["frames"], _child(path, "frames"), params)
    if "datums" in doc:
        from .interfaces import resolve_datums

        resolved["datums"] = resolve_datums(doc["datums"], _child(path, "datums"), params)

    feature_path = _child(path, "features")
    seen = set()
    features = []
    for i, raw in enumerate(_array(doc["features"], feature_path)):
        feature = _feature(raw, f"{feature_path}[{i}]", params, seen, resolved.get("frames", {}))
        seen.add(feature["id"])
        features.append(feature)
    _reference(doc["result"], _child(path, "result"), seen)
    return {**resolved, "features": features}


def resolve(design: dict, overrides: dict | None = None) -> dict:
    """Return an independent design with every feature parameter reference resolved."""
    return _resolve(design, overrides, "")


def resolve_requirements(requirements: dict) -> dict:
    """Validate independent checks, resolving each reference design in its own scope."""
    raw_doc = _object(requirements, "")
    if raw_doc.get("schema") == "os-mech/rules/1":
        from .rules import resolve_pack

        doc = resolve_pack(raw_doc)
    else:
        doc = _document(raw_doc, "", "os-mech/requirements/1", ("checks",))
    seen = set()
    checks = []
    for i, raw in enumerate(_array(doc["checks"], "checks")):
        path = f"checks[{i}]"
        check = _object(raw, path)
        name = _new_id(check, path, seen)
        seen.add(name)
        kind = _required(check, "kind", path)
        if type(kind) is str and kind == "wall":
            from .rules import resolve_wall

            checks.append(resolve_wall(check, path))
            continue
        if type(kind) is str and kind == "interface":
            from .interfaces import resolve_check

            checks.append(resolve_check(check, path))
            continue
        if type(kind) is not str or kind != "clearance":
            raise ModelError("unsupported_check", f"{path}.kind", "Unsupported requirement")
        _fields(check, path, ("id", "kind", "against", "minimum_mm"))
        minimum = _literal(check["minimum_mm"], f"{path}.minimum_mm")
        if minimum < 0:
            raise ModelError("invalid_number", f"{path}.minimum_mm", "Minimum must be nonnegative")
        against = _resolve(check["against"], None, f"{path}.against")
        checks.append({**check, "minimum_mm": minimum, "against": against})
    return {**doc, "checks": checks}
