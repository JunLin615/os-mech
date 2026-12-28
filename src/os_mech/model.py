"""Validate OS Mech documents and resolve parameters before calling the kernel."""

import json
import math
import sys
from itertools import pairwise

from . import _advanced_fields, solids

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

OPERATIONS = {
    **BASE_OPERATIONS,
    **solids.OPERATIONS,
    **_advanced_fields.OPERATIONS,
    "brep": ("data", "sha256"),
}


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


def _scalar(value, path):
    """Recognize only concrete NumPy numeric scalars, without importing NumPy."""
    cls = type(value)
    if cls is int or cls is float:
        return value
    numpy = sys.modules.get("numpy")
    # A user-defined class can claim to be numpy.float64. Check type identity
    # before accessing dtype or invoking any conversion method on the value.
    if numpy is None or type(cls) is not type or vars(numpy).get(cls.__name__) is not cls:
        return value
    if cls is numpy.ndarray:
        raise ModelError(
            "invalid_type", path, "Got numpy.ndarray. Use .tolist() to supply plain Python data"
        )
    if issubclass(cls, numpy.generic):
        kind = value.dtype.kind
        if kind in ("i", "u"):  # np.timedelta64 also registers as an integer.
            return int(value)
        if kind == "f":
            # longdouble.item() can itself be a longdouble. Preserve every
            # represented bit, including when this platform has extended precision.
            try:
                number = float(value)
                if math.isfinite(number) and number == value:
                    return number
            except ArithmeticError:
                pass
            raise ModelError(
                "invalid_number",
                path,
                f"Expected a finite, lossless float from numpy.{cls.__name__}",
            )
    return value


def finite_number(value: object, path: str) -> float:
    """Validate a dimension or coordinate and return its exact finite binary64 value."""
    value = _scalar(value, path)
    if type(value) is float or type(value) is int:
        try:
            number = float(value)
            if math.isfinite(number) and number == value:
                return number
        except OverflowError:
            pass  # An arbitrary-precision Python integer may exceed the kernel's range.
    raise ModelError(
        "invalid_number",
        path,
        f"Expected a finite, exactly representable number, got {type(value).__name__}",
    )


_literal = finite_number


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


def _container_error(value, path, expected):
    cls = type(value)
    message = f"Expected {expected}, got {cls.__module__}.{cls.__name__}"
    numpy = sys.modules.get("numpy")
    if numpy is not None and cls is vars(numpy).get("ndarray"):
        message += ". Use .tolist() to supply plain Python data"
    return ModelError("invalid_type", path, message)


def _object(value: object, path: str) -> dict:
    if type(value) is not dict:
        raise _container_error(value, path, "an object with string keys")
    if any(type(key) is not str for key in value):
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


def _array(value: object, path: str, *, allow_empty: bool = False) -> list | tuple:
    if type(value) is not list and type(value) is not tuple:
        raise _container_error(value, path, "a list or tuple")
    if not allow_empty and not value:
        raise ModelError("invalid_type", path, "Expected a nonempty array")
    return value


def normalize_numbers(value, path: str = ""):
    """Copy a finite JSON tree, mapping NumPy scalars to their native numeric types.

    Preserve integer tokens for counts, seeds and source identities. Validate
    string keys before copying, and never consult user conversion protocols.
    """
    try:
        return _plain(value, path)
    except RecursionError as exc:
        raise ModelError("nested_document", path, "Input hierarchy too deep or cyclic") from exc


def _plain(value, path):
    if type(value) is dict:
        return {k: _plain(v, _child(path, k)) for k, v in _object(value, path).items()}
    if type(value) is list or type(value) is tuple:
        return [_plain(v, f"{path}[{i}]") for i, v in enumerate(value)]
    if type(value) is str:
        try:
            value.encode("utf-8")
        except UnicodeEncodeError as exc:
            raise ModelError("invalid_text", path, "Expected Unicode scalar values") from exc
        return value
    if value is None or type(value) is bool:
        return value
    value = _scalar(value, path)
    if type(value) is not float and type(value) is not int:
        raise ModelError("invalid_type", path, f"Expected a JSON value, got {type(value).__name__}")
    # A valid integer seed may not fit in a float exactly. Only coordinates
    # and dimensions need the additional precision check in finite_number().
    try:
        if math.isfinite(value):
            return value
    except OverflowError:
        pass
    raise ModelError("invalid_number", path, "Expected a finite number")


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
    _fields(
        obj, path, ("id", "op", *OPERATIONS[op]), ("frame", *_advanced_fields.OPTIONAL.get(op, ()))
    )
    node = {"id": name, "op": op}
    if "frame" in obj:
        node["frame"] = _placement(obj["frame"], f"{path}.frame", params, frames)
    if op == "brep":
        from .exchange import resolve_brep

        return {**node, **resolve_brep(obj, path, params)}
    if op in solids.OPERATIONS:
        return {**node, **solids.resolve_feature(obj, path, params, seen, frames)}
    if op in _advanced_fields.OPERATIONS:
        from . import advanced

        return {**node, **advanced.resolve_feature(obj, path, params, seen)}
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
    from .parameters import resolve_parameters

    params = resolve_parameters(doc.get("parameters", {}), overrides, param_path)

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
