"""Shared units, evidence conventions and closed, finite JSON inputs."""

from __future__ import annotations

import hashlib
import json
from importlib.metadata import version
from typing import NoReturn

from os_mech import Frame, ModelError, engine
from os_mech.model import finite_number, normalize_numbers

VERSION = version("os-mech")


def invalid(path: str, message: str, code: str = "invalid_value") -> NoReturn:
    raise ModelError(code, path, message)


def name(value, path):
    if type(value) is not str or not value.strip() or not value.isprintable():
        invalid(path, "Expected nonblank printable text", "invalid_text")
    return value


def number(value, path, *, positive=False, nonnegative=False):
    value = finite_number(value, path)
    if positive and value <= 0:
        invalid(path, "Expected a positive value", "invalid_number")
    if nonnegative and value < 0:
        invalid(path, "Expected a nonnegative value", "invalid_number")
    return value


def positive(value, path):
    return number(value, path, positive=True)


def choice(value, options, path):
    if name(value, path) not in options:
        invalid(path, "Expected one of " + ", ".join(sorted(options)), "unknown_option")
    return value


def fields(obj, path, required=(), optional=()):
    if type(obj) is not dict or any(type(key) is not str for key in obj):
        invalid(path, "Expected a JSON object", "invalid_type")
    for key in required:
        if key not in obj:
            invalid(f"{path}.{key}", "Required field", "missing_field")
    for key in obj:
        if key not in required and key not in optional:
            invalid(f"{path}.{key}", "Unexpected field", "unknown_field")
    return obj


def array(value, path):
    if type(value) is not list and type(value) is not tuple:
        invalid(path, "Expected a list or tuple. For numpy.ndarray use .tolist()", "invalid_type")
    if not value:
        invalid(path, "Expected a nonempty array", "invalid_type")
    return value


def frame_of(value):
    if value is None:
        return Frame.identity()
    if isinstance(value, Frame):
        return value
    return Frame.from_dict(value)


def digest(obj):
    """Pin inputs separately from generated geometry, even when geometry is identical."""
    try:
        data = json.dumps(
            normalize_numbers(obj), allow_nan=False, sort_keys=True, separators=(",", ":")
        )
    except (ValueError, TypeError, RecursionError) as exc:
        raise ModelError("invalid_json", "$", "Expected finite JSON data") from exc
    return "sha256:" + hashlib.sha256(data.encode("ascii")).hexdigest()


def packet(schema, **data):
    from ._data import CATALOG_ID

    result = {
        "schema": f"os-mech-kit/{schema}/1",
        "units": "mm",
        "kit_version": VERSION,
        "catalog_id": CATALOG_ID,
        **data,
    }
    # Some packets also preserve caller inputs (dimensions, policies, editable
    # designs). A successful json.dumps alone would leave numpy.float64 in them.
    try:
        return normalize_numbers(result)
    except (ValueError, TypeError, RecursionError) as exc:
        raise ModelError("invalid_json", "$", "Result exceeds JSON limits") from exc


def status(checks):
    states = {check["status"] for check in checks}
    return next((s for s in ("fail", "unknown", "pass") if s in states), "not_run")


def clearance(part, label, region, minimum=0, *, nominal_contact=None):
    """Measure one solid pair. Only explicitly named contact can be admissible."""
    report = part.report(
        {
            "schema": "os-mech/requirements/1",
            "units": "mm",
            "checks": [
                {"id": label, "kind": "clearance", "against": region, "minimum_mm": minimum}
            ],
        }
    )
    check = report["checks"][0]
    # An older engine may only report an empty Boolean. Keep that unknown.
    allowed = getattr(engine, "can_allow_contact", None)
    if nominal_contact and minimum == 0 and callable(allowed) and allowed(check):
        check = {
            **check,
            "status": "pass",
            "reason": "nominal_contact_allowed",
            "allowance": nominal_contact,
        }
    return {"subject_id": part.design_id, "requirements_id": report["requirements_id"], **check}


def design(*features, frame=None):
    items = list(features)
    if frame is not None:
        items.append(
            {
                "id": "placed",
                "op": "transform",
                "source": items[-1]["id"],
                "frame": frame_of(frame).to_dict(),
            }
        )
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": items,
        "result": items[-1]["id"],
    }


def turn(profile, *, frame=None, tag="solid"):
    return design({"id": tag, "op": "revolve", "profile": profile}, frame=frame)


def tube(inner, outer, low, high, *, frame=None, tag="ring"):
    return turn([[inner, low], [outer, low], [outer, high], [inner, high]], frame=frame, tag=tag)
