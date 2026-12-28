"""Measure planar sections and finite stock probes without exposing native objects."""

import math

from . import model
from .engine import Part
from .errors import KernelError
from .frames import Frame


def _unknown(exc: KernelError) -> dict:
    return {
        "status": "unknown",
        "reason": exc.code,
        "error": {"code": exc.code, "message": str(exc)},
    }


def section(part: Part, frame: Frame | dict, *, deflection_mm: float = 0.02) -> dict:
    """Intersect a solid with the XY plane of a world frame. Return local XY geometry."""
    if not isinstance(frame, Frame):
        frame = Frame.from_dict(frame)
    deflection = model._number(deflection_mm, "deflection_mm", {}, positive=True)
    record = {
        "schema": "os-mech/section/1",
        "design_id": part.design_id,
        "frame": frame.to_dict(),
        "deflection_mm": deflection,
    }
    from . import _section

    try:
        result = _section.slice_solid(part._shape, frame, deflection)
    except KernelError as exc:
        return {**record, **_unknown(exc), "regions": [], "area_mm2": None, "perimeter_mm": None}
    return {**record, "status": "ok" if result["regions"] else "empty", **result}


def material_intervals(part: Part, start: list | tuple, end: list | tuple) -> dict:
    """Measure complete, transverse material intervals along a finite segment in world XYZ."""
    start = model._vector(start, "start", {}, 3)
    end = model._vector(end, "end", {}, 3)
    length = math.dist(start, end)
    if not math.isfinite(length) or length <= 0:
        raise model.ModelError("invalid_probe", "end", "Expected a finite positive probe length")
    record = {
        "schema": "os-mech/material-intervals/1",
        "design_id": part.design_id,
        "start": start,
        "end": end,
        "length_mm": length,
        "events": [],
    }
    from . import _section

    try:
        intervals = _section.probe(part._shape, start, end, length, record["events"])
    except KernelError as exc:
        return {**record, **_unknown(exc), "intervals": []}
    return {**record, "status": "ok" if intervals else "empty", "intervals": intervals}
