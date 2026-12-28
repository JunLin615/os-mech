"""Confirm finite material crossings, including probes that end inside stock."""

from __future__ import annotations

import math

from . import engine, sections
from ._probe_bounds import Stock
from .errors import KernelError
from .frames import Frame

MIN_SPAN = 2 * engine.CONTACT_GUARD_MM


def _interval(frame: Frame, start: float, end: float, entry, exit_) -> dict:
    return {
        "start_mm": start,
        "end_mm": end,
        "thickness_mm": end - start,
        "entry_mm": list(frame.point(entry)),
        "exit_mm": list(frame.point(exit_)),
        "local_entry_mm": entry,
        "local_exit_mm": exit_,
    }


def _resolved(start, end, entry, exit_, noise, *scales):
    # Projection, extension and clipping subtract lengths that can be many
    # orders larger than a near-threshold crossing. Check the actual clipped
    # endpoints too. Rounding alone must never lift a span over the guard.
    scale = max(map(abs, (*entry, *exit_, start, end, *scales, 1.0)))
    return min(end - start, math.dist(entry, exit_)) > MIN_SPAN + 16 * math.ulp(scale) + noise


def _clipped(stock: Stock, frame: Frame, a, b, noise, omitted) -> dict:
    from ._section import inside_material

    length = math.dist(a, b)
    direction = tuple((y - x) / length for x, y in zip(a, b, strict=True))

    def point(s):
        return [x + d * s for x, d in zip(a, direction, strict=True)]

    # Bound the projection of *all* stock corners on the directed line. A
    # margin moves both extended endpoints strictly beyond this projection.
    low, high = 0.0, 0.0
    for x, d, lo, hi in zip(a, direction, stock.low, stock.high, strict=True):
        u, v = (lo - x) * d, (hi - x) * d
        low += min(u, v)
        high += max(u, v)
    offset = min(0.0, low) - 1.0
    extended = sections.material_intervals(stock.part, point(offset), point(max(length, high) + 1))
    hits = []
    result = {"status": "unknown", "reason": "endpoint_not_outside", "intervals": hits}
    if extended["status"] != "ok":
        result["recheck_reason"] = extended.get("reason", "empty")
        return result
    for span in extended["intervals"]:
        start = max(0.0, offset + span["start_mm"])
        end = min(length, offset + span["end_mm"])
        entry = list(a) if start == 0 else span["entry_mm"]
        exit_ = list(b) if end == length else span["exit_mm"]
        if not _resolved(start, end, entry, exit_, noise, offset, extended["length_mm"], *a, *b):
            # One confirmed wall proves blockage, but cannot certify an exact
            # span count if the same line ends just inside a second wall.
            # Exclude material lying wholly beyond the finite line.
            if omitted is not None and start <= end + engine.CONTACT_GUARD_MM + noise:
                omitted.append(
                    {
                        "reason": "ambiguous_probe",
                        "start_mm": min(start, length),
                        "end_mm": max(end, 0.0),
                    }
                )
            continue
        # A shallow ray can have a long nominal overlap while remaining in
        # the boundary guard. Require strict interior on the original segment.
        try:
            midpoint = [u / 2 + v / 2 for u, v in zip(entry, exit_, strict=True)]
            if not inside_material(stock.part._shape, midpoint):
                result["recheck_reason"] = "ambiguous_probe"
            else:
                hits.append(_interval(frame, start, end, entry, exit_))
                continue
        except KernelError as exc:
            result["recheck_reason"] = exc.code
        if omitted is not None:
            omitted.append({"reason": result["recheck_reason"], "start_mm": start, "end_mm": end})
    if hits:
        result["status"] = "blocked"
        result["rechecked"] = result.pop("reason")
    return result


def measure(stock: Stock, frame: Frame, a, b, noise, *, omitted=None) -> dict | None:
    """Return non-clear evidence only. Never use a line extension to certify empty."""
    first = sections.material_intervals(stock.part, a, b)
    if first["status"] == "empty":
        return None
    if first["status"] == "unknown":
        if first["reason"] == "endpoint_not_outside":
            return _clipped(stock, frame, a, b, noise, omitted)
        return {"status": "unknown", "reason": first["reason"], "intervals": []}
    hits = []
    for span in first["intervals"]:
        values = span["start_mm"], span["end_mm"], span["entry_mm"], span["exit_mm"]
        if _resolved(*values, noise, first["length_mm"], *a, *b):
            hits.append(_interval(frame, *values))
        elif omitted is not None:
            omitted.append(
                {"reason": "ambiguous_probe", "start_mm": values[0], "end_mm": values[1]}
            )
    if not hits:
        return {"status": "unknown", "reason": "ambiguous_probe", "intervals": []}
    return {"status": "blocked", "intervals": hits}
