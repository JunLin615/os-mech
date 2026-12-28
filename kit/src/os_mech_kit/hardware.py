"""Installation solids, sourced example dimensions and explicit custom hardware."""

from __future__ import annotations

import math
from copy import deepcopy

from os_mech import Frame
from os_mech.model import normalize_numbers

from ._base import (
    choice,
    design,
    fields,
    frame_of,
    invalid,
    name,
    number,
    packet,
    positive,
    tube,
    turn,
)
from ._data import HARDWARE, REVISIONS
from .threads import thread

_DIMENSIONS = {
    "cap_screw": ("length_mm", "head_mm", "head_height_mm", "socket_af_mm"),
    "flat_screw": ("length_mm", "head_mm", "angle_deg"),
    "nut": ("af_mm", "height_mm"),
    "washer": ("bore_mm", "outer_mm", "height_mm"),
    "bearing": ("bore_mm", "outer_mm", "height_mm"),
    "spring": ("outer_mm", "wire_mm", "free_mm", "solid_mm", "rate_n_mm", "turns"),
}


def _item(item):
    if type(item) is str:
        if item not in HARDWARE:
            invalid("item", "Unknown item, see catalog", "unknown_item")
        return item, deepcopy(HARDWARE[item]), REVISIONS["hardware"]
    if type(item) is not dict or "kind" not in item:
        invalid("item", "Expected a catalog ID or a complete custom item", "invalid_type")
    kind = choice(item["kind"], _DIMENSIONS, "item.kind")
    threaded = ("designation",) if kind in ("nut", "cap_screw", "flat_screw") else ()
    keys = _DIMENSIONS[kind]
    fields(item, "item", ("kind", "name", "source", *threaded, *keys))
    name(item["source"], "item.source")
    for key in keys:
        positive(item[key], "item." + key)
    # Convert before arithmetic, especially unary minus on unsigned lengths.
    return name(item["name"], "item.name"), normalize_numbers(item, "item"), None


def _hex_prism(label, af, z, height, phase=0):
    radius = af / math.sqrt(3)
    start = math.radians(math.remainder(phase, 360))
    angles = (start + k * math.pi / 3 for k in range(6))
    profile = [[radius * math.cos(a), radius * math.sin(a)] for a in angles]
    return {"id": label, "op": "extrude", "profile": profile, "z": z, "height": height}


def _screw(spec, frame, socket_depth, phase):
    info = thread(spec["designation"])
    r, h = info["major_mm"] / 2, spec["head_mm"] / 2
    length = spec["length_mm"]
    if h <= r:
        invalid("item.head_mm", "Head must be wider than the shank")
    if spec["kind"] == "cap_screw":
        if spec["socket_af_mm"] / math.sqrt(3) >= h:
            invalid("item.socket_af_mm", "The hex drive must fit inside the head")
        z = spec["head_height_mm"]
        profile = [[0, -length], [r, -length], [r, 0], [h, 0], [h, z], [0, z]]
        origin = "under-head plane"
    else:
        if spec["angle_deg"] >= 180:
            invalid("item.angle_deg", "Expected an included angle below 180 degrees")
        depth = (h - r) / math.tan(math.radians(spec["angle_deg"]) / 2)
        if depth >= length:
            invalid("item.length_mm", "Head consumes the entire shank")
        profile = [[0, -length], [r, -length], [r, -depth], [h, 0], [0, 0]]
        origin = "top plane, length includes head"
    extra = {
        "thread": info,
        "reference": origin,
        "omitted": ["socket recess", "threads", "edge breaks"],
    }
    if socket_depth is None:
        return turn(profile, frame=frame), extra

    depth = positive(socket_depth, "socket_depth_mm")
    head = spec["head_height_mm"]
    if not 0 < head - depth < head:
        invalid("socket_depth_mm", "A blind socket must end inside the head")
    af = spec["socket_af_mm"]
    # Extend past the top face. Only the floor determines the depth of the cut.
    body = design(
        *turn(profile)["features"],
        _hex_prism("recess", af, head - depth, head, phase),
        {"id": "screw", "op": "cut", "left": "solid", "right": "recess"},
        frame=frame,
    )
    extra["socket"] = {
        "kind": "internal_hex",
        "af_mm": af,
        "depth_mm": depth,
        "depth_origin": "caller",
        "phase_deg": phase,
        "floor_z_mm": head - depth,
    }
    extra["omitted"].remove("socket recess")
    return body, extra


def _nut(spec, frame):
    info = thread(spec["designation"], sex="internal")
    r, af, h = info["major_mm"] / 2, spec["af_mm"], spec["height_mm"]
    if af <= 2 * r:
        invalid("item.af_mm", "Across flats must exceed the bore diameter")
    a = af / math.sqrt(3)
    body = design(
        _hex_prism("hex", af, 0, h),
        {"id": "bore", "op": "cylinder", "origin": [0, 0, 0], "radius": r, "height": h},
        {"id": "nut", "op": "cut", "left": "hex", "right": "bore"},
        frame=frame,
    )
    return body, {
        "thread": info,
        "across_corners_mm": 2 * a,
        "omitted": ["thread flanks inside the major diameter", "chamfers"],
    }


def _wire(r, w, turns, length, frame):
    # A disk normal to a helix projects less than its diameter onto Z.
    # Solve for the pitch that gives the requested full axial span.
    if not 0 < turns <= 128:
        invalid("item.turns", "Expected at most 128 turns")
    run = math.tau * r
    low, high = 0, length / turns
    for _ in range(64):
        pitch = (low + high) / 2
        span = pitch * turns + w * run / math.hypot(run, pitch)
        if span < length:
            low = pitch
        else:
            high = pitch
    if pitch <= 0 or (turns > 0.5 and pitch / math.hypot(1, pitch / (4 * r)) <= w + 1e-7):
        invalid("installed_mm", "Wire turns could intersect at this length")
    lead_in = (length - pitch * turns) / 2
    pose = frame_of(frame).compose(Frame(origin=(0, 0, lead_in)))
    body = design(
        {
            "id": "coil",
            "op": "helix",
            "radius": r,
            "wire_radius": w / 2,
            "turns": turns,
            "pitch": pitch,
            "hand": "right",
            "frame": pose.to_dict(),
        }
    )
    return body, pitch


def _spring(spec, installed, detail, frame):
    d, wire, free = spec["outer_mm"], spec["wire_mm"], spec["free_mm"]
    length = free if installed is None else positive(installed, "installed_mm")
    solid = spec["solid_mm"]
    if wire * 2 >= d or solid < wire or solid >= free:
        invalid("item", "Expected a positive bore and plausible solid and free lengths")
    if length < solid or length > free:
        invalid("installed_mm", "Installed length must be between solid and free length")
    bore = d - 2 * wire
    compression = free - length
    extra = {
        "bore_mm": bore,
        "installed_mm": length,
        "compression_mm": compression,
        "linear_force_n": compression * spec["rate_n_mm"],
        "distance_to_solid_mm": length - solid,
        "omitted": ["ground ends", "lateral deflection", "load and fatigue limits"],
    }
    if detail == "wire":
        body, pitch = _wire((d - wire) / 2, wire, spec["turns"], length, frame)
        extra.update(pitch_mm=pitch, approximation="uniform right-hand helix, open ends")
    else:
        body = tube(bore / 2, d / 2, 0, length, frame=frame)
    return body, extra


def hardware(
    item,
    *,
    installed_mm=None,
    detail="envelope",
    frame=None,
    socket_depth_mm=None,
    socket_phase_deg=0,
):
    """Make one design. Supply socket_depth_mm to cut a flat-bottomed hex in a cap screw."""
    key, spec, revision = _item(item)
    kind = spec["kind"]
    choice(detail, ("envelope", "wire"), "detail")
    if kind != "spring" and (installed_mm is not None or detail != "envelope"):
        invalid("item", "Only springs accept installed_mm or wire detail")
    phase = number(socket_phase_deg, "socket_phase_deg")
    if socket_depth_mm is not None:
        if kind != "cap_screw":
            invalid("socket_depth_mm", "Only cap screws accept an internal hex")
        detail = "internal_hex"
    elif phase:
        invalid("socket_phase_deg", "A socket phase requires socket_depth_mm")
    if kind in ("cap_screw", "flat_screw"):
        body, extra = _screw(spec, frame, socket_depth_mm, phase)
    elif kind == "nut":
        body, extra = _nut(spec, frame)
    elif kind == "spring":
        body, extra = _spring(spec, installed_mm, detail, frame)
    else:
        if spec["bore_mm"] >= spec["outer_mm"]:
            invalid("item.bore_mm", "Bore must be smaller than outer diameter")
        body = tube(spec["bore_mm"] / 2, spec["outer_mm"] / 2, 0, spec["height_mm"], frame=frame)
        extra = {
            "omitted": ["rolling elements and internal voids"]
            if kind == "bearing"
            else ["chamfers"]
        }
    return packet(
        "hardware",
        item=key,
        revision=revision,
        origin="catalog" if revision is not None else "caller",
        spec=spec,
        design=body,
        representation=detail,
        mass_applicable=False,
        **extra,
    )
