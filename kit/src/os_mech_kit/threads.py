"""Thread callouts, interface checks and optional idealized helical solids."""

from __future__ import annotations

import math

from os_mech import Frame, KernelError, build
from os_mech.model import normalize_numbers

from ._base import choice, design, fields, invalid, name, number, packet, positive, status
from ._data import ALIASES, INCH_MM, INCH_SOURCE, PILOTS, REVISIONS, THREADS


def _spec(designation):
    if type(designation) is str:
        # Publish one spelling per key for case-insensitive JSON readers.
        alias = (
            designation.removesuffix("-Mount") + "-mount"
            if designation.endswith("-Mount")
            else designation
        )
        key = ALIASES.get(alias, designation)
        if key not in THREADS:
            invalid("designation", "Choose a catalog thread or supply dimensions", "unknown_thread")
        return key, THREADS[key], True
    metric = type(designation) is dict and "major_mm" in designation
    dims = ("major_mm", "pitch_mm") if metric else ("major_in", "tpi")
    obj = fields(designation, "designation", ("name", "source", *dims), ("register_mm", "pilot_mm"))
    name(obj["source"], "designation.source")
    for key in (*dims, "pilot_mm", "register_mm"):
        if key in obj:
            positive(obj[key], f"designation.{key}")
    return name(obj["name"], "designation.name"), obj, False


def thread(designation, *, sex="external", hand="right", starts=1, turns=1):
    """Resolve a thread. Travel is axial magnitude for the given number of turns."""
    designation = normalize_numbers(designation, "designation")
    starts = normalize_numbers(starts, "starts")
    key, row, built_in = _spec(designation)
    choice(sex, ("internal", "external"), "sex")
    choice(hand, ("right", "left"), "hand")
    if type(starts) is not int or starts < 1:
        invalid("starts", "Expected a positive integer")
    turns = number(turns, "turns", nonnegative=True)
    inch = "tpi" in row
    major = row["major_in"] * INCH_MM if inch else row["major_mm"]
    pitch = INCH_MM / row["tpi"] if inch else row["pitch_mm"]
    pilot = row.get("pilot_mm")
    if pilot is not None and pilot >= major:
        invalid("designation.pilot_mm", "Pilot must be smaller than the thread major diameter")
    lead = pitch * positive(starts, "starts")
    return packet(
        "thread",
        designation=key,
        input=designation,
        revision=REVISIONS["threads"] if built_in else None,
        origin="catalog" if built_in else "caller",
        source=row["source"],
        major_mm=major,
        pitch_mm=pitch,
        major_in=row.get("major_in"),
        tpi=row.get("tpi"),
        inch_source=INCH_SOURCE if inch else None,
        pilot_mm=pilot,
        pilot_source=(PILOTS if built_in else row["source"]) if pilot else None,
        register_mm=row.get("register_mm"),
        sex=sex,
        hand=hand,
        starts=starts,
        turns=turns,
        lead_mm=lead,
        travel_mm=turns * lead,
        basis="nominal callout with selected hand, starts and sex",
        fit_class=None,
    )


def _side(value, which, sex):
    if type(value) is dict and "designation" in value:
        fields(value, which, ("designation",), ("sex", "hand", "starts"))
        return thread(**{"sex": sex, **value})
    return thread(value, sex=sex)


def thread_pair(left, right, *, spacer_mm=None):
    """Check nominal callouts. Camera applications put lens on left and body on right."""
    a = _side(left, "left", "external")
    b = _side(right, "right", "internal")
    requested = spacer_mm is not None
    spacer_mm = number(spacer_mm if requested else 0, "spacer_mm", nonnegative=True)
    differences = [
        key
        for key in ("major_mm", "pitch_mm")
        if not math.isclose(a[key], b[key], rel_tol=1e-12, abs_tol=0)
    ]
    differences += [key for key in ("hand", "starts") if a[key] != b[key]]
    if a["sex"] == b["sex"]:
        differences.append("sex")
    callout = {
        "kind": "nominal_callout",
        "differences": differences,
        "status": "fail" if differences else "pass",
    }
    required = residual = None
    if None not in (a["register_mm"], b["register_mm"]):
        required = a["register_mm"] - b["register_mm"]
        residual = required - spacer_mm
        register = "pass" if abs(residual) < 1e-10 else "fail"
    else:
        register = "unknown" if requested or a["register_mm"] or b["register_mm"] else "not_run"
    checks = [
        callout,
        {
            "kind": "camera_register",
            "status": register,
            "required_spacer_mm": required,
            "explicit_spacer": requested,
            "spacer_mm": spacer_mm,
            "residual_mm": residual,
        },
    ]
    return packet(
        "thread-pair",
        left=a,
        right=b,
        checks=checks,
        status=status(checks),
        unchecked=["thread form and class", "engagement", "shoulder and glass clearance"],
    )


def thread_solid(
    designation,
    length_mm,
    radial_depth_mm,
    *,
    sex="external",
    hand="right",
    outer_mm=None,
    flanks=None,
    frame=None,
):
    """Cut a single-start sample groove. The caller chooses the radial depth."""
    info = thread(designation, sex=sex, hand=hand)
    length = positive(length_mm, "length_mm")
    depth = positive(radial_depth_mm, "radial_depth_mm")
    radius, pitch = info["major_mm"] / 2, info["pitch_mm"]
    minor = radius - depth
    if minor <= 1e-7:
        invalid("radial_depth_mm", "The minor radius must remain positive")
    # Stop before the end faces. The full meridional section remains in
    # stock axially, so its removed volume has an independent analytic value.
    root_width = mouth_width = pitch / 2
    if flanks is not None:
        fields(flanks, "flanks", ("root_width_mm", "mouth_width_mm"))
        root_width = positive(flanks["root_width_mm"], "flanks.root_width_mm")
        mouth_width = positive(flanks["mouth_width_mm"], "flanks.mouth_width_mm")
        if mouth_width <= root_width:
            invalid("flanks", "A trapezoid must widen from the groove root to the mouth")
    start = mouth_width / 2 + 0.2 * pitch
    turns = (length - 2 * start) / pitch
    if not 0 < turns <= 128:
        invalid("length_mm", "Allow for groove width, two 0.2-pitch lands and up to 128 turns")
    if sex == "external":
        if outer_mm is not None:
            invalid("outer_mm", "Only a sleeve takes an outer diameter")
        stock = {"op": "cylinder", "origin": [0, 0, 0], "radius": radius, "height": length}
        root, crest = minor, radius + depth * 0.1
    else:
        outer = positive(outer_mm, "outer_mm") / 2
        if outer <= radius:
            invalid("outer_mm", "The sleeve must enclose the major diameter")
        stock = {
            "op": "revolve",
            "profile": [[minor, 0], [outer, 0], [outer, length], [minor, length]],
        }
        root, crest = radius, minor - min(depth * 0.1, minor / 2)
        if crest <= 1e-7:
            invalid("radial_depth_mm", "Insufficient radial space for the internal cutter")
    # Extend straight flanks into free space, preserving the caller's
    # specified width at the physical blank surface.
    extension = abs(crest - root) / depth - 1
    full_width = mouth_width + (mouth_width - root_width) * extension
    if full_width + 1e-7 >= pitch:
        invalid("flanks", "The extended cutter must stay within one pitch")
    profile = [
        [root, -root_width / 2],
        [crest, -full_width / 2],
        [crest, full_width / 2],
        [root, root_width / 2],
    ]
    result = design(
        {"id": "stock", **stock},
        {
            "id": "groove",
            "op": "thread",
            "profile": profile,
            "pitch": pitch,
            "turns": turns,
            "hand": hand,
            "frame": Frame(origin=(0, 0, start)).to_dict(),
        },
        {"id": "threaded", "op": "cut", "left": "stock", "right": "groove"},
        frame=frame,
    )
    part = build(result)
    stock_volume = math.pi * length * (radius**2 if sex == "external" else outer**2 - minor**2)
    removed = stock_volume - part.volume_mm3
    # Integrate r * width(r) between the groove root and mouth. The
    # axial travel contributes no extra factor in cylindrical coordinates.
    mouth = radius if sex == "external" else minor
    moment = (root * root_width + mouth * mouth_width) / 3 + (
        root * mouth_width + mouth * root_width
    ) / 6
    expected = math.tau * turns * depth * moment
    if not math.isclose(removed, expected, rel_tol=2e-6) or removed <= 0:
        raise KernelError(
            "groove_volume", "Cut disagrees with the helical section volume", "threaded"
        )
    specification = thread(designation, sex=sex, hand=hand, turns=turns)
    return packet(
        "thread-solid",
        thread=specification,
        design=result,
        design_id=part.design_id,
        length_mm=length,
        radial_depth_mm=depth,
        minor_mm=2 * minor,
        outer_mm=outer_mm,
        groove_turns=turns,
        removed_mm3=removed,
        expected_removed_mm3=expected,
        end_land_mm=0.2 * pitch,
        root_width_mm=root_width,
        mouth_width_mm=mouth_width,
        profile="square" if flanks is None else "trapezoid",
        basis="illustrative single-start groove with closed ends",
        unchecked=["thread fit and assembly", "runout", "crest and root allowances"],
    )
