"""Registered plate and rework checks against custody copies of the issued solids."""

import math
from itertools import combinations

from .geometry import (
    AREA,
    EPS,
    VOL,
    Z,
    area,
    as_solid,
    at_plane,
    bounds,
    box,
    by_extents,
    common,
    contains,
    cut,
    fuse,
    gap,
    pieces,
    supports,
    translate,
    vertical,
    volume,
)


def _key():
    return box(-6.25, 10.25, 8.75, 15.25, 7.6, 12)


def displaced_key(parts):
    (plate,) = parts
    return (as_solid(cut(fuse(plate, _key()), translate(_key(), x=0.2))),)


def fixture_bridge(r, parts, stock):
    (plate,) = parts
    near, far = stock["near"], stock["far"]
    blank = box(-32, 32, -20, 20, 0, 12)
    # Pocket floors and opening directions come from a separate reading
    # of the issued stock. Cut tools stop at the actual two bearing planes.
    voids = {
        "passage": vertical(3, -1, 6.4, 0, 12),
        "near_a": vertical(-20, -9, 3.25, 0, 3.40),
        "near_b": vertical(19, -10, 2.25, 0, 2.90),
        "far_key": _key(),
        "far_pin": vertical(22, 6, 2.75, 8.10, 12),
    }
    r.same("adapter", plate, cut(blank, *voids.values()))
    r.near("volume_mm3", volume(plate), 30248.1 - 571.6075 * math.pi, VOL)
    r.contact("near_land", plate, near, 2, 0, 2560 - math.pi * (6.4**2 + 3.25**2 + 2.25**2))
    r.contact("far_land", plate, far, 2, 12, 2560 - 16.5 * 6.5 - math.pi * (6.4**2 + 2.75**2))
    # A full-size common gauge touches the original bore walls, without overlap.
    gauge = vertical(3, -1, 6, -7, 19)
    for name, body in (("near", near), ("far", far), ("plate", plate)):
        r.clearance("common_bore_" + name, gauge, body, 0.4 if name == "plate" else 0)

    recovered = list(pieces(cut(blank, plate)))
    if not r.record("five_separate_voids", len(recovered) == 5, count=len(recovered)):
        return
    actual = dict(zip(voids, by_extents(recovered, list(voids.values())), strict=True))
    projections = {}
    for fixture, ids in ((near, ("near_a", "near_b")), (far, ("far_key", "far_pin"))):
        pins = list(pieces(common(fixture, blank)))
        projections.update(zip(ids, by_extents(pins, [voids[i] for i in ids]), strict=True))

    for name, slug in actual.items():
        r.same(name + "_profile", slug, voids[name])
        b = bounds(slug)
        r.minimum(
            name + "_perimeter_mm",
            min(b[0] + 32, 32 - b[3], b[1] + 20, 20 - b[4]),
            2,
            void_bounds_mm=b,
        )
        if name == "passage":
            continue
        pin = projections[name]
        a = bounds(pin)
        sides = {"x-": a[0] - b[0], "x+": b[3] - a[3], "y-": a[1] - b[1], "y+": b[4] - a[4]}
        distance = gap(pin, plate)
        r.record(
            name + "_sides",
            all(abs(v - 0.25) < EPS for v in sides.values()) and abs(distance - 0.25) < EPS,
            sides_mm=sides,
            minimum_gap_mm=distance,
            projection_bounds_mm=a,
        )
        top = name.startswith("far")
        r.near(
            name + "_tip_mm",
            a[2] - b[2] if top else b[5] - a[5],
            0.4,
            floor_z_mm=b[2] if top else b[5],
            opening_z_mm=b[5] if top else b[2],
        )

    pairs = {f"{a}/{b}": gap(actual[a], actual[b]) for a, b in combinations(actual, 2)}
    r.minimum("minimum_web_mm", min(pairs.values()), 2, pairs_mm=pairs)


def reversed_recess(parts):
    (part,) = parts
    restore = cut(vertical(21, -14, 6, 9, 11), vertical(21, -14, 4, 8, 12))
    return (as_solid(cut(fuse(part, restore), vertical(21, -14, 6, 2, 5))),)


def step_rework(r, parts, stock):
    (part,) = parts
    original = stock["donor"]
    tools = [
        vertical(21, -14, 4, 2, 12),
        vertical(21, -14, 6, 9, 12),
        vertical(39, -14, 1.5, 2, 12),
    ]
    r.same("only_authorized_removals", part, cut(original, *tools))
    r.near("no_additions_mm3", volume(cut(part, original)), 0, VOL)
    r.near("removed_mm3", volume(original) - volume(part), 114 * math.pi, VOL)
    r.vector("world_bounds_mm", bounds(part), bounds(original))
    upper, lower = (contains(part, (26, -14, z)) for z in (10, 4))
    r.record(
        "upper_recess",
        not upper and lower,
        upper_probe_solid=upper,
        lower_probe_solid=lower,
        probes_mm=[[26, -14, 10], [26, -14, 4]],
    )
    r.near(
        "recess_floor_mm2", sum(area(f) for f in at_plane(part, 2, 9)), 20 * math.pi, AREA, z_mm=9
    )
    cylinders = supports(part)
    expected = [(21, -14, 4), (21, -14, 6), (39, -14, 1.5), (51, 0, 6), (51, 0, 2)]
    r.record(
        "vertical_supports",
        len(cylinders) == len(expected)
        and all(
            any(math.dist(row, (x, y, 0, *Z, radius)) < EPS for row in cylinders)
            for x, y, radius in expected
        ),
        cylinders=cylinders,
    )
    for name, x, y, region in (
        ("stepped_target", 21, -14, box(14, 28, -21, -7, 3, 11)),
        ("added_drill", 39, -14, box(36, 42, -17, -11, 3, 11)),
    ):
        void = cut(region, part)
        reference = (
            fuse(vertical(x, y, 4, 3, 9), vertical(x, y, 6, 9, 11))
            if name == "stepped_target"
            else vertical(x, y, 1.5, 3, 11)
        )
        r.same(name, void, reference)
    for name, region in (
        ("raised_boss_and_bore", box(44, 58, -7, 7, 2, 15)),
        ("open_corner", box(57, 69, -27, -18, 2, 12)),
    ):
        r.same(name, common(part, region), common(original, region))
