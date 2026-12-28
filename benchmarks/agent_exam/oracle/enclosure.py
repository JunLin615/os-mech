"""Full-band, hard-stop, drilling, through-window and finite route checks."""

import math
from itertools import product

from .geometry import (
    EPS,
    VOL,
    Z,
    as_solid,
    bounds,
    box,
    common,
    cut,
    elbow,
    fuse,
    gap,
    horizontal,
    pieces,
    planes,
    supports,
    sweep_face,
    vertical,
    volume,
)


def _band(x, y, u, v, z0, z1):
    return cut(
        box(-x / 2, x / 2, -y / 2, y / 2, z0, z1), box(-u / 2, u / 2, -v / 2, v / 2, z0 - 1, z1 + 1)
    )


def slot_in_base(parts):
    base, ring, lid = parts
    return as_solid(cut(base, box(12, 13, 19, 34, 22, 25))), ring, lid


def _profile(r, label, body, outer, inner):
    """Coalesce coplanar splits and measure all four sides of each rectangular loop."""
    for axis in (0, 1):
        coordinates = sorted({round(value, 8) for value, _ in planes(body, axis)})
        a, b = outer[axis] / 2, inner[axis] / 2
        target = [-a, -b, b, a]
        r.record(
            f"{label}_{'xy'[axis]}_walls_mm",
            len(coordinates) == 4 and math.dist(coordinates, target) <= EPS,
            observed=coordinates,
            expected=target,
        )


def gasket_case(r, parts, stock):
    base, ring, lid = parts
    positions = list(product((-42, 42), (-29, 29)))
    holes = [vertical(x, y, 1.7, -1, 28) for x, y in positions]
    groove = _band(78, 52, 70, 44, 22.4, 24)
    rigid = cut(box(-46, 46, -33, 33, 0, 24), box(-33, 33, -20, 20, 3, 25), groove, *holes)
    r.same("base", base, rigid)
    r.same("lid", lid, cut(box(-46, 46, -33, 33, 24, 27), *holes))
    r.same("cavity_floor", common(base, box(-33, 33, -20, 20, -1, 24)), box(-33, 33, -20, 20, 0, 3))
    for name, part in (("base", base), ("lid", lid)):
        lines = supports(part)
        r.record(
            name + "_drills",
            len(lines) == 4
            and all(
                any(math.dist(line, (x, y, 0, *Z, 1.7)) < EPS for line in lines)
                for x, y in positions
            ),
            cylinders=lines,
        )
        if lines:
            web = min(min(46 - abs(x), 33 - abs(y)) - radius for x, y, *_, radius in lines)
            r.minimum(name + "_edge_mm", web, 2)
    r.minimum("groove_to_drill_mm", min(gap(groove, hole) for hole in holes), 2)

    # Two whole annular volumes catch breaks on any edge and at any corner.
    # A separate finite probe records the transverse control's leak path.
    for name, required in (
        ("inner_land", _band(70, 44, 66, 40, 3, 24)),
        ("groove_floor", _band(78, 52, 70, 44, 3, 22.4)),
    ):
        r.near(name + "_missing_mm3", volume(cut(required, base)), 0, VOL)
    probe = box(12.4, 12.6, 19, 34, 22.1, 22.3)
    r.near(
        "underseal_stock_mm3",
        volume(common(base, probe)),
        0.2 * 0.2 * 13,
        VOL,
        section_xz_mm=[12.5, 22.2],
    )
    r.near("groove_void_mm3", volume(common(base, groove)), 0, VOL)
    free = stock["free"]
    f = bounds(free)
    _profile(r, "free", free, (77, 51), (71, 45))
    r.same("free_loop", free, _band(77, 51, 71, 45, f[2], f[2] + 2))
    r.near("free_volume_mm3", volume(free), 1464, VOL)
    width = 1464 / (2 * (74 + 48) * 1.6)
    outer = (74 + width, 48 + width)
    inner = (74 - width, 48 - width)
    _profile(r, "installed", ring, outer, inner)
    r.same("closed_loop", ring, _band(*outer, *inner, 22.4, 24))
    r.near("volume_change_mm3", volume(ring) - volume(free), 0, VOL)
    b = bounds(ring)
    r.near("squeeze", 1 - (b[5] - b[2]) / (f[5] - f[2]), 0.2)
    r.near("fill", volume(ring) / volume(groove), 0.9375)
    # Retain only the material between the two contact planes. This avoids
    # confusing floor contact with radial clearance, even for a slotted base.
    walls = common(base, box(-46, 46, -33, 33, 22.4, 24))
    r.clearance(
        "side_gaps",
        ring,
        walls,
        0.10,
        expected_outer_mm=outer,
        expected_inner_mm=inner,
        width_mm=width,
    )
    r.contact("floor_contact", ring, base, 2, 22.4, 915)
    r.contact("seal_to_lid", ring, lid, 2, 24, 915)
    land_area = 92 * 66 - 66 * 40 - 976 - 4 * math.pi * 1.7**2
    r.contact("hard_stops", base, lid, 2, 24, land_area)


def raised_port(parts):
    (bracket,) = parts
    restored = fuse(bracket, horizontal(64, 16, 5, 46, 50))
    return (as_solid(cut(restored, horizontal(64, 16.5, 5, 45, 51))),)


def _base_cuts():
    return {
        "fan": vertical(24, 22, 15, -1, 5),
        "lower_port": vertical(64, 16, 5, -1, 5),
        "horizontal_port": horizontal(64, 16, 5, 45, 51),
        **{f"mount_{x}_{y}": vertical(x, y, 1.6, -1, 5) for x, y in product((7, 41), (5, 39))},
        **{f"tie_{x}": box(x - 1.5, x + 1.5, 32, 40, -1, 5) for x in (55, 73)},
    }


def duct_bracket(r, parts, stock):
    (part,) = parts
    blank = fuse(box(0, 80, 0, 50, 0, 4), box(0, 80, 46, 50, 4, 28))
    tools = _base_cuts()
    prescribed = cut(blank, *tools.values())
    for key, tool in tools.items():
        r.near(
            key + "_obstruction_mm3",
            volume(common(part, tool)),
            0,
            VOL,
            tool_bounds_mm=bounds(tool),
        )
    r.near("extra_stock_mm3", volume(cut(part, prescribed)), 0, VOL)
    finished = volume(part)
    r.record("volume_mm3", finished <= 18500 + VOL, observed=finished, maximum=18500)

    # Compare the entire additional removal to the extrusion of its own
    # entrance face. Multiple windows, tapers and blind pockets are distinct.
    lightening = list(pieces(cut(prescribed, part)))
    if r.record("one_window", len(lightening) == 1, removed_regions=len(lightening)):
        (window,) = lightening
        profile_area = volume(window) / 4
        allowed = box(6, 48, 46, 50, 8, 24)
        r.near(
            "window_outside_mm3",
            volume(cut(window, allowed)),
            0,
            VOL,
            measured_bounds_mm=bounds(window),
        )
        r.same("straight_through_window", window, sweep_face(window, 1, 46, 4))
        before = 23488 - 1140.96 * math.pi
        r.near("accounted_mm3", finished, before - 4 * profile_area, VOL)
        r.minimum("lightening_area_mm2", profile_area, (before - 18500) / 4)

    air = vertical(24, 22, 14, -5, 32)
    rise = vertical(64, 16, 4, -8, 4)
    bend = elbow()
    run = horizontal(64, 16, 4, 28, 58)
    r.clearance("air", air, part, 0.75)
    for name, body, length in (("rise", rise, 12), ("bend", bend, 6 * math.pi), ("run", run, 30)):
        r.clearance(name, body, part, 0.75, centreline_mm=length)
        r.near(name + "_gauge_volume_mm3", volume(body), 16 * math.pi * length, VOL)

    # Tangent solid cylinders plus a quarter torus cover every normal disc.
    # Measure mutual access independently of the clearances to the metal.
    cable = fuse(rise, bend, run)
    r.near("centreline_mm", volume(cable) / (16 * math.pi), 42 + 6 * math.pi)
    r.clearance("cable_to_air", cable, air, 0)
    for x in (55, 73):
        corridor = box(x - 1.5, x + 1.5, 32, 40, -8, 32)
        r.clearance(f"tie_{x}_access", corridor, part, 0)
        r.clearance(f"tie_{x}_to_cable", corridor, cable, 0)
