"""Aperture, assembly path and tilt checks on actual STEP occurrences."""

import math

from .geometry import (
    EPS,
    VOL,
    Y,
    Z,
    as_solid,
    bounds,
    box,
    common,
    cut,
    cylinder,
    fuse,
    gap,
    horizontal,
    pieces,
    planes,
    rotate,
    supports,
    translate,
    vertical,
    volume,
)


def _barrel():
    return cut(
        vertical(0, 0, 17, 0, 20),
        box(14.5, 19, -18, 18, -1, 21),
        vertical(1, -1, 8, -1, 21),
        vertical(1, -1, 10.5, 3, 21),
    )


def _ring(centres, outer, z0, z1):
    return cut(
        vertical(1, -1, outer, z0, z1),
        vertical(1, -1, 8.2, z0 - 1, z1 + 1),
        *(vertical(x, y, 0.5, z0 - 1, z1 + 1) for x, y in centres),
    )


def larger_ring(parts):
    barrel, window, ring = parts
    rim = cut(vertical(1, -1, 10.35, 7.15, 9.15), vertical(1, -1, 10.25, 7, 10))
    return barrel, window, as_solid(fuse(ring, rim))


def offset_barrel(r, parts, stock):
    barrel, window, ring = parts
    r.same("barrel", barrel, _barrel())
    r.same("window", window, vertical(1, -1, 10, 3, 7))
    r.contact("window_seat", barrel, window, 2, 3, 36 * math.pi)
    # The two spanner holes can have arbitrary clocking.
    lines = supports(ring)
    holes = [row[:2] for row in lines if abs(row[-1] - 0.5) < EPS and math.dist(row[3:6], Z) < EPS]
    r.record("tool_holes", len(holes) == 2, centres_xy_mm=holes, cylinders=lines)
    outer = max((line[-1] for line in lines), default=0)
    r.near("ring_outer_radius_mm", outer, 10.25)
    r.near("ring_volume_mm3", volume(ring), 74.645 * math.pi, VOL)
    if len(holes) == 2:
        r.near("diametric_pitch_mm", math.dist(*holes), 18.5)
        for i, p in enumerate(holes):
            pitch = math.dist(p, (1, -1))
            r.near(f"pitch_{i}_mm", pitch, 9.25)
            r.minimum(
                f"ligament_{i}_mm",
                min(pitch - 0.5 - 8.2, outer - pitch - 0.5),
                0.45,
                inner_mm=pitch - 0.5 - 8.2,
                outer_mm=outer - pitch - 0.5,
            )
        r.same("drilled_ring", ring, _ring(holes, 10.25, 7.15, 9.15))

    # Compute slip from the measured cylindrical supports. The barrel/window
    # contact is intentional, so a gap query on that whole pair would read zero.
    sockets = [line for line in supports(barrel) if math.dist(line[:2], (1, -1)) < EPS]
    if not r.record("throat_and_socket", len(sockets) == 2, cylinders=sockets):
        return
    socket = max(line[-1] for line in sockets)
    r.minimum("flat_wall_mm", bounds(barrel)[3] - 1 - socket, 2.8)
    r.near("window_slip_mm", socket - (bounds(window)[3] - 1), 0.5)
    r.near("ring_slip_mm", gap(ring, barrel), 0.25)
    r.near("axial_play_mm", gap(ring, window), 0.15)
    beam = vertical(1, -1, 7.75, -1, 21)
    for name, body in (("barrel", barrel), ("ring", ring)):
        r.clearance("beam_" + name, beam, body, 0.2)

    # A constant section translated along Z sweeps the product of that section
    # and the union of its axial intervals. Verify the premise on the as-built
    # part too, including the changed radius in the isolated negative control.
    if len(holes) == 2 and outer > 8.2:
        if r.same("axially_uniform", ring, _ring(holes, outer, 7.15, 9.15)):
            sweep = _ring(holes, outer, 7.15, 23)
            r.clearance("front_barrel", sweep, barrel, 0.20, lower_face_range_mm=[21, 7.15])
            r.clearance("front_window", sweep, window, 0.10, lower_face_range_mm=[21, 7.15])
    witness = translate(ring, z=0.5 - 7.15)
    intersection = volume(common(witness, barrel))
    r.record(
        "rear_blocked",
        intersection > VOL,
        lower_face_range_mm=[-3, 7.15],
        witness_lower_z_mm=0.5,
        intersection_mm3=intersection,
        window_present=False,
    )


C = (6, -4, 24)


def _fork(radius):
    return cut(
        fuse(
            box(-20, 20, -19, 19, -12, -8), box(-4, 4, -17, -13, -8, 5), box(-4, 4, 13, 17, -8, 5)
        ),
        vertical(0, 0, radius, -13, -7),
        horizontal(0, 0, 2.3, -18, 18),
    )


def _cell(starts):
    return fuse(
        cut(vertical(0, 0, 12, -3, 3), vertical(0, 0, 8, -4, 4)),
        horizontal(0, 0, 2, -18, -starts[0]),
        horizontal(0, 0, 2, starts[1], 18),
    )


def smaller_deck(parts):
    fork, cell = parts
    sleeve = cut(vertical(6, -4, 11, 12, 16), vertical(6, -4, 9.5, 11, 17))
    return as_solid(fuse(fork, sleeve)), cell


def tilt_cell(r, parts, stock):
    fork, installed = (translate(body, -6, 4, -24) for body in parts)
    lines = supports(fork)
    if not r.record("deck_aperture", len(lines) == 1, cylinders=lines):
        return
    radius = lines[0][-1]
    r.near("deck_radius_mm", radius, 11)
    r.same("fork", fork, _fork(11))
    neutral = rotate(installed, (0, 0, 0), Y, -15)
    # A pin base inside the annulus is invisible. A base starting within the
    # last 0.168 mm of the rim can expose a partial flat. Recover each such
    # end from its exact planar support.
    extras = list(_pin_extensions(neutral))
    starts = [10, 10]
    for y, _face in planes(neutral, 1):
        if math.sqrt(12**2 - 2**2) < abs(y) < 12:
            starts[int(y > 0)] = abs(y)
    cell_matches = r.same("cell_at_15", neutral, _cell(starts))
    r.record("trunnions", len(extras) == 2, extensions_bounds_mm=extras)
    for angle in (-15, 0, 15):
        t = math.radians(angle)
        direction = (math.sin(t), 0, math.cos(t))
        cell = rotate(installed, (0, 0, 0), Y, angle - 15)
        bore = [line for line in supports(cell) if abs(line[-1] - 8) < EPS]
        pins = supports(cell, 1)
        if r.record(
            f"pivot_{angle}",
            len(bore) == len(pins) == 1,
            trunnion_supports=pins,
            bore_supports=bore,
            world_origin_mm=C,
        ):
            r.vector(f"pin_axis_{angle}", pins[0], (0, 0, 0, *Y, 2))
            r.vector(f"optical_axis_{angle}", bore[0], (0, 0, 0, *direction, 8))
        beam = cylinder(tuple(-22 * v for v in direction), direction, 6.5, 44)
        r.clearance(f"cell_fork_{angle}", cell, fork, 0.20)
        r.clearance(f"beam_cell_{angle}", beam, cell, 0.75)
        r.clearance(
            f"beam_fork_{angle}",
            beam,
            fork,
            0.75,
            positive_end_mm=[a + 22 * b for a, b in zip(C, direction, strict=True)],
        )

    # Establish all hypotheses before certifying a continuous bound. Even a
    # wrong-sized opening can be tested independently against the tilted beam.
    if radius <= 0 or not cell_matches or not r.same("fork_at_read_radius", fork, _fork(radius)):
        return
    t = math.radians(15)
    s, c = math.sin(t), math.cos(t)
    deck_gap = 8 - 12 * s - 3 * c  # Downward excursion increases on [0,15°].
    r.minimum(
        "mechanical_interval_mm",
        min(2.3 - 2, 13 - 12, 8 - 2, deck_gap),
        0.20,
        range_deg=[-15, 15],
        ring_deck_mm=deck_gap,
        pins_deck_mm=6,
        pins_in_cheeks_mm=0.3,
        ring_cheeks_mm=1,
    )
    r.minimum("moving_beam_interval_mm", 8 - 6.5, 0.75, range_deg=[-15, 15])
    # Every deck point projects at least R cos(t) - 12 sin(t) from
    # the optical axis. The endpoint rim projection lies within the finite beam.
    projection = radius * s + 12 * c
    r.minimum(
        "fixed_beam_interval_mm",
        min(13 - 6.5, radius * c - 12 * s - 6.5),
        0.75,
        range_deg=[-15, 15],
        cheek_bound_mm=6.5,
        deck_bound_mm=radius * c - 12 * s - 6.5,
        axial_projection_mm=projection,
    )


def _pin_extensions(neutral):
    annulus = cut(vertical(0, 0, 12, -3, 3), vertical(0, 0, 8, -4, 4))
    return sorted((bounds(piece) for piece in pieces(cut(neutral, annulus))), key=lambda b: b[1])
