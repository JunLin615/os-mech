"""Relative sweeps for both reversible jaws, independent of the relief shape."""

from .geometry import (
    VOL,
    Z,
    as_solid,
    box,
    cut,
    fuse,
    gap,
    rotate,
    translate,
    vertical,
    volume,
)


def _jaw_stock():
    return fuse(box(0, 6, -6, 6, 6, 22), box(1, 5, -2, 2, 1, 6))


def unrelieved(parts):
    guide, _, _, coupon = parts
    jaw = as_solid(_jaw_stock())
    right = translate(jaw, x=10)
    return guide, rotate(right, (0, 0, 0), Z, 180), right, coupon


def parallel_grip(r, parts, stock):
    guide, left, right, coupon = parts
    channel = cut(box(-33, 33, -13, 13, 0, 5), box(-31, 31, -2.5, 2.5, 0.5, 6))
    sensor = vertical(19, 5, 1.5, 5, 12)
    r.same("guide", guide, fuse(channel, sensor))
    r.same("coupon", coupon, box(-10, 10, -5, 5, 14, 20))
    r.same("half_turn", left, rotate(right, (0, 0, 0), Z, 180))
    for side, sign, jaw in (("left", -1, left), ("right", 1, right)):
        canonical = translate(jaw, x=-10 * sign)
        if sign < 0:
            canonical = rotate(canonical, (0, 0, 0), Z, 180)
        r.near(side + "_excess_mm3", volume(cut(canonical, _jaw_stock())), 0, VOL)
        for name, keep in (("tongue", box(1, 5, -2, 2, 1, 6)), ("upper", box(0, 6, -6, 6, 14, 22))):
            r.near(f"{side}_{name}_lost_mm3", volume(cut(keep, canonical)), 0, VOL)
        r.contact(side + "_clamp", jaw, coupon, 0, 10 * sign, 60)

        # In the frame of the closed jaw, the post travels 12 mm in reverse.
        # The exact union is a capsule, valid even for reliefs varying with X.
        end = 19 - 12 * sign
        capsule = fuse(
            sensor, vertical(end, 5, 1.5, 5, 12), box(min(19, end), max(19, end), 3.5, 6.5, 5, 12)
        )
        r.clearance(
            side + "_sensor_stroke", jaw, capsule, 0.4, relative_x_mm=[end, 19], opening_mm=[44, 20]
        )
        # Sweeping the whole uncut blank is conservative for the guide alone.
        # Its minimum is attained on the mandatory, fully retained tongue.
        envelope = fuse(box(10, 28, -6, 6, 6, 22), box(11, 27, -2, 2, 1, 6))
        if sign < 0:
            envelope = rotate(envelope, (0, 0, 0), Z, 180)
        r.clearance(side + "_guide_stroke", envelope, channel, 0.4, opening_mm=[44, 20])

    # Contact and the stock inclusions prove that each coupon gap is exactly
    # g/2 - 10 for all g. The untouched upper faces realize that lower bound.
    for opening in (44, 32, 20):
        travel = opening / 2 - 10
        a = translate(left, x=-travel)
        b = translate(right, x=travel)
        r.near(f"jaw_gap_{opening}", gap(a, b), opening)
        for side, jaw in (("left", a), ("right", b)):
            r.near(f"{side}_coupon_{opening}", gap(jaw, coupon), travel)
            r.clearance(f"{side}_sensor_{opening}", jaw, sensor, 0.4)
            r.clearance(f"{side}_guide_{opening}", jaw, guide, 0.4)
