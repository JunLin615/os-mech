"""End-face openings need the complete distance to the original rim."""

from fractions import Fraction

import pytest

from os_mech import Assembly, Frame, audit


def _design(*features):
    return dict(
        schema="os-mech/design/1", units="mm", result=features[-1]["id"], features=list(features)
    )


def _cylinder(key, radius, z, height):
    return dict(id=key, op="cylinder", radius=radius, origin=[0, 0, z], height=height)


def _bore(radius):
    return _design(
        _cylinder("blank", radius + 4, -4, 4),
        _cylinder("hole", radius, -5, 6),
        dict(id="ring", op="cut", left="blank", right="hole"),
    )


def _pair(ring, pin, offset, axis):
    joint = dict(type="prismatic", axis=axis, value=0, limits=[-1, 1])
    a = dict(id="a", part="ring", frame=Frame((17000, 0, 0)).to_dict())
    b = dict(id="b", part="pin", parent="a", frame=Frame(offset).to_dict(), joint=joint)
    return Assembly(
        dict(
            schema="os-mech/assembly/1",
            units="mm",
            parts=dict(ring=ring, pin=pin),
            instances=[a, b],
        )
    )


def _check(scene, limit, amount, expected):
    rule = dict(left="b", right="a", reason="rim", required=True, maximum_gap_mm=limit)
    pose = {"b": amount}
    row = scene.check_contacts([rule], positions=pose)["pairs"][0]
    policy = dict(
        schema="os-mech/audit/1",
        units="mm",
        required=["contacts"],
        contacts=[rule],
        screen=dict(sample_walls=False),
    )
    assert row["status"] == audit(scene, policy, positions=pose)["status"]
    if expected:
        assert row["status"] == "pass"
    else:
        assert row["status"] != "pass"


@pytest.mark.parametrize("bored", [False, True])
@pytest.mark.parametrize(
    "r, dr, z, limit, extra",
    [
        (16, 0, 0.0625, 0.0625, 0),
        (16, 2**-30, 0.0625, 0.0625, 0),
        (16, 4 / 64, 3 / 64, 5 / 64, 0),
        (16, 4 / 64, 3 / 64, 5 / 64, 2**-57),
    ],
)
def test_concentric_end_rims_retain_both_separation_components(bored, r, dr, z, limit, extra):
    pin = _bore(r - dr - 4) if bored else _design(_cylinder("pin", r - dr, 0, 4))
    scene = _pair(_bore(r), pin, (0, 0, z + 4 if bored else z), [0, 0, 1])
    square = Fraction(dr) ** 2 + (Fraction(z) + Fraction(extra)) ** 2
    _check(scene, limit, extra, square <= Fraction(limit) ** 2)


@pytest.mark.parametrize("x,y", [(20.5, 0), (0, 20.5), (-20.5, 0), (0, -20.5)])
def test_off_axis_pin_at_the_seam_and_away_from_it(x, y):
    pin = _design(_cylinder("pin", 4.5, 0, 4))
    scene = _pair(_bore(25.125), pin, (x, y, 3 / 32), [0, 0, 1])
    # Exact 3-4-5 triangle. Even the next slide must not inherit this result.
    _check(scene, 5 / 32, 0, True)
    _check(scene, 5 / 32, 2**-56, False)


@pytest.mark.parametrize("u,v", [(1, 0), (0, 1)])
def test_triangular_tip_under_an_annular_face(u, v):
    radius = 2.2
    tip = _design(
        dict(
            id="tip",
            op="extrude",
            profile=[[radius * u, radius * v], [-v, u], [v, -u]],
            z=0,
            height=1,
        )
    )
    scene = _pair(_bore(radius), tip, (0, 0, 0.0625), [-u, -v, 0])
    _check(scene, 0.0625, 0, True)
    _check(scene, 0.0625, 2**-31, False)


@pytest.mark.parametrize("x, sense", [(4.5625, 1), (1.9375, -1)])
def test_rim_equality_is_inclusive_on_either_side(x, sense):
    ring = _design(dict(id="rim", op="revolve", profile=[[2.5, -1], [4, -1], [4, 0], [2.5, 0]]))
    scene = _pair(ring, _design(_cylinder("pin", 0.5, -1, 1)), (x, 0, 0), [sense, 0, 0])
    _check(scene, 0.0625, 0, True)
    _check(scene, 0.0625, 2**-40, False)
