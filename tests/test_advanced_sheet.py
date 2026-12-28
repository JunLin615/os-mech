"""Nominal folded stock, neutral-line development and physical punch transfer."""

import math
from copy import deepcopy

import pytest
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN, TopAbs_OUT

from os_mech import KernelError, advanced, build

BEND = {"angle_deg": 90, "inside_radius": 2}
BRACKET = {
    "id": "bracket",
    "op": "sheet_metal",
    "width": 20,
    "thickness": 1,
    "lengths": [20, 12],
    "bends": [BEND],
    "k_factor": 0.4,
}


def _make(**changes):
    f = {**BRACKET, **changes}
    return build(
        {"schema": "os-mech/design/1", "units": "mm", "features": [f], "result": "bracket"}
    )


def _state(part, *xyz):
    return BRepClass3d_SolidClassifier(part._shape, gp_Pnt(*xyz), 1e-7).State()


def test_right_angle_exact_radii_and_user_supplied_neutral_axis():
    part = _make()
    assert part.volume_mm3 == pytest.approx(20 * (32 + math.pi / 2 * 2.5))
    info = part.inspect()
    assert info["bounds_mm"]["max"] == pytest.approx([23, 20, 15])
    radii = sorted(face["radius"] for face in info["faces"] if face["type"] == "cylinder")
    assert radii == pytest.approx([2, 3])
    assert _state(part, 22.5, 10, 10) == TopAbs_IN
    assert _state(part, 21.5, 10, 10) == TopAbs_OUT
    assert _make(k_factor=0.2).volume_mm3 == pytest.approx(part.volume_mm3)

    developed = advanced.flat_pattern(BRACKET)
    assert developed["schema"] == "os-mech/flat-pattern/1"
    length = 32 + math.pi / 2 * 2.4
    assert developed["outline_mm"][2] == pytest.approx([length, 20])
    assert developed["bends"][0]["center_mm"] == pytest.approx(20 + math.pi / 4 * 2.4)
    blank = _make(state="flat")
    assert blank.volume_mm3 == pytest.approx(20 * length)
    assert _make(state="flat", k_factor=0.5).volume_mm3 == pytest.approx(part.volume_mm3)


def test_two_opposed_bends_unequal_radii_and_per_bend_allowance():
    bends = [BEND, {"angle_deg": -90, "inside_radius": 3, "k_factor": 0.25}]
    stock = {**BRACKET, "bends": bends, "lengths": [20, 12, 14]}
    holes = [
        {"leg": i, "center": [x, y], "radius": r}
        for i, x, y, r in ((0, 10, 5, 2), (1, 6, 15, 2), (2, 7, 10, 3))
    ]
    data = {**stock, "holes": holes}
    original = deepcopy(data)
    part = _make(**data)
    lost = 17 * math.pi
    assert part.volume_mm3 == pytest.approx(20 * (46 + math.pi / 2 * (2.5 + 3.5)) - lost)
    # Leg 3 starts at x=26 and a centerline height of 18.5.
    for p in ((10, 5, 0.5), (22.5, 15, 9), (33, 10, 18.5)):
        assert _state(part, *p) == TopAbs_OUT
    assert _state(part, 33, 15, 18.5) == TopAbs_IN
    blank = _make(**data, state="flat")
    developed = advanced.flat_pattern(data)
    assert data == original
    b1, b2 = developed["bends"]
    first, second = math.pi / 2 * 2.4, math.pi / 2 * 3.25
    assert b1["allowance_mm"] == pytest.approx(first)
    assert b2["allowance_mm"] == pytest.approx(second)
    assert b2["start_mm"] == pytest.approx(32 + first)
    assert b2["end_mm"] == pytest.approx(32 + first + second)
    assert b2["angle_deg"] == -90
    assert blank.volume_mm3 == pytest.approx(20 * (46 + first + second) - lost)
    for hole, x in zip(developed["holes"], [10, 26 + first, 39 + first + second], strict=True):
        assert hole["center_mm"][0] == pytest.approx(x)
        assert _state(blank, *hole["center_mm"], 0.5) == TopAbs_OUT


def test_parameterized_return_bend_and_blank_coordinates_ignore_placement():
    bends = [{**BEND, "angle_deg": -180}]
    params = {"end": 12, "k": 0.5}
    f = {**BRACKET, "bends": bends, "lengths": [20, "$end"], "k_factor": "$k", "frame": "station"}
    blank = advanced.flat_pattern(f, params)
    assert blank["length_mm"] == pytest.approx(32 + math.pi * 2.5)
    actual = _make(bends=bends)
    assert actual.inspect()["bounds_mm"]["min"] == pytest.approx([0, 0, -5], abs=2e-7)


@pytest.mark.parametrize("state", ["formed", "flat"])
def test_crossing_received_stock_fails_even_when_requesting_blank(state):
    angles = [{"inside_radius": 1, "angle_deg": 160}] * 2
    with pytest.raises(KernelError) as caught:
        _make(state=state, lengths=[20, 4, 15], bends=angles)
    assert caught.value.feature == "bracket"
