"""Screw kinematics, exact volume identities and real helical cuts/fusions."""

import math

import pytest
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN, TopAbs_OUT

from os_mech import KernelError, ModelError, advanced, build

SPRING = {"id": "spring", "op": "helix", "pitch": 4, "radius": 8, "wire_radius": 0.8, "turns": 2.25}
SHAFT = {"id": "shaft", "op": "cylinder", "origin": [0, 0, -1], "radius": 5, "height": 5}
THREAD = {
    "id": "ridge",
    "op": "thread",
    "pitch": 2,
    "turns": 1.25,
    "profile": [[4.5, -0.375], [5.5, -0.375], [5.5, 0.375], [4.5, 0.375]],
}


def _make(*features):
    return build(
        {
            "schema": "os-mech/design/1",
            "units": "mm",
            "features": features,
            "result": features[-1]["id"],
        }
    )


def _state(part, *point):
    return BRepClass3d_SolidClassifier(part._shape, gp_Pnt(*point), 1e-7).State()


@pytest.mark.parametrize(("hand", "sign"), [("right", 1), ("left", -1)])
def test_spring_multiple_turns_and_fractional_end_in_a_normal_plane(hand, sign):
    part = _make({**SPRING, "hand": hand})
    expected = math.pi * 0.8**2 * 2.25 * math.hypot(math.tau * 8, 4)
    assert part.volume_mm3 == pytest.approx(expected, rel=1e-8)
    center = advanced.helix_point(8, 4, 0.25, hand=hand)
    assert center == pytest.approx([0, 8 * sign, 1])
    assert _state(part, *center) == TopAbs_IN
    assert _state(part, 0, -8 * sign, 1) == TopAbs_OUT
    assert _state(part, *advanced.helix_point(8, 4, 2.125, hand=hand)) == TopAbs_IN
    assert _state(part, *advanced.helix_point(8, 4, 2.3, hand=hand)) == TopAbs_OUT
    bounds = part.inspect()["bounds_mm"]
    reach = 0.8 * 8 * math.tau / math.hypot(8 * math.tau, 4)
    assert bounds["min"] == pytest.approx([-8.8, -8.8, -reach], abs=2e-7)
    assert bounds["max"] == pytest.approx([8.8, 8.8, 9 + reach], abs=2e-7)


def test_thread_as_a_ridge_and_a_cut_share_the_same_pitch_and_span():
    ridge = _make(THREAD)
    assert ridge.volume_mm3 == pytest.approx(math.tau * 5 * 0.75 * 1.25, rel=1e-8)
    assert b"B_SPLINE_SURFACE" in ridge.step_bytes()
    for op, delta in (("cut", 4.5**2 - 5**2), ("fuse", 5.5**2 - 5**2)):
        part = _make(SHAFT, THREAD, {"id": "result", "op": op, "left": "shaft", "right": "ridge"})
        expected = math.pi * (25 * 5 + delta * 0.75 * 1.25)
        assert part.volume_mm3 == pytest.approx(expected, rel=2e-6)
        # At theta=pi/2 the groove is centered on z=.5. At z=1.5 it is absent.
        if op == "cut":
            assert _state(part, 0, 4.75, 0.5) == TopAbs_OUT
            assert _state(part, 0, 4.75, 1.5) == TopAbs_IN
        else:
            assert _state(part, 0, 5.25, 0.5) == TopAbs_IN
            assert _state(part, 0, 5.25, 1.5) == TopAbs_OUT


def test_rounded_left_handed_tool_uses_a_meridional_semicircle():
    profile = {"start": [5, -0.5], "segments": [{"arc": {"through": [5.5, 0], "to": [5, 0.5]}}]}
    tool = _make({**THREAD, "profile": profile, "hand": "left", "turns": 0.75})
    area = math.pi * 0.5**2 / 2
    radius = 5 + 4 * 0.5 / (3 * math.pi)
    assert tool.volume_mm3 == pytest.approx(area * radius * math.tau * 0.75, rel=1e-7)
    assert _state(tool, 0, -5.25, 0.5) == TopAbs_IN
    assert _state(tool, 0, 5.25, 0.5) == TopAbs_OUT


@pytest.mark.parametrize(
    "changes", [{"pitch": 1.6}, {"radius": 0.8}, {"wire_radius": 0}, {"turns": 0}]
)
def test_touching_turns_and_axis_rejected(changes):
    with pytest.raises(ModelError):
        _make({**SPRING, **changes})


@pytest.mark.parametrize(
    "changes",
    [
        {"pitch": 0.75},
        {"profile": [[0, 0], [1, 0], [1, 1]]},
        {
            "profile": {
                "start": [5, -0.5],
                "segments": [{"arc": {"through": [6.8, 0], "to": [5, 0.5]}}],
            },
            "pitch": 1.1,
        },
    ],
)
def test_profile_clearance_uses_the_entire_boundary(changes):
    with pytest.raises(KernelError) as caught:
        _make({**THREAD, **changes})
    assert (caught.value.code, caught.value.feature) == ("invalid_thread", "ridge")
