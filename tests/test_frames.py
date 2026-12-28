"""Frame conventions and validation without a native geometry dependency."""

import math
from dataclasses import FrozenInstanceError

import pytest

from os_mech.frames import Frame, resolve_frame, resolve_frames
from os_mech.model import ModelError


def test_identity_and_detached_coordinates():
    data = {"origin": [0, 0, 0], "x": [1, 0, 0], "z": [0, 0, 1]}
    pose = Frame.from_dict(data)
    assert pose == Frame.identity() == Frame()
    data["x"][0] = 99
    pose.to_dict()["origin"][2] = 31
    assert pose.x == (1, 0, 0)
    assert pose.y == (0, 1, 0)
    assert pose.origin == (0, 0, 0)
    with pytest.raises(FrozenInstanceError):
        pose.x = (0, 1, 0)


def test_exact_quarter_turns_and_right_handed_workplane():
    pose = Frame.axis_angle((0, 2, 0), 90, origin=(7, 8, 9))
    assert pose == Frame((7, 8, 9), x=(0, 0, -1), z=(1, 0, 0))
    assert pose.y == (0, 1, 0)
    assert pose.point([1, 2, 3]) == (10, 10, 8)
    assert pose.direction((1, 2, 3)) == (3, 2, -1)
    assert pose.direction((0, 0, 0)) == (0, 0, 0)
    assert Frame.axis_angle((0, -1, 0), 270, pose.origin) == pose
    assert Frame.axis_angle((0, 0, 1), 450).x == (0, 1, 0)
    assert Frame.axis_angle((1, 0, 0), -90).z == (0, 1, 0)
    assert Frame.axis_angle((0, 1, 0), 180).x == (-1, 0, 0)
    assert Frame.axis_angle((1, 2, 3), 360) == Frame.identity()


def test_arbitrary_axis_matches_a_known_rotation_and_preserves_lengths():
    # Positive 120 degrees about the cube diagonal cycles x to y to z.
    pose = Frame.axis_angle((1, 1, 1), 120)
    assert pose.direction((1, 2, 3)) == pytest.approx((3, 1, 2), abs=1e-14)
    for magnitude in (1e-320, 1e308):
        assert Frame.axis_angle((magnitude,) * 3, 120) == pose
    turn = Frame.axis_angle((-1, 3, 4), -33.4)
    assert turn.direction((-1, 3, 4)) == pytest.approx((-1, 3, 4), abs=1e-14)
    assert math.hypot(*turn.direction((5, 12, 0))) == pytest.approx(13, abs=1e-14)


def test_compose_applies_child_then_parent_and_inverse_undoes_both():
    parent = Frame.axis_angle((0, 0, 1), 90, (7, -1, 3))
    child = Frame.axis_angle((1, 0, 0), 90, (1, 4, -6))
    pose = parent.compose(child)
    assert pose.origin == (3, 0, -3)
    assert pose.point((2, 3, 4)) == (7, 2, 0)
    assert pose != child.compose(parent)
    assert pose.inverse().compose(pose) == pose.compose(pose.inverse()) == Frame.identity()
    assert pose.inverse() == child.inverse().compose(parent.inverse())


def test_oblique_round_trip_for_points_directions_and_serialization():
    parent = Frame.axis_angle((1, 3, 5), 73.1, (-2, 4, 8))
    child = Frame.axis_angle((5, 2, -1), -41.3, (10, -3, 0))
    pose = parent.compose(child)
    assert Frame.from_dict(pose.to_dict()) == pose
    for v in ((1, 2, 3), (0, 0, 0), (-20, 0, 100)):
        assert pose.point(v) == pytest.approx(parent.point(child.point(v)), abs=1e-12)
        assert pose.direction(v) == pytest.approx(parent.direction(child.direction(v)), abs=1e-12)
        assert pose.inverse().point(pose.point(v)) == pytest.approx(v, abs=1e-12)
        assert pose.inverse().direction(pose.direction(v)) == pytest.approx(v, abs=1e-12)


def test_named_frames_are_independent_literal_snapshots():
    raw = {"origin": (4, "$offset", 8), "x": [1, 0, 0], "z": [0, 1, 0]}
    resolved = resolve_frames({"Top": raw, "top": raw}, "frames", {"offset": 6})
    assert resolved["Top"] == resolved["top"] == Frame((4, 6, 8), z=(0, 1, 0)).to_dict()
    assert all(type(n) is float for v in resolved["Top"].values() for n in v)
    assert resolve_frames(resolved, "frames", {}) == resolved
    resolved["Top"]["origin"][1] = 7
    resolved["top"]["x"][0] = -1
    assert resolved["top"]["origin"][1] == 6
    assert raw["origin"][1] == "$offset"
    assert resolved["Top"]["x"][0] == raw["x"][0] == 1


def test_small_rounding_errors_are_removed_before_transforming_points():
    raw = {"origin": (0, 0, 0), "x": (1 - 5e-10, 0, 4e-10), "z": (0, 0, 1 + 2e-10)}
    assert resolve_frame(raw, "frame", {}) == Frame.identity().to_dict()
    assert Frame.from_dict(raw) == Frame.identity()


@pytest.mark.parametrize(
    ("fields", "code", "suffix"),
    [
        ({"y": [0, -1, 0]}, "unknown_field", ".y"),
        ({"parent": "another"}, "unknown_field", ".parent"),
        ({"origin": [0, "$bad", 1]}, "unknown_parameter", ".origin[1]"),
        ({"origin": [0, True, 1]}, "invalid_number", ".origin[1]"),
        ({"origin": [0, 1, 2, 3]}, "invalid_type", ".origin"),
        ({"x": ["$offset", 0, 0]}, "invalid_number", ".x[0]"),
        ({"x": [True, 0, 0]}, "invalid_number", ".x[0]"),
        ({"x": [1, math.nan, 0]}, "invalid_number", ".x[1]"),
        ({"z": [0, math.inf, 0]}, "invalid_number", ".z[1]"),
        ({"z": [0, 0, 10**400]}, "invalid_number", ".z[2]"),
        ({"z": [0, 1]}, "invalid_type", ".z"),
        ({"z": [0, 0, 0]}, "invalid_frame", ".z"),
        ({"x": [1.00001, 0, 0]}, "invalid_frame", ".x"),
        ({"x": [0, 0, -1]}, "invalid_frame", ""),
        ({"x": [1, 0, 2e-9]}, "invalid_frame", ""),
    ],
)
def test_invalid_frames_include_nested_path(fields, code, suffix):
    path = "checks[0].against.frames"
    bad = {**Frame.identity().to_dict(), **fields}
    with pytest.raises(ModelError) as caught:
        resolve_frames({"drill": bad}, path, {"offset": 1})
    assert (caught.value.code, caught.value.path) == (code, f"{path}.drill{suffix}")


@pytest.mark.parametrize("bad", [{1: {}}, {" ": {}}, {"drill": "parent"}, {"drill": {}}, None])
def test_frames_are_named_objects_with_all_three_coordinates(bad):
    with pytest.raises(ModelError):
        resolve_frames(bad, "frames", {})


def test_python_operations_reject_nonrigid_or_nonfinite_inputs_and_results():
    with pytest.raises(ModelError, match="unit"):
        Frame(x=(2, 0, 0))
    with pytest.raises(ModelError, match="orthogonal"):
        Frame(z=(1, 0, 0))
    with pytest.raises(ModelError, match="nonzero"):
        Frame.axis_angle((0, 0, 0), 45)
    with pytest.raises(ModelError, match="finite"):
        Frame.axis_angle((1, 0, 0), math.inf)
    with pytest.raises(ModelError, match="finite"):
        Frame().direction((0, math.nan, 0))
    with pytest.raises(ModelError, match="finite"):
        Frame((1e308, 0, 0)).point((1e308, 0, 0))
