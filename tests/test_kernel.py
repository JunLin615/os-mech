"""Analytic checks of native solids, spatial queries and STEP exchange."""

import math
from io import BytesIO

import pytest
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_SOLID

from os_mech._kernel import build, measure, step_bytes, volume
from os_mech.errors import KernelError


def _make(*features):
    return build({"features": list(features), "result": features[-1]["id"]})


def _box(name, origin, size=(2, 2, 2)):
    return {"id": name, "op": "box", "origin": list(origin), "size": list(size)}


def _cylinder(radius):
    return {"id": "tool", "op": "cylinder", "origin": [0, 0, -1], "radius": radius, "height": 6}


def _combine(op):
    return {"id": "result", "op": op, "left": "base", "right": "tool"}


def _plate():
    return _make(_box("base", (-5, -5, 0), (10, 10, 4)), _cylinder(2), _combine("cut"))


@pytest.mark.parametrize(("op", "expected_volume"), [("cut", 4), ("fuse", 12), ("common", 4)])
def test_boolean_returns_one_solid(op, expected_volume):
    shape = _make(_box("base", (0, 0, 0)), _box("tool", (1, 0, 0)), _combine(op))
    assert shape.ShapeType() == TopAbs_SOLID
    assert volume(shape) == pytest.approx(expected_volume)


@pytest.mark.parametrize(
    ("op", "tool"),
    [
        ("cut", _box("tool", (0, 0, 0))),
        ("common", _box("tool", (2, 0, 0))),
        ("fuse", _box("tool", (3, 0, 0))),
        ("cut", _box("tool", (0.5, 0, 0), (1, 2, 2))),
    ],
)
def test_reject_empty_and_disconnected_intermediates(op, tool):
    with pytest.raises(KernelError) as caught:
        _make(_box("base", (0, 0, 0)), tool, _combine(op), _box("later", (3, 3, 3)))
    assert caught.value.code == "solid_count"
    assert caught.value.feature == "result"


def test_native_failure_is_attributed_to_feature():
    with pytest.raises(KernelError) as caught:
        _make(_box("thin", (0, 0, 0), (1e-12, 2, 2)))
    assert caught.value.feature == "thin"
    assert caught.value.code == "build_failed"


@pytest.mark.parametrize(
    "profile", [[[0, 0], [2, 2], [0, 2], [1, 0]], [[0, 0], [1e-12, 0], [3, 0], [0, 2]]]
)
def test_self_crossing_or_collapsed_profile(profile):
    with pytest.raises(KernelError) as caught:
        _make({"id": "web", "op": "extrude", "profile": profile, "z": 1, "height": 2})
    assert caught.value.code == "invalid_profile"
    assert caught.value.feature == "web"


@pytest.mark.parametrize("inner", [0, 1])
def test_revolve_about_world_z(inner):
    profile = [[inner, -1], [inner, 3], [2, 3], [2, -1]]
    shape = _make({"id": "turned", "op": "revolve", "profile": profile})
    assert volume(shape) == pytest.approx(4 * math.pi * (4 - inner**2))
    upper = _make(_box("probe", (1, 0, 4)))
    assert measure(shape, upper)["gap_mm"] == pytest.approx(1)


def test_disconnected_intersections_are_summed_for_measurement():
    profile = [[0, 0], [4, 0], [4, 4], [3, 4], [3, 1], [1, 1], [1, 4], [0, 4]]
    fork = _make({"id": "fork", "op": "extrude", "profile": profile, "z": 3, "height": 2})
    bar = _make(_box("bar", (-1, 2, 4), (6, 1, 2)))
    assert volume(fork) == pytest.approx(20)
    assert measure(fork, bar) == {
        "interference_mm3": pytest.approx(2),
        "gap_mm": 0.0,
        "nearest_mm": None,
    }


def test_containment_is_interference_even_with_disjoint_boundaries():
    outside = _make(_box("outer", (0, 0, 0), (4, 4, 4)))
    inside = _make(_box("inner", (1, 1, 1)))
    result = measure(outside, inside)
    assert result["interference_mm3"] == pytest.approx(8)
    assert result["gap_mm"] == 0
    assert result["nearest_mm"] is None


@pytest.mark.parametrize("radius", [1.5, 2])
def test_bore_clearance_and_contact_witnesses(radius):
    result = measure(_plate(), _make(_cylinder(radius)))
    assert result["interference_mm3"] == 0
    assert result["gap_mm"] == pytest.approx(2 - radius)
    plate_point, shaft_point = result["nearest_mm"]
    assert math.dist(plate_point, shaft_point) == pytest.approx(2 - radius)
    assert math.hypot(*plate_point[:2]) == pytest.approx(2)
    assert math.hypot(*shaft_point[:2]) == pytest.approx(radius)


def test_small_resolved_overlap_is_preserved():
    radius = 2.00001
    result = measure(_plate(), _make(_cylinder(radius)))
    assert result["interference_mm3"] == pytest.approx(4 * math.pi * (radius**2 - 4))
    assert result["gap_mm"] == 0
    assert result["nearest_mm"] is None


def test_step_round_trip_preserves_solid_bore_and_mm_units(capfd):
    data = step_bytes(_plate())
    assert capfd.readouterr().out == ""
    reader = STEPControl_Reader()
    assert reader.ReadStream("plate.step", BytesIO(data)) == IFSelect_RetDone
    assert reader.TransferRoots() == 1
    shape = reader.OneShape()
    assert shape.ShapeType() == TopAbs_SOLID
    assert BRepCheck_Analyzer(shape).IsValid()
    assert volume(shape) == pytest.approx(400 - 16 * math.pi)
    assert measure(shape, _make(_cylinder(1.5)))["gap_mm"] == pytest.approx(0.5)
