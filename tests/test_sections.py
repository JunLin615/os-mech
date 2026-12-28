"""Analytic planar areas, boundary lengths, stock intervals and uncertain witnesses."""

import json
import math
from itertools import pairwise
from pathlib import Path

import pytest

from os_mech import Frame, ModelError, build, loads
from os_mech.sections import material_intervals, section


def _example(name):
    path = Path(__file__).resolve().parents[1] / "examples" / f"{name}.json"
    return build(loads(path.read_text(encoding="utf-8")))


def _part(**feature):
    return build(
        {
            "schema": "os-mech/design/1",
            "units": "mm",
            "features": [{"id": "solid", **feature}],
            "result": "solid",
        }
    )


def _box():
    return _part(op="box", origin=[-4, -3, 0], size=[8, 6, 5])


def test_annulus_metrics_are_independent_of_curve_sampling():
    part = _example("sleeve")
    frame = Frame(origin=(0, 0, 3))
    for tolerance in (0.2, 0.002, 1e-100):
        result = section(part, frame.to_dict(), deflection_mm=tolerance)
        assert result["status"] == "ok" and result["design_id"] == part.design_id
        assert result["frame"] == frame.to_dict()
        assert result["area_mm2"] == pytest.approx(math.pi * (16**2 - 11.5**2))
        assert result["perimeter_mm"] == pytest.approx(2 * math.pi * (16 + 11.5))
        (region,) = result["regions"]
        assert region["centroid_mm"] == pytest.approx([0, 0], abs=1e-9)
        assert [loop["role"] for loop in region["loops"]] == ["outer", "hole"]
        for loop, radius in zip(region["loops"], (16, 11.5), strict=True):
            (curve,) = loop["curves"]
            assert curve["type"] == "circle" and curve["radius_mm"] == pytest.approx(radius)
            assert curve["length_mm"] == pytest.approx(2 * math.pi * radius)
            if tolerance < 1e-50:
                assert curve["samples_mm"] is None
                continue
            points = curve["samples_mm"]
            assert points[0] == pytest.approx(points[-1], abs=1e-9)
            for (x, y), (u, v) in pairwise(points):
                assert radius - math.hypot((x + u) / 2, (y + v) / 2) <= tolerance
        json.dumps(result, allow_nan=False)


def test_five_holes_and_disconnected_longitudinal_regions():
    plate = section(_example("plate"), Frame(origin=(0, 0, 3)))
    assert len(plate["regions"][0]["loops"]) == 6
    assert plate["area_mm2"] == pytest.approx(64 * 40 - math.pi * (11**2 + 4 * 1.7**2))
    assert plate["perimeter_mm"] == pytest.approx(208 + 2 * math.pi * (11 + 4 * 1.7))
    sleeve = section(_example("sleeve"), Frame.axis_angle((1, 0, 0), 90))
    assert [region["area_mm2"] for region in sleeve["regions"]] == pytest.approx([45, 45])
    assert sleeve["perimeter_mm"] == pytest.approx(68)


def test_placed_asymmetric_profile_gives_connected_curves_in_the_requested_coordinates():
    pose = Frame.axis_angle((1, 2, 3), 61, origin=(22, 10, -3))
    part = _part(
        op="extrude", profile=[[0, 0], [4, 0], [0, 3]], z=0, height=4, frame=pose.to_dict()
    )
    workplane = pose.compose(Frame(origin=(100, 2, 2)))
    result = section(part, workplane)
    assert result["area_mm2"] == pytest.approx(6)
    assert result["perimeter_mm"] == pytest.approx(12)
    (region,) = result["regions"]
    assert region["centroid_mm"] == pytest.approx([4 / 3 - 100, -1])
    curves = region["loops"][0]["curves"]
    assert len(curves) == 3
    for first, second in pairwise([*curves, curves[0]]):
        assert first["type"] == "line"
        assert first["end_mm"] == pytest.approx(second["start_mm"])


def test_oblique_section_uses_ellipse_geometry():
    cylinder = _part(op="cylinder", origin=[0, 0, -10], radius=3, height=20)
    result = section(cylinder, Frame.axis_angle((0, 1, 0), 60))
    assert result["area_mm2"] == pytest.approx(math.pi * 6 * 3)
    curves = result["regions"][0]["loops"][0]["curves"]
    assert all(c["type"] == "ellipse" and c["samples_mm"] for c in curves)
    assert curves[0]["major_radius_mm"] == pytest.approx(6)
    assert curves[0]["minor_radius_mm"] == pytest.approx(3)


def test_spline_chords_approximate_a_parabolic_section_within_the_requested_distance():
    from OCP.BRepBuilderAPI import (
        BRepBuilderAPI_MakeEdge,
        BRepBuilderAPI_MakeFace,
        BRepBuilderAPI_MakeWire,
    )
    from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
    from OCP.collections import Array1_gp_Pnt
    from OCP.Geom import Geom_BezierCurve
    from OCP.gp import gp_Pnt, gp_Vec

    from os_mech._section import slice_solid

    poles = Array1_gp_Pnt(1, 4)
    for i, (x, y) in enumerate([(0, 0), (1, 2), (2, 2), (3, 0)], 1):
        poles.SetValue(i, gp_Pnt(x, y, 0))
    curve = Geom_BezierCurve(poles)
    arch = BRepBuilderAPI_MakeEdge(curve).Edge()
    base = BRepBuilderAPI_MakeEdge(curve.EndPoint(), curve.StartPoint()).Edge()
    face = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(arch, base).Wire(), True).Face()
    shape = BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, 4)).Shape()
    result = slice_solid(shape, Frame(origin=(0, 0, 2)), 0.002)
    assert result["area_mm2"] == pytest.approx(3)
    curves = result["regions"][0]["loops"][0]["curves"]
    arc = next(c for c in curves if c["type"] != "line")
    points = arc["samples_mm"]
    assert points[0] == pytest.approx(arc["start_mm"])
    assert points[-1] == pytest.approx(arc["end_mm"])

    def distance(x, y, a, b):
        u, v = b[0] - a[0], b[1] - a[1]
        t = ((x - a[0]) * u + (y - a[1]) * v) / (u**2 + v**2)
        t = min(1, max(0, t))
        return math.hypot(x - a[0] - t * u, y - a[1] - t * v)

    for i in range(501):
        t = i / 500
        x, y = 3 * t, 6 * t * (1 - t)
        assert min(distance(x, y, a, b) for a, b in pairwise(points)) <= 0.002


def test_disjoint_section_is_distinct_from_coincident_or_tangent():
    result = section(_box(), Frame(origin=(0, 0, 7)))
    assert result["status"] == "empty" and result["regions"] == []
    assert result["area_mm2"] == result["perimeter_mm"] == 0
    assert section(_box(), Frame())["reason"] == "coincident_face"
    tangent = Frame(origin=(0, 11, 0), z=(0, 1, 0))
    grazes_hole = section(_example("plate"), tangent)
    assert grazes_hole["status"] == "unknown"
    assert grazes_hole["area_mm2"] is grazes_hole["perimeter_mm"] is None


def test_material_probe_separates_two_walls_and_does_not_count_the_bore():
    part = _example("sleeve")
    start = [-20, 0, 3]
    result = material_intervals(part, start, [20, 0, 3])
    start[0] = 0
    assert result["status"] == "ok" and result["length_mm"] == 40
    assert result["start"][0] == -20
    assert result["design_id"] == part.design_id
    first, second = result["intervals"]
    assert first["start_mm"] == pytest.approx(4)
    assert first["end_mm"] == pytest.approx(8.5)
    assert second["entry_mm"] == pytest.approx([11.5, 0, 3])
    assert second["exit_mm"] == pytest.approx([16, 0, 3])
    assert [first["thickness_mm"], second["thickness_mm"]] == pytest.approx([4.5, 4.5])
    assert material_intervals(part, [0, 0, -4], [0, 0, 20])["status"] == "empty"
    json.dumps(result, allow_nan=False)


def test_oblique_reverse_probe_and_interior_void_endpoint():
    result = material_intervals(_box(), [8, 0, 4], [-8, 0, 0])
    (interval,) = result["intervals"]
    assert interval["entry_mm"] == pytest.approx([4, 0, 3])
    assert interval["exit_mm"] == pytest.approx([-4, 0, 1])
    assert interval["thickness_mm"] == pytest.approx(math.hypot(8, 2))
    wall = material_intervals(_example("sleeve"), [20, 0, 9], [0, 0, 9])
    assert wall["intervals"][0]["thickness_mm"] == pytest.approx(2)


@pytest.mark.parametrize(
    ("start", "end"),
    [
        ([0, 0, 2], [8, 0, 2]),  # inside endpoint
        ([-8, 0, 2], [4, 0, 2]),  # boundary endpoint
        ([-8, 3, 2], [8, 3, 2]),  # along a face
        ([-8, -6, 2], [8, 6, 2]),  # through two edges
        ([-8, 3.0000001, 2], [8, 3.0000001, 2]),  # unresolved near miss
    ],
)
def test_boundary_or_incomplete_probe_returns_no_thickness(start, end):
    result = material_intervals(_box(), start, end)
    assert result["status"] == "unknown" and result["error"]["code"]
    assert result["intervals"] == []


def test_tangent_to_inner_wall_cannot_report_a_fictitious_thick_single_wall():
    result = material_intervals(_example("plate"), [-40, 11, 2], [40, 11, 2])
    assert result["status"] == "unknown" and result["reason"] == "tangent_probe"
    assert result["intervals"] == []


def test_invalid_inputs_and_native_failures(monkeypatch):
    from os_mech import _section

    part = _box()
    for value in (0, -1, True, math.inf):
        with pytest.raises(ModelError) as invalid:
            section(part, Frame(), deflection_mm=value)
        assert invalid.value.path == "deflection_mm"
    with pytest.raises(ModelError):
        section(part, {"origin": [0, 0, 1]})
    with pytest.raises(ModelError):
        material_intervals(part, [0, False, 0], [0, 0, 1])
    with pytest.raises(ModelError):
        material_intervals(part, [0, 0, 0], [0, 0, 0])
    assert section(part, Frame(origin=(1e80, 0, 3)))["reason"] == "insufficient_precision"
    assert material_intervals(part, [-1e80, 0, 3], [8, 0, 3])["status"] == "unknown"

    def broken(*args):
        raise RuntimeError("native failure")

    monkeypatch.setattr(_section, "_boolean", broken)
    assert section(part, Frame(origin=(0, 0, 3)))["status"] == "unknown"
    assert material_intervals(part, [-8, 0, 3], [8, 0, 3])["status"] == "unknown"
