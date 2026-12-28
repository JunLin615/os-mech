"""A sampled model check must retain the independent finite center measurement."""

import json
import math
from collections import Counter

import pytest

from os_mech import Frame, KernelError, ModelError, build, import_cad
from os_mech.axial import axial_profile
from os_mech.sections import material_intervals

BALL = dict(id="stock", op="sphere", center=[0, 0, 0], radius=10)
DISC = dict(id="stock", op="cylinder", origin=[0, 0, 0], radius=10, height=4)


def part(stock=BALL, tool=None):
    features = [stock]
    if tool:
        features.extend(
            [dict(tool, id="tool"), dict(id="cut", op="cut", left="stock", right="tool")]
        )
    return build(
        dict(schema="os-mech/design/1", units="mm", features=features, result=features[-1]["id"])
    )


@pytest.mark.parametrize("exchange", [False, True])
def test_sphere_uses_two_construction_chords_and_fourteen_holdouts(exchange):
    ball = part()
    if exchange:
        ball = build(import_cad(ball.step_bytes(), format="step")["document"])
    report = axial_profile(ball)
    assert report["schema"] == "os-mech/axial-profile/1"
    assert report["design_id"] == ball.design_id
    assert report["status"] == report["fit"]["status"] == "ok"
    assert report["center"] == material_intervals(ball, [0, 0, -11], [0, 0, 11])
    assert report["radius_mm"] == pytest.approx(10)
    assert report["center_difference_mm"] < 1e-10
    assert report["fit"]["center_thickness_mm"] == pytest.approx(20)
    first, last = report["fit"]["sides"]
    for side, sign in [(first, 1), (last, -1)]:
        assert side["type"] == "sphere"
        assert side["signed_radius_mm"] == pytest.approx(10 * sign)
        assert side["support_radius_mm"] == pytest.approx(10)
        assert side["max_radius_error_mm"] <= report["limit_mm"]
        assert side["vertex_local_z_mm"] == pytest.approx(-10 * sign)
        assert side["max_residual_mm"] < report["limit_mm"]
    rows = report["chords"]
    assert Counter(r["role"] for r in rows) == {"fit": 2, "holdout": 14}
    assert [c["radius_mm"] for c in rows if c["role"] == "fit"] == pytest.approx([0.9, 5.7])
    for i in range(0, 16, 4):
        for j in range(2):
            a, b = rows[i + j], rows[i + j + 2]
            assert a["xy_mm"] == pytest.approx([-v for v in b["xy_mm"]])
            assert a["ends_mm"] == pytest.approx(b["ends_mm"])
            assert a["surfaces"] == ["sphere", "sphere"]
    json.dumps(report, allow_nan=False)


def test_shallow_local_sag_far_from_origin_cannot_certify_the_wrong_radius():
    sphere = part(dict(BALL, center=[0, 0, 1e9], radius=1))
    report = axial_profile(sphere, radius_mm=0.005)
    assert report["center"]["status"] == "ok"
    assert report["status"] == report["fit"]["status"] == "unknown"
    assert report["reason"] == "radius_mismatch"
    assert report["fit"]["max_residual_mm"] < report["limit_mm"]
    assert any(s["max_radius_error_mm"] > report["limit_mm"] for s in report["fit"]["sides"])


def test_partial_sphere_obtains_a_planar_entry_and_spherical_exit():
    cap = part(BALL, dict(op="box", origin=[-20, -20, -20], size=[40, 40, 20]))
    report = axial_profile(cap, radius_mm=5)
    assert report["status"] == "ok"
    assert report["radius_mm"] == 5
    assert max(c["radius_mm"] for c in report["chords"]) == pytest.approx(2.85)
    front, back = report["fit"]["sides"]
    assert front["type"] == "plane" and front["signed_radius_mm"] is None
    assert front["vertex_local_z_mm"] == pytest.approx(0)
    assert back["type"] == "sphere" and back["signed_radius_mm"] == pytest.approx(-10)
    assert report["fit"]["center_thickness_mm"] == pytest.approx(10)


def test_translated_center_does_not_change_the_sign_or_support_of_the_estimate():
    z = 1e6
    report = axial_profile(part(dict(BALL, center=[0, 0, z])))
    assert report["status"] == "ok"
    assert [side["vertex_local_z_mm"] for side in report["fit"]["sides"]] == pytest.approx(
        [z - 10, z + 10], abs=1e-8
    )
    assert [side["signed_radius_mm"] for side in report["fit"]["sides"]] == pytest.approx(
        [10, -10], abs=1e-8
    )


@pytest.mark.parametrize(
    "tool,status,count",
    [
        (dict(op="cylinder", origin=[0.1, 0, -1], radius=0.1, height=6), "unknown", 0),
        (dict(op="cylinder", origin=[0, 0, -1], radius=0.1, height=6), "empty", 0),
        (dict(op="sphere", center=[0, 0, 2], radius=0.1), "ok", 2),
    ],
)
def test_consistent_off_axis_planes_cannot_override_an_unusable_center(tool, status, count):
    blank = part(DISC, tool)
    report = axial_profile(blank)
    assert report["status"] == "unknown" and report["reason"] == "unresolved_center"
    assert report["center"] == material_intervals(blank, [0, 0, -1], [0, 0, 5])
    assert report["center"]["status"] == status
    assert len(report["center"]["intervals"]) == count
    assert report["center_difference_mm"] is None
    assert report["fit"]["status"] == "ok"
    assert report["fit"]["center_thickness_mm"] == pytest.approx(4)
    json.dumps(report, allow_nan=False)


def test_small_central_recess_is_detected_independently_of_the_fit():
    blank = part(DISC, dict(op="cylinder", origin=[0, 0, 3], radius=0.1, height=2))
    report = axial_profile(blank)
    assert report["status"] == "unknown" and report["reason"] == "disagrees_with_center"
    assert report["fit"]["status"] == report["center"]["status"] == "ok"
    assert report["center_difference_mm"] == pytest.approx(1)
    assert report["fit"]["center_thickness_mm"] == pytest.approx(4)
    assert report["center"]["intervals"][0]["thickness_mm"] == pytest.approx(3)


def test_one_holdout_recess_rejects_the_model_without_moving_construction_points():
    x, y = 2.2 * math.cos(0.337), 2.2 * math.sin(0.337)
    blank = part(DISC, dict(op="cylinder", origin=[x, y, 3.99], radius=0.03, height=1))
    report = axial_profile(blank)
    assert report["center"]["status"] == "ok"
    assert report["status"] == "unknown" and report["reason"] == "holdout_residual"
    assert report["fit"]["max_residual_mm"] == pytest.approx(0.01)
    (outlier,) = [c for c in report["chords"] if max(c["residual_mm"]) > report["limit_mm"]]
    assert outlier["role"] == "holdout"
    assert outlier["xy_mm"] == pytest.approx([x, y])


def test_horizontal_cylinder_is_rejected_even_where_its_local_sag_is_unresolvable():
    pose = Frame.axis_angle((0, 1, 0), 90)
    stock = part(dict(DISC, origin=[0, 0, -10], radius=5, height=20, frame=pose.to_dict()))
    report = axial_profile(stock)
    assert report["center"]["status"] == "ok"
    assert report["status"] == "unknown" and report["reason"] == "holdout_residual"
    assert report["fit"]["max_residual_mm"] > 0.1
    tiny = axial_profile(stock, radius_mm=0.001)
    assert tiny["status"] == "unknown" and tiny["reason"] == "unsupported_surface"
    assert tiny["fit"]["max_residual_mm"] < tiny["limit_mm"]
    assert all(c["surfaces"] == ["cylinder", "cylinder"] for c in tiny["chords"])


def test_barely_decentered_analytic_support_is_not_coaxial_despite_small_residual():
    result = axial_profile(part(dict(BALL, center=[1e-4, 0, 0])), radius_mm=0.1)
    assert result["status"] == "unknown" and result["reason"] == "unsupported_surface"
    assert result["fit"]["max_residual_mm"] < result["limit_mm"]


def test_stations_outside_material_and_misaligned_local_axis_keep_diagnostics():
    result = axial_profile(part(), radius_mm=20)
    assert result["status"] == "unknown" and result["reason"] == "incomplete_station"
    assert len(result["chords"]) == 16
    assert [row["ends_mm"] for row in result["chords"][-4:]] == [None] * 4
    assert result["center"]["status"] == "ok"
    result = axial_profile(part(dict(BALL, center=[30, 0, 0])))
    assert result["reason"] == "unusable_local_axis" and result["center"]["status"] == "empty"
    for scale in [1e-8, 1e80]:
        report = axial_profile(part(), radius_mm=scale)
        assert report["reason"] == "unusable_radius" and report["center"]["status"] == "ok"
        json.dumps(report, allow_nan=False)


@pytest.mark.parametrize("radius", [True, 0, -1, float("nan"), float("inf"), "2"])
def test_invalid_sampling_radius_is_a_model_error(radius):
    with pytest.raises(ModelError) as caught:
        axial_profile(part(), radius_mm=radius)
    assert caught.value.path == "radius_mm"


def test_native_bounds_failure_reports_no_invented_measurements(monkeypatch):
    from os_mech import _surfaces

    def failed(_shape):
        raise KernelError("bounds_failed", "No finite extent")

    stock = part()
    monkeypatch.setattr(_surfaces, "bounds", failed)
    q = axial_profile(stock)
    assert q["reason"] == "bounds_failed"
    assert q["status"] == q["fit"]["status"] == "unknown"
    assert q["center"] is None and not q["chords"]
