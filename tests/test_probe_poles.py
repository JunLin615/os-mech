"""A degenerate sphere parameter and a physical tangent need different evidence."""

import json

import pytest
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.TopAbs import TopAbs_OUT

from os_mech import Frame, _section, build, import_cad
from os_mech.sections import material_intervals

BALL = dict(id="outer", op="sphere", center=[0, 0, 0], radius=10)
A, B = [0, 0, -20], [0, 0, 20]


def solid(*features):
    return build(
        dict(schema="os-mech/design/1", units="mm", features=features, result=features[-1]["id"])
    )


def hollow():
    return solid(
        BALL,
        dict(BALL, id="inner", radius=5),
        dict(id="shell", op="cut", left="outer", right="inner"),
    )


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("exchange", [False, True])
def test_poles_retain_native_hits_and_recover_directed_diameter(reverse, exchange):
    part = solid(BALL)
    if exchange:
        part = build(import_cad(part.step_bytes(), format="step")["document"])
    start, end = (B, A) if reverse else (A, B)
    probe = material_intervals(part, start, end)
    assert probe["status"] == "ok"
    (span,) = probe["intervals"]
    assert span["thickness_mm"] == pytest.approx(20)
    assert [span["start_mm"], span["end_mm"]] == pytest.approx([10, 30])
    assert span["entry_mm"] == pytest.approx([0, 0, 10 if reverse else -10])
    assert span["exit_mm"] == pytest.approx([0, 0, -10 if reverse else 10])
    first, last = probe["events"]
    assert [first["transition"], last["transition"]] == ["enter", "exit"]
    assert first["witness_states"] == ["out", "in"]
    assert last["witness_states"] == ["in", "out"]
    for event, key, sign in [(first, "entry_mm", -1), (last, "exit_mm", 1)]:
        assert event["native_transition"] == "tangent"
        assert event["face_state"] == "on"
        assert event["method"] == "spherical_pole"
        assert event["normal_dot"] == pytest.approx(sign)
        assert event["point_mm"] == pytest.approx(span[key])
        assert event["seam"] and event["full_pole"]
        assert event["pole_distance_mm"] <= 1e-6
        assert event["trim_distance_mm"] is None
    json.dumps(probe, allow_nan=False)


@pytest.mark.parametrize("radius", [30, 127.7, 127.8, 1000])
def test_sample_scale_preserves_classifier_and_native_sphere_crossings(radius):
    part = solid(dict(BALL, radius=radius))
    probe = material_intervals(part, [0, 0, -2 * radius], [0, 0, 2 * radius])
    assert probe["status"] == "ok"
    assert probe["intervals"][0]["thickness_mm"] == pytest.approx(2 * radius)
    for event in probe["events"]:
        if event["native_transition"] == "tangent":
            assert event["method"] == "spherical_pole"
            assert event["witness_step_mm"] >= radius * 1e-6
        else:
            assert event["method"] == "native"
            assert event["transition"] == event["native_transition"]


def test_indirect_sphere_and_reversed_cavity_each_use_their_own_orientation():
    mirror = solid(
        BALL,
        dict(id="reflection", op="mirror", source="outer", normal=[1, 0, 0], point=[0, 0, 0]),
    )
    reflected = material_intervals(mirror, A, B)
    assert reflected["status"] == "ok"
    assert all(e["face_reversed"] and not e["sphere_direct"] for e in reflected["events"])
    assert [e["normal_dot"] for e in reflected["events"]] == pytest.approx([-1, 1])
    for start, end in ((A, B), (B, A)):
        result = material_intervals(hollow(), start, end)
        assert [s["thickness_mm"] for s in result["intervals"]] == pytest.approx([5, 5])
        assert [e["normal_dot"] for e in result["events"]] == pytest.approx([-1, 1, -1, 1])
        assert [e["face_reversed"] for e in result["events"]] == [False, True, True, False]
    cavity = material_intervals(hollow(), [0, 0, 0], B)
    assert cavity["intervals"][0]["thickness_mm"] == pytest.approx(5)


@pytest.mark.parametrize("angle, translation", [(49, (0, 0, 0)), (0, (1e6, -2e6, 3e6))])
def test_moved_support_and_hit_coordinates_remain_in_the_callers_frame(angle, translation):
    pose = Frame.axis_angle((1, 2, 3), angle, translation)
    part = solid(dict(BALL, frame=pose.to_dict()))
    q = material_intervals(part, pose.point(A), pose.point(B))
    assert q["status"] == "ok"
    for event, z in zip(q["events"], [-10, 10], strict=True):
        assert event["point_mm"] == pytest.approx(pose.point((0, 0, z)), abs=1e-8)
        assert event["sphere_center_mm"] == pytest.approx(translation, abs=1e-8)
        assert event["normal_dot"] == pytest.approx(z / 10)


def test_oblique_secant_and_regular_seam_retain_actual_path_length():
    part = solid(BALL)
    a, b = [-20, 0, -5], [20, 0, 25]
    for start, end, lo in [(a, b, 13), (b, a, 25)]:
        probe = material_intervals(part, start, end)
        (span,) = probe["intervals"]
        assert span["start_mm"] == pytest.approx(lo)
        assert span["thickness_mm"] == pytest.approx(12)
        assert sorted(e["method"] for e in probe["events"]) == ["native", "spherical_pole"]
    seam = material_intervals(part, [-20, 0, 0], [20, 0, 0])
    assert seam["status"] == "ok"
    assert all(e["method"] == "native" for e in seam["events"])
    assert seam["events"][1]["seam"] and not seam["events"][1]["full_pole"]


@pytest.mark.parametrize(
    "a,b",
    [
        ([-20, 0, 10], [20, 0, 10]),  # exact pole tangent
        ([-2, 0, 9.998], [2, 0, 10.002]),  # shallow near-pole incidence
        ([10, -20, 0], [10, 20, 0]),  # equator seam tangent
        ([-20, 10, 0], [20, 10, 0]),  # away from the seam
    ],
)
def test_grazing_events_cannot_be_promoted(a, b):
    result = material_intervals(solid(BALL), a, b)
    assert result["status"] == "unknown" and result["reason"] == "tangent_probe"
    assert result["intervals"] == []
    (hit,) = [e for e in result["events"] if e["native_transition"] == "tangent"]
    assert hit["reason"] == "grazing" and hit["transition"] is None
    assert abs(hit["normal_dot"]) < 0.01


def test_internal_tangent_invalidates_entire_span_but_retains_all_raw_hits():
    result = material_intervals(hollow(), [-20, 0, 5], [20, 0, 5])
    assert result["status"] == "unknown" and result["intervals"] == []
    assert [e["native_transition"] for e in result["events"]] == ["enter", "tangent", "exit"]
    assert result["events"][1]["reason"] == "grazing"


def test_real_trim_through_both_poles_is_ambiguous_even_where_a_seam_meets_it():
    part = solid(
        BALL,
        dict(id="tool", op="box", origin=[-20, -20, -20], size=[20, 40, 40]),
        dict(id="half", op="cut", left="outer", right="tool"),
    )
    q = material_intervals(part, A, B)
    assert q["status"] == "unknown" and q["intervals"] == []
    assert any(e.get("seam") and e.get("reason") == "physical_trim" for e in q["events"])
    assert all(e["transition"] is None for e in q["events"])


@pytest.mark.parametrize("z", [0, -10, -10.0000015])
def test_unresolved_and_non_exterior_endpoints_never_yield_partial_intervals(z):
    q = material_intervals(solid(BALL), [0, 0, z], B)
    assert q["status"] == "unknown" and q["intervals"] == []
    if z < -10:
        assert q["events"][0]["reason"] == "short_neighbor"
    else:
        assert q["reason"] == "endpoint_not_outside"


def test_no_extrapolation_or_generalization_to_other_singularities():
    assert material_intervals(solid(BALL), A, [0, 0, -11])["status"] == "empty"
    cone = solid(dict(id="cone", op="cone", origin=[0, 0, 0], radii=[0, 7], height=10))
    q = material_intervals(cone, A, B)
    assert q["status"] == "unknown" and q["reason"] == "tangent_probe"
    assert q["events"][0]["surface"] == "cone" and q["events"][0]["transition"] is None


def test_pole_correction_cannot_override_disagreement_with_clipping(monkeypatch):
    part = solid(BALL)
    monkeypatch.setattr(_section, "_boolean", lambda op, edge, shape: edge)
    result = material_intervals(part, A, B)
    assert result["reason"] == "inconsistent_probe" and result["intervals"] == []
    assert all(e["method"] == "spherical_pole" for e in result["events"])


@pytest.mark.parametrize("midpoint", [True, False])
def test_contradictory_classifier_cannot_be_overruled_by_a_radius(monkeypatch, midpoint):
    class Classifier:
        def __init__(self, shape):
            self.base = BRepClass3d_SolidClassifier(shape)

        def Perform(self, point, tol):
            self.base.Perform(point, tol)
            self.reject = abs(point.Z()) < tol if midpoint else abs(abs(point.Z()) - 10) < 0.01

        def State(self):
            return TopAbs_OUT if self.reject else self.base.State()

    part = solid(BALL)
    monkeypatch.setattr(_section, "BRepClass3d_SolidClassifier", Classifier)
    q = material_intervals(part, A, B)
    assert q["status"] == "unknown" and q["intervals"] == []
    if midpoint:
        assert q["reason"] == "ambiguous_probe"
    else:
        assert q["events"][0]["reason"] == "unconfirmed_sides"
