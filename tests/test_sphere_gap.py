"""Closed-form distances that a nonstationary polar vertex can overestimate."""

import math

import pytest

from os_mech import Frame, build, check_gauges
from os_mech._kernel import measure
from os_mech._placement import place

ORIGIN = (2.126, 0.4, 0)
R, S = 0.625, 1.5
GAP = math.hypot(*ORIGIN) - R - S
CYLINDER = dict(id="c", op="cylinder", origin=[0, 0, -S], radius=S, height=2 * S)


def design(*features):
    return dict(schema="os-mech/design/1", units="mm", features=features, result=features[-1]["id"])


def ball(radius, keep=None):
    stock = dict(id="s", op="sphere", center=[0, 0, 0], radius=radius)
    if keep is None:
        return design(stock)
    # Local -Z faces the other solid. Removing it leaves only the flat
    # disk and the opposite hemisphere eligible for distance witnesses.
    z = 0 if keep == "near" else -3
    tool = dict(id="tool", op="box", origin=[-3, -3, z], size=[6, 6, 3])
    return design(stock, tool, dict(id="half", op="cut", left="s", right="tool"))


def posed(document, pose):
    return place(build(document)._shape, pose.to_dict())


def radial_frame(center):
    return Frame(center, (0, 1, 0), (1, 0, 0))


def gauge(center, minimum, accelerate, *, target=(0, 0, 0), stock=None):
    scene = dict(
        schema="os-mech/assembly/1",
        units="mm",
        parts={"part": ball(S) if stock is None else stock},
        instances=[dict(id="target", part="part", frame=Frame(target).to_dict())],
    )
    tool = dict(id="g", design=ball(R), minimum_mm=minimum, frame=radial_frame(center).to_dict())
    report = check_gauges(scene, [tool], accelerate=accelerate)
    row = report["checks"][0]["instances"][0]
    assert row["status"] == report["status"]
    return row


@pytest.mark.parametrize("accelerate", [True, False])
@pytest.mark.parametrize(
    "center,target,minimum",
    [
        (ORIGIN, (0, 0, 0), 0.045),
        (
            (14.523426468166644, 3.5211853969913127, -1.2440283345275989),
            (8.25, 3.5, -1.25),
            4.148467,
        ),
    ],
)
def test_clearance_threshold_cannot_land_between_real_gap_and_polar_witness(
    center, target, minimum, accelerate
):
    expected = math.dist(center, target) - R - S
    row = gauge(center, minimum, accelerate, target=target)
    assert row["status"] == "fail" and row["reason"] == "insufficient_gap"
    assert row["gap_mm"] == pytest.approx(expected, abs=1e-12)
    assert gauge(center, expected - 2e-6, accelerate, target=target)["status"] == "pass"


@pytest.mark.parametrize("accelerate", [True, False])
@pytest.mark.parametrize(
    "gap,status",
    [(-1e-5, "fail"), (0.0, "unknown"), (0.5e-6, "unknown"), (1.5e-6, "pass")],
)
def test_contact_and_guard_are_preserved_even_when_center_distance_rounds_down(
    gap, status, accelerate
):
    y, z = 0.03, 0.05
    center = (math.sqrt((gap + R + S) ** 2 - y * y - z * z), y, z)
    row = gauge(center, 0.0, accelerate)
    assert row["status"] == status
    if gap < 0:
        assert row["interference_mm3"] > 0 and row["nearest_mm"] is None
    else:
        assert row["interference_mm3"] == 0
        assert row["gap_mm"] == pytest.approx(gap, abs=1e-10)


@pytest.mark.parametrize(
    "frame",
    [
        Frame(),
        Frame.axis_angle((1, 2, 3), 63),
        Frame.axis_angle((3, -1, 2), 123, (1e6, -2e6, 3e6)),
    ],
)
@pytest.mark.parametrize("keep", [None, "near"])
@pytest.mark.parametrize("kind", ["sphere", "hemisphere", "cylinder"])
def test_actual_world_witnesses_in_both_orders(frame, keep, kind):
    gauge_shape = posed(ball(R, keep), frame.compose(radial_frame(ORIGIN)))
    if kind == "cylinder":
        target = posed(design(CYLINDER), frame)
    else:
        target = posed(
            ball(S, "near" if kind == "hemisphere" else None),
            frame.compose(Frame((0, 0, 0), (0, 1, 0), (-1, 0, 0))),
        )
    d = math.hypot(*ORIGIN)
    for left, right, k in [(gauge_shape, target, 0), (target, gauge_shape, 1)]:
        result = measure(left, right)
        assert result["gap_mm"] == pytest.approx(GAP, abs=2e-9)
        assert result["interference_mm3"] == 0
        assert math.dist(*result["nearest_mm"]) == pytest.approx(GAP, abs=2e-9)
        for point, scale in [(result["nearest_mm"][k], d - R), (result["nearest_mm"][1 - k], S)]:
            expected = frame.point(tuple(x * scale / d for x in ORIGIN))
            assert point == pytest.approx(expected, abs=2e-7)


@pytest.mark.parametrize("stock", [ball(S), design(CYLINDER)])
@pytest.mark.parametrize("frame", [Frame(), Frame.axis_angle((3, -2, 1), 47, (9, 22, -3))])
def test_removed_radial_projection_cannot_reduce_the_actual_clearance(stock, frame):
    gauge_shape = posed(ball(R, "far"), frame.compose(radial_frame(ORIGIN)))
    target = posed(stock, frame)
    for left, right in [(gauge_shape, target), (target, gauge_shape)]:
        result = measure(left, right)
        assert result["gap_mm"] == pytest.approx(ORIGIN[0] - S, abs=1e-9)
        assert math.dist(*result["nearest_mm"]) == pytest.approx(ORIGIN[0] - S, abs=1e-9)


def test_nearer_arm_on_missing_side_cannot_mask_another_opposing_face():
    # The arm is 0.1 from the center but all of it is beyond the hemisphere's
    # flat back. The cylinder is closer to the retained spherical material.
    stock = design(
        CYLINDER,
        dict(id="bridge", op="box", origin=[0, 0.3, 1], size=[3, 0.2, 0.2]),
        dict(id="arm", op="box", origin=[2.226, 0.3, -0.1], size=[0.2, 0.2, 1.2]),
        dict(id="base", op="fuse", left="c", right="bridge"),
        dict(id="solid", op="fuse", left="base", right="arm"),
    )
    target = build(stock)._shape
    tool = posed(ball(R, "near"), radial_frame(ORIGIN))
    for left, right in [(tool, target), (target, tool)]:
        assert measure(left, right)["gap_mm"] == pytest.approx(GAP, abs=1e-12)


@pytest.mark.parametrize("center", [(2.126, 0.4, 0), (2.126, 1.8, 0), (2.126, 1.8, 2.1)])
def test_finite_opposing_plane_edge_and_corner_are_respected(center):
    block = design(dict(id="b", op="box", origin=[-S] * 3, size=[2 * S] * 3))
    nearest = [min(S, x) for x in center]
    gap = math.dist(center, nearest) - R
    row = gauge(center, gap + 2e-6, False, stock=block)
    assert row["status"] == "fail" and row["gap_mm"] == pytest.approx(gap, abs=1e-10)
    assert row["nearest_mm"][1] == pytest.approx(nearest, abs=1e-7)


def test_inner_spherical_wall_measures_the_near_side_of_the_cavity():
    shell = design(
        dict(id="outer", op="sphere", center=[0, 0, 0], radius=6),
        dict(id="inner", op="sphere", center=[0, 0, 0], radius=5),
        dict(id="shell", op="cut", left="outer", right="inner"),
    )
    center = (4.3, 0.4, 0)
    expected = 5 - math.hypot(*center) - R
    row = gauge(center, expected + 2e-6, False, stock=shell)
    assert row["status"] == "fail"
    assert row["gap_mm"] == pytest.approx(expected, abs=1e-10)
    assert math.hypot(*row["nearest_mm"][1]) == pytest.approx(5)


def test_unavailable_radial_measurement_fails_closed_and_skips_non_spherical_pairs(monkeypatch):
    from os_mech import _sphere_gap

    def unavailable(*args):
        raise RuntimeError("missing radial witness")

    monkeypatch.setattr(_sphere_gap, "BRepExtrema_DistShapeShape", unavailable)
    row = gauge(ORIGIN, 0.045, False)
    assert row["status"] == "unknown" and row["reason"] == "measurement_failed"
    cylinder = design(CYLINDER)
    a, b = build(cylinder)._shape, posed(cylinder, Frame((4, 0, 0)))
    assert measure(a, b)["gap_mm"] == pytest.approx(1)
