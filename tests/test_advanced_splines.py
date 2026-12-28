"""Exercise actual B-spline/NURBS faces, rail interpolation and UV boundaries."""

import math

import pytest
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN, TopAbs_OUT

from os_mech import KernelError, ModelError, build

Q = math.sqrt(0.5)
ARC = {"degree": 2, "poles": [[10, 0], [10, 10], [0, 10]], "weights": [1, Q, 1]}
PATH = {**ARC, "poles": [[*p, 0] for p in ARC["poles"]]}
ROUND = {
    "u_degree": 2,
    "v_degree": 1,
    "poles": [[[x, y, 0], [x, y, 5]] for x, y in ARC["poles"]],
    "weights": [[1, 1], [Q, Q], [1, 1]],
}


def _part(op, **fields):
    feature = {"id": "result", "op": op, **fields}
    return build(
        {"schema": "os-mech/design/1", "units": "mm", "features": [feature], "result": "result"}
    )


def _state(part, *xyz):
    return BRepClass3d_SolidClassifier(part._shape, gp_Pnt(*xyz), 1e-7).State()


def test_nurbs_arc_and_linear_spline_chord_in_a_placed_solid():
    radial = {"degree": 1, "poles": [[0, 10], [0, 0]]}
    frame = {"origin": [1, 2, 3], "x": [1, 0, 0], "z": [0, -1, 0]}
    part = _part("spline_extrude", curves=[ARC, radial], z=0, height=3, frame=frame)
    assert part.volume_mm3 == pytest.approx(75 * math.pi, rel=2e-7)
    assert _state(part, 2, 1, 4) == TopAbs_IN
    assert _state(part, 9, 1, 11) == TopAbs_OUT
    assert part.inspect()["bounds_mm"]["max"] == pytest.approx([11, 2, 13], abs=2e-7)
    assert b"B_SPLINE_CURVE" in part.step_bytes()


def test_cubic_bezier_cap_and_nonuniform_polygon():
    # x=3t, y=6t(1-t), so chord and cubic enclose area 3.
    cubic = {"degree": 3, "poles": [[0, 0], [1, 2], [2, 2], [3, 0]]}
    assert _part("spline_extrude", curves=[cubic], z=1, height=2).volume_mm3 == pytest.approx(6)
    poly = {"degree": 1, "poles": [[0, 0], [1, 0], [1, 2], [0, 2]], "knots": [0, 0, 2, 6, 7, 7]}
    assert _part("spline_extrude", curves=[poly], z=-1, height=4).volume_mm3 == pytest.approx(8)


def test_self_crossing_inside_a_single_span_is_rejected():
    loop = {"degree": 3, "poles": [[0, 0], [3, 4], [-1, 4], [2, 0]]}
    with pytest.raises(KernelError) as caught:
        _part("spline_extrude", curves=[loop], z=0, height=1)
    assert caught.value.feature == "result"


def test_round_pipe_follows_a_quarter_circle_and_a_space_curve():
    quarter = _part("spline_sweep", path=PATH, radius=1)
    assert quarter.volume_mm3 == pytest.approx(5 * math.pi**2, rel=1e-7)
    assert _state(quarter, 10 * Q, 10 * Q, 0.9) == TopAbs_IN
    assert _state(quarter, 10 * Q, 10 * Q, 1.1) == TopAbs_OUT

    # Independent composite Simpson integral of a nonplanar cubic.
    def speed(t):
        return 3 * math.hypot(
            (1 - t) ** 2 - 2 * t * (1 - t) + 4 * t * t,
            (1 - t) ** 2 + 4 * t * (1 - t) - t * t,
            3 + 2 * t * t,
        )

    n = 1000
    length = (
        speed(0) + speed(1) + sum((4 if i % 2 else 2) * speed(i / n) for i in range(1, n))
    ) / (3 * n)
    path = {"degree": 3, "poles": [[1, 1, 1], [2, 2, 4], [1, 4, 7], [5, 3, 12]]}
    assert _part("spline_sweep", path=path, radius=0.25).volume_mm3 == pytest.approx(
        math.pi / 16 * length, rel=1e-7
    )


@pytest.mark.parametrize(
    ("path", "radius"),
    [
        (PATH, 10),
        (PATH, 10.1),
        ({"degree": 1, "poles": [[0, 0, 0], [1, 0, 0], [1, 1, 0]]}, 0.1),
        ({"degree": 2, "poles": [[0, 0, 0], [0, 0, 0], [0, 0, 1]]}, 0.1),
    ],
)
def test_kinks_cusps_and_focal_folds(path, radius):
    with pytest.raises(KernelError) as caught:
        _part("spline_sweep", path=path, radius=radius)
    assert caught.value.code == "invalid_path"


def test_small_radius_tube_rejects_an_interior_self_intersection():
    path = {"degree": 3, "poles": [[0, 0, 0], [3, 4, 0], [-1, 4, 0], [2, 0, 0]]}
    with pytest.raises(KernelError, match="returning tube"):
        _part("spline_sweep", path=path, radius=0.005)


def test_loft_volume_and_intermediate_points_on_all_four_rails():
    corners = [(-1, -1), (-1, 1), (1, 1), (1, -1)]
    rails = [
        {"degree": 2, "poles": [[x, y, 0], [1.5 * x, 2 * y, 5], [x, y, 10]]} for x, y in corners
    ]
    part = _part("guided_loft", rails=rails)
    # Scale factors (1+t(1-t)) and (1+2t(1-t)).
    assert part.volume_mm3 == pytest.approx(40 * (1 + 3 / 6 + 2 / 30))
    for x, y in corners:
        assert _state(part, 1.24 * x, 1.49 * y, 5) == TopAbs_IN
        assert _state(part, 1.26 * x, 1.49 * y, 5) == TopAbs_OUT
    rational = [
        {"degree": 2, "weights": [1, 2, 1], "poles": [[x, y, 0], [x + 2, y, 5], [x, y, 10]]}
        for x, y in corners
    ]
    part = _part("guided_loft", rails=rational)
    assert _state(part, 4 / 3 + 0.99, 0, 5) == TopAbs_IN
    assert _state(part, 4 / 3 + 1.01, 0, 5) == TopAbs_OUT
    assert part.volume_mm3 == pytest.approx(40, rel=1e-7)


def test_loft_rejects_a_crossing_between_ordered_end_polygons():
    rails = [
        {"degree": 1, "poles": [[x, y, 0], [-x, -y, 10]]}
        for x, y in ((-1, -1), (-1, 1), (1, 1), (1, -1))
    ]
    with pytest.raises(ModelError) as caught:
        _part("guided_loft", rails=rails)
    assert caught.value.code == "invalid_rails"


@pytest.mark.parametrize("distance", [1, -1])
def test_rational_quarter_cylinder_normal_offset_and_clockwise_trim(distance):
    part = _part("surface_thicken", surface=ROUND, thickness=distance)
    expected = 5 * math.pi / 4 * abs((10 + distance) ** 2 - 100)
    assert part.volume_mm3 == pytest.approx(expected, rel=1e-7)
    r = 10 + distance / 2
    assert _state(part, r * Q, r * Q, 2) == TopAbs_IN
    # u=.5 lies at 45 degrees, v=.5 halfway up this particular cylinder.
    trim = [[0, 0], [0, 0.5], [0.5, 0.5], [0.5, 0]]
    trimmed = _part("surface_thicken", surface=ROUND, thickness=distance, trim=trim)
    assert trimmed.volume_mm3 == pytest.approx(expected / 4, rel=1e-7)
    assert _state(trimmed, r * math.cos(0.4), r * math.sin(0.4), 1) == TopAbs_IN
    assert _state(trimmed, r * math.cos(0.4), r * math.sin(0.4), 3) == TopAbs_OUT


def test_nonrectangular_uv_trim_and_unsafe_offsets():
    plane = {
        "u_degree": 1,
        "v_degree": 1,
        "poles": [[[0, 0, 0], [0, 10, 0]], [[10, 0, 0], [10, 10, 0]]],
    }
    trim = [[0.1, 0.2], [0.7, 0.2], [0.9, 0.8], [0.1, 0.8]]
    part = _part("surface_thicken", surface=plane, thickness=2, trim=trim)
    assert part.volume_mm3 == pytest.approx(84)
    assert _state(part, 8, 3, 1) == TopAbs_OUT
    assert _state(part, 8, 7, 1) == TopAbs_IN
    with pytest.raises(KernelError):
        _part("surface_thicken", surface=ROUND, thickness=-10.1)
    with pytest.raises(KernelError):
        _part(
            "surface_thicken", surface=plane, thickness=1, trim=[trim[0], trim[2], trim[3], trim[1]]
        )


def test_narrow_interior_focal_fold_between_witness_points():
    # z=500*(u-.31)^2*4v(1-v), x=10u, y=10v. At (.31,.5), the normal
    # curvature in u is 10/mm. An offset of .2 crosses the .1 mm focal
    # distance even though an 8x8 sampling grid and OCCT can miss this.
    a, p = 500, 0.31
    controls = [(0, a * p * p), (5, a * (p * p - p)), (10, a * (1 - p) ** 2)]
    surface = {
        "u_degree": 2,
        "v_degree": 2,
        "poles": [[[x, 0, 0], [x, 5, 2 * z], [x, 10, 0]] for x, z in controls],
    }
    with pytest.raises(KernelError) as caught:
        _part("surface_thicken", surface=surface, thickness=0.2)
    assert caught.value.code == "invalid_offset"


def test_trimmed_annulus_and_rejected_hole_relations():
    plane = {
        "u_degree": 1,
        "v_degree": 1,
        "poles": [[[0, 0, 0], [0, 10, 0]], [[10, 0, 0], [10, 10, 0]]],
    }
    outer = {"center": [0.5, 0.5], "radius": 0.4}
    hole = {"center": [0.5, 0.5], "radius": 0.2}
    data = {"surface": plane, "thickness": 1}
    ring = _part("surface_thicken", **data, trim={"outer": outer, "holes": [hole]})
    assert ring.volume_mm3 == pytest.approx(12 * math.pi)
    assert _state(ring, 5, 5, 0.5) == TopAbs_OUT
    assert _state(ring, 8, 5, 0.5) == TopAbs_IN
    for bad in (
        {"center": [0.05, 0.05], "radius": 0.02},
        {"center": [0.8, 0.5], "radius": 0.15},
        {"center": [0.7, 0.5], "radius": 0.2},
    ):
        with pytest.raises(KernelError):
            _part("surface_thicken", **data, trim={"outer": outer, "holes": [bad]})
    with pytest.raises(ModelError):
        _part("surface_thicken", **data, trim={**outer, "radius": 0.6})


def _roof():
    support = {
        "u_degree": 2,
        "v_degree": 2,
        "poles": [
            [[i * 5, j * 5, 2 + (4 if i == j == 1 else 0)] for j in range(3)] for i in range(3)
        ],
    }
    corners = [[0, 0], [10, 0], [10, 10], [0, 10]]
    patches = [{"surface": support}, {"polygon": [[*p, 0] for p in corners]}]
    for i, p in enumerate(corners):
        q = corners[i - 1]
        patches.append({"polygon": [[*p, 0], [*p, 2], [*q, 2], [*q, 0]]})
    return patches


def test_sewn_spline_roof_preserves_patch_integral_and_edges():
    patches = _roof()
    # Integral of the middle quadratic basis over the unit interval is 1/3.
    roof = _part("sew", patches=patches)
    assert roof.volume_mm3 == pytest.approx(200 + 400 / 9)
    assert _state(roof, 5, 5, 2.99) == TopAbs_IN
    assert _state(roof, 5, 5, 3.01) == TopAbs_OUT
    floor = {
        "surface": {
            "u_degree": 1,
            "v_degree": 1,
            "poles": [[[-5, -5, 0], [-5, 15, 0]], [[15, -5, 0], [15, 15, 0]]],
        },
        "trim": [[0.25, 0.25], [0.75, 0.25], [0.75, 0.75], [0.25, 0.75]],
    }
    patches[1] = floor
    assert _part("sew", patches=patches).volume_mm3 == pytest.approx(roof.volume_mm3)


def test_sewing_rejects_gaps_repeated_faces_and_open_shells():
    patches = _roof()
    for incomplete in (patches[:-1], patches + patches[:1]):
        with pytest.raises(KernelError):
            _part("sew", patches=incomplete)
    patches[0]["surface"]["poles"][0][1][2] += 1e-3
    with pytest.raises(KernelError):
        _part("sew", patches=patches)
