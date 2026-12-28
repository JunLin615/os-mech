"""Analytic volumes, interior witnesses and rejected forming operations."""

import math
from copy import deepcopy

import pytest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Check
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN

from os_mech._forming import make
from os_mech._kernel import _solids, volume
from os_mech._surfaces import bounds, describe
from os_mech.errors import KernelError
from os_mech.profiles import resolve_feature, resolve_profile

PI = math.pi
AREA = 16 + 4 * PI


def _stadium(scale=1, dx=0, seam=0, reverse=False):
    def p(x, y):
        return [dx + scale * x, scale * y]

    a, b, c, d = p(-2, -2), p(2, -2), p(2, 2), p(-2, 2)
    edges = [(a, b), (b, p(4, 0), c), (c, d), (d, p(-4, 0), a)]
    edges = edges[seam:] + edges[:seam]
    if reverse:
        edges = [edge[::-1] for edge in reversed(edges)]
    return {
        "start": edges[0][0],
        "segments": [
            {"line": edge[1]} if len(edge) == 2 else {"arc": {"through": edge[1], "to": edge[2]}}
            for edge in edges
        ],
    }


def _bend(r=12, lead=16, start=(0, 0, 0), direction=(1, 0)):
    x, y, z = start
    z += lead
    u, v = direction
    # The through point deliberately differs from the midpoint of the arc.
    a = math.radians(23)
    d = r * (1 - math.cos(a))
    through = [x + u * d, y + v * d, z + r * math.sin(a)]
    end = [x + u * r, y + v * r, z + r]
    segments = [{"line": [x, y, z]}] if lead else []
    segments.append({"arc": {"through": through, "to": end}})
    return {"start": start, "segments": segments}


def _build(op, **fields):
    feature = {"id": "formed", "op": op, **fields}
    if op in ("loft", "sweep"):
        feature.update(resolve_feature(feature, "node", {}))
    else:
        feature["profile"] = resolve_profile(feature["profile"], "profile", {}, op == "revolve")
    original = deepcopy(feature)
    shape = make(feature)
    assert feature == original
    assert len(list(_solids(shape))) == 1
    assert BRepAlgoAPI_Check(shape, True, True).IsValid()
    return shape


def _volume(shape, expected):
    assert volume(shape) == pytest.approx(expected, rel=1e-7, abs=1e-6)


def test_mixed_profile_extrudes_analytic_cylinders():
    shape = _build("extrude", profile=_stadium(), z=-3, height=16)
    _volume(shape, 16 * AREA)
    faces = describe(shape)["faces"]
    curves = [f for f in faces if f["type"] == "cylinder"]
    assert len(curves) == 2
    assert all(f["radius"] == pytest.approx(2) for f in curves)
    assert bounds(shape)["min"] == pytest.approx([-4, -2, -3])


def test_major_arc_through_supplied_point_and_implicit_closing_chord():
    profile = {"start": [2, 0], "segments": [{"arc": {"through": [-2, 0], "to": [0, 2]}}]}
    shape = _build("extrude", profile=profile, z=0, height=4)
    _volume(shape, 4 * (3 * PI + 2))
    assert BRepClass3d_SolidClassifier(shape, gp_Pnt(-1.5, 0, 2), 1e-7).State() == TopAbs_IN


def test_multiple_arcs_revolve_to_a_torus_and_axis_chord_to_a_sphere():
    torus = {
        "start": [6, 0],
        "segments": [
            {"arc": {"through": [4, 2], "to": [2, 0]}},
            {"arc": {"through": [4, -2], "to": [6, 0]}},
        ],
    }
    _volume(_build("revolve", profile=torus), 2 * PI**2 * 4 * 2**2)
    sphere = {"start": [0, -2], "segments": [{"arc": {"through": [2, 0], "to": [0, 2]}}]}
    _volume(_build("revolve", profile=sphere), 4 * PI * 2**3 / 3)


def test_revolution_rejects_negative_radius_between_positive_arc_samples():
    profile = {"start": [3, 0], "segments": [{"arc": {"through": [1, 2], "to": [1, -2]}}]}
    with pytest.raises(KernelError, match="crosses the axis") as caught:
        _build("revolve", profile=profile)
    assert (caught.value.code, caught.value.feature) == ("invalid_profile", "formed")


def test_self_intersection_and_collapsed_edge_are_not_dropped():
    crossed = {
        "start": [0, 0],
        "segments": [
            {"line": [3, 3]},
            {"line": [0, 3]},
            {"line": [3, 0]},
            {"arc": {"through": [1.5, -1], "to": [0, 0]}},
        ],
    }
    tiny = _stadium()
    tiny["segments"].insert(1, {"line": [2 + 1e-9, -2]})
    for profile in (crossed, tiny):
        with pytest.raises(KernelError) as caught:
            _build("extrude", profile=profile, z=0, height=8)
        assert (caught.value.code, caught.value.feature) == ("invalid_profile", "formed")


@pytest.mark.parametrize(
    ("seam", "reverse", "dx"),
    [(0, False, 0), (1, False, 0), (2, False, 0), (0, True, 0), (3, True, 5)],
)
def test_loft_aligns_seams_and_winding_across_sections(seam, reverse, dx):
    sections = [
        {"z": 0, "profile": _stadium()},
        {"z": 16, "profile": _stadium(2, dx=dx, seam=seam, reverse=reverse)},
    ]
    shape = _build("loft", sections=sections, ruled=True)
    _volume(shape, AREA * 16 * (1 + 2 + 4) / 3)
    witness = gp_Pnt(5.8 + dx / 2, 0, 8)
    assert BRepClass3d_SolidClassifier(shape, witness, 1e-7).State() == TopAbs_IN


def test_ruled_and_smooth_sections_use_distinct_interpolation():
    sections = [
        {"z": 0, "profile": _stadium()},
        {"z": 8, "profile": _stadium(2)},
        {"z": 16, "profile": _stadium()},
    ]
    _volume(_build("loft", sections=sections, ruled=True), AREA * 16 * 7 / 3)
    # The symmetric three-section smooth scale is 1 + 4t(1-t) for t in [0,1].
    _volume(_build("loft", sections=sections, ruled=False), AREA * 16 * 43 / 15)


def test_polygon_loft_and_near_coincident_sections():
    rectangle = [[0, 0], [4, 0], [4, 2], [0, 2]]
    sections = [{"z": 0, "profile": rectangle}, {"z": 5, "profile": rectangle}]
    _volume(_build("loft", sections=sections, ruled=True), 40)
    sections[1]["z"] = 1e-9
    with pytest.raises(KernelError) as caught:
        _build("loft", sections=sections, ruled=True)
    assert caught.value.code == "invalid_loft"


def test_sweep_straight_and_tangent_chains_with_multiple_bend_planes():
    path = {"start": [0, 0, 0], "segments": [{"line": [0, 0, 16]}]}
    _volume(_build("sweep", profile=_stadium(), path=path), 16 * AREA)
    path = _bend()
    _volume(_build("sweep", profile=_stadium(), path=path), (16 + 6 * PI) * AREA)
    q = 8 / math.sqrt(2)
    path["segments"].extend(
        [{"line": [22, 0, 28]}, {"arc": {"through": [22 + q, 8 - q, 28], "to": [30, 8, 28]}}]
    )
    _volume(_build("sweep", profile=_stadium(), path=path), (26 + 10 * PI) * AREA)


def test_sweep_profile_is_local_to_the_start_and_keeps_its_offset():
    path = _bend(lead=0, start=(11, -8, 3))
    shape = _build("sweep", profile=_stadium(dx=2, reverse=True), path=path)
    _volume(shape, 5 * PI * AREA)
    assert bounds(shape)["min"] == pytest.approx([9, -10, 3], abs=1e-6)
    assert bounds(shape)["max"] == pytest.approx([23, -6, 17], abs=1e-6)


def test_polygon_swept_around_a_major_arc_and_a_self_crossing_extension():
    profile = [[-1, -1], [1, -1], [1, 1], [-1, 1]]
    path = {
        "start": [0, 0, 0],
        "segments": [
            {"line": [0, 0, 16]},
            {"arc": {"through": [24, 0, 16], "to": [12, 0, 4]}},
        ],
    }
    _volume(_build("sweep", profile=profile, path=path), 4 * (16 + 18 * PI))
    path["segments"].append({"line": [-12, 0, 4]})
    with pytest.raises(KernelError) as caught:
        _build("sweep", profile=profile, path=path)
    assert caught.value.code == "invalid_path"


def test_sweep_oblique_bend_uses_actual_curve_support():
    diagonal = (1 / math.sqrt(2),) * 2
    # Reach is 2 + sqrt(2). A box around this profile would reach 3 sqrt(2).
    path = _bend(3.5, lead=0, direction=diagonal)
    _volume(_build("sweep", profile=_stadium(), path=path), 3.5 * PI / 2 * AREA)
    with pytest.raises(KernelError, match="bend axis"):
        _build("sweep", profile=_stadium(), path=_bend(3.4, lead=0, direction=diagonal))


def test_sweep_rejects_touches_and_local_folding_but_allows_positive_bend_radius():
    for r in (3, 4):
        with pytest.raises(KernelError, match="bend axis") as caught:
            _build("sweep", profile=_stadium(), path=_bend(r))
        assert (caught.value.code, caught.value.feature) == ("invalid_path", "formed")
    _volume(_build("sweep", profile=_stadium(), path=_bend(4.01)), (16 + 4.01 * PI / 2) * AREA)


@pytest.mark.parametrize(
    "segments",
    [
        [{"line": [1, 0, 1]}],
        [{"line": [0, 0, -2]}],
        [{"line": [0, 0, 4]}, {"line": [4, 0, 4]}],
        [{"line": [0, 0, 4]}, {"line": [0, 0, 2]}],
        [{"arc": {"through": [1, 1, 0], "to": [2, 0, 0]}}],
    ],
)
def test_sweep_rejects_tilt_kinks_and_reversals(segments):
    path = {"start": [0, 0, 0], "segments": segments}
    with pytest.raises(KernelError) as caught:
        _build("sweep", profile=_stadium(), path=path)
    assert caught.value.code == "invalid_path"
