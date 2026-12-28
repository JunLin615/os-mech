"""Independent volume, material and failure checks for shells and edge finishes."""

import math
from copy import deepcopy

import pytest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Check
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN, TopAbs_OUT, TopAbs_SOLID

from os_mech import KernelError, ModelError, _finishing, _kernel, _placement, _surfaces, finishing
from os_mech.frames import Frame

TOP = {"type": "plane", "point": [20, 14, 16], "normal": [0, 0, 1]}
BOTTOM = {"type": "plane", "point": [0, 0, 0], "normal": [0, 0, -1]}
VERTICAL = [[x, y, 8] for x in (0, 40) for y in (0, 28)]
BOX = {"op": "box", "id": "outer", "origin": [0, 0, 0], "size": [40, 28, 16]}


def _build(*features):
    return _kernel.build({"features": features, "result": features[-1]["id"]})


def _finish(source, op, **fields):
    feature = {"id": "finish", "op": op, "source": "outer", **fields}
    resolved = finishing.resolve_feature(feature, "features[1]", {})
    result = _finishing.make({**feature, **resolved}, source)
    assert result.ShapeType() == TopAbs_SOLID
    assert BRepAlgoAPI_Check(result, True, True).IsValid()
    return result


def _shell(source, thickness, *openings):
    return _finish(source, "shell", thickness=thickness, openings=openings or [TOP])


def _round(source):
    return _finish(source, "fillet", radius=4, edges=VERTICAL)


def _state(shape, x, y, z):
    return BRepClass3d_SolidClassifier(shape, gp_Pnt(x, y, z), 1e-7).State()


def _wall_volume(t, radius):
    outer = 40 * 28 - (4 - math.pi) * radius**2
    inner = (40 - 2 * t) * (28 - 2 * t) - (4 - math.pi) * max(0, radius - t) ** 2
    return outer * 16 - inner * (16 - t)


def test_resolved_landmarks_are_detached_and_parameterized():
    feature = {
        "id": "open",
        "op": "shell",
        "source": "box",
        "frame": "pose",
        "openings": [{**TOP, "point": [20, 14, "$height"]}],
        "thickness": "$wall",
    }
    saved = deepcopy(feature)
    fields = finishing.resolve_feature(feature, "step", {"height": 16, "wall": 3})
    assert fields == {"openings": [TOP], "thickness": 3}
    fields["openings"][0]["normal"][2] = -1
    assert feature == saved
    edge = {"op": "chamfer", "edges": [(0, "$y", 8)], "distance": "$d"}
    assert finishing.resolve_feature(edge, "step", {"y": 28, "d": 2}) == {
        "edges": [[0, 28, 8]],
        "distance": 2,
    }


@pytest.mark.parametrize(
    ("feature", "field"),
    [
        ({"op": "chamfer", "distance": 0, "edges": VERTICAL}, "distance"),
        ({"op": "fillet", "radius": True, "edges": VERTICAL}, "radius"),
        ({"op": "fillet", "radius": 1, "edges": []}, "edges"),
        ({"op": "fillet", "radius": 1, "edges": [[0, 1]]}, "edges[0]"),
        ({"op": "fillet", "radius": 1, "edges": [[1, math.inf, 2]]}, "edges[0][1]"),
        ({"op": "shell", "thickness": -1, "openings": [TOP]}, "thickness"),
        ({"op": "shell", "thickness": 2, "openings": []}, "openings"),
        ({"op": "shell", "thickness": 1, "openings": [{**TOP, "extra": 1}]}, "openings[0].extra"),
        (
            {
                "op": "shell",
                "thickness": 2,
                "openings": [
                    {
                        "type": "cylinder",
                        "point": [0, 0, 1],
                        "axis": [0, 0, 1],
                        "radius": 2,
                        "side": "outer",
                    }
                ],
            },
            "openings[0].type",
        ),
    ],
)
def test_invalid_fields(feature, field):
    with pytest.raises(ModelError) as caught:
        finishing.resolve_feature(feature, "features[2]", {})
    assert caught.value.path == f"features[2].{field}"


@pytest.mark.parametrize("t", [2, 3, 3.9])
def test_rounded_case_has_the_expected_floor_walls_and_actual_open_top(t):
    stock = _round(_build(BOX))
    result = _shell(stock, t)
    assert _kernel.volume(result) == pytest.approx(_wall_volume(t, 4), abs=1e-6)
    assert _state(result, 20, 14, 15.9) == TopAbs_OUT
    assert _state(result, 20, 14, t - 0.01) == TopAbs_IN
    assert _state(result, 20, 14, t + 0.01) == TopAbs_OUT
    assert _state(result, t - 0.01, 14, 8) == TopAbs_IN
    assert _state(result, t + 0.01, 14, 8) == TopAbs_OUT
    inner = {
        "type": "cylinder",
        "side": "inner",
        "point": [4, 4, 0],
        "axis": [0, 0, 1],
        "radius": 4 - t,
    }
    assert len(_surfaces.select(result, inner)) == 1


def test_collapsed_round_fails_and_original_and_last_good_survive():
    stock = _round(_build(BOX))
    original = _surfaces.describe(stock)
    good = _shell(stock, 2)
    before = _surfaces.describe(good)
    with pytest.raises(KernelError) as caught:
        _shell(stock, 4)
    assert (caught.value.code, caught.value.feature) == ("shell_thickness", "finish")
    assert _surfaces.describe(stock) == original
    assert _surfaces.describe(good) == before
    assert _kernel.volume(_shell(stock, 2)) == pytest.approx(_kernel.volume(good))


@pytest.mark.parametrize("thickness", [1e-8, 14, 14.01, 15, 21])
def test_solid_or_collapsed_box_is_never_a_successful_shell(thickness):
    stock = _build(BOX)
    with pytest.raises(KernelError) as caught:
        _shell(stock, thickness)
    assert caught.value.feature == "finish"
    assert _kernel.volume(stock) == pytest.approx(40 * 28 * 16)


def test_equal_volumes_keep_distinct_openings_and_support_a_through_shell():
    stock = _build(BOX)
    top, bottom = _shell(stock, 2), _shell(stock, 2, BOTTOM)
    assert _kernel.volume(top) == pytest.approx(_wall_volume(2, 0))
    assert _kernel.volume(bottom) == pytest.approx(_kernel.volume(top))
    assert _state(top, 20, 14, 0.5) == _state(bottom, 20, 14, 15.5) == TopAbs_IN
    assert _state(top, 20, 14, 15.5) == _state(bottom, 20, 14, 0.5) == TopAbs_OUT
    through = _shell(stock, 2, TOP, BOTTOM)
    assert _kernel.volume(through) == pytest.approx((40 * 28 - 36 * 24) * 16)
    assert _state(through, 20, 14, 0.5) == TopAbs_OUT
    assert _state(through, 1, 14, 8) == TopAbs_IN


def test_detect_wrong_face_or_unrequested_extension_even_when_builder_claims_success(monkeypatch):
    stock = _build(BOX)
    wrong = _shell(stock, 2, BOTTOM)
    thick = _shell(stock, 3)
    extra = _build({**BOX, "origin": [-1, 0, 0], "size": [30, 28, 16]})
    for shape, code in [
        (stock, "shell_no_removal"),
        (wrong, "shell_opening"),
        (thick, "shell_thickness"),
        (extra, "shell_extension"),
    ]:
        monkeypatch.setattr(_finishing, "_result", lambda *args, value=shape: value)
        with pytest.raises(KernelError) as caught:
            _shell(stock, 2)
        assert caught.value.code == code


def test_rotated_stock_opens_the_selected_world_plane():
    rotated = _placement.place(_build(BOX), Frame.axis_angle((1, 0, 0), 90).to_dict())
    side = {"type": "plane", "point": [0, -16, 0], "normal": [0, -1, 0]}
    result = _shell(rotated, 2, side)
    assert _kernel.volume(result) == pytest.approx(_wall_volume(2, 0))
    assert _state(result, 20, -15, 14) == TopAbs_OUT
    assert _state(result, 20, -1, 14) == TopAbs_IN


def test_asymmetric_clipped_corner_and_concave_stock():
    t = 2
    clipped = [[0, 0], [40, 0], [40, 15], [27, 28], [0, 28]]
    concave = [[0, 0], [40, 0], [40, 12], [23, 12], [23, 28], [0, 28]]
    cut_leg = 13 - (2 - math.sqrt(2)) * t
    for profile, outer, inner in [
        (clipped, 40 * 28 - 13**2 / 2, 36 * 24 - cut_leg**2 / 2),
        (concave, 40 * 12 + 23 * 16, 36 * 8 + 19 * 16 + (1 - math.pi / 4) * t**2),
    ]:
        stock = _build({"id": "outer", "op": "extrude", "profile": profile, "z": 0, "height": 16})
        shell = _shell(stock, t)
        assert _kernel.volume(shell) == pytest.approx(outer * 16 - inner * 14, abs=1e-6)
        assert _state(shell, 8, 8, 1) == TopAbs_IN
        assert _state(shell, 8, 8, 15) == TopAbs_OUT


def test_unmatched_repeated_and_split_opening():
    slot = {**BOX, "id": "slot", "origin": [19, -1, 14], "size": [2, 30, 4]}
    split = _build(BOX, slot, {"id": "split", "op": "cut", "left": "outer", "right": "slot"})
    for stock, openings, code in [
        (_build(BOX), [TOP, {**TOP, "point": [10, 10, 16]}], "duplicate_opening"),
        (_build(BOX), [{**TOP, "point": [10, 10, 1]}], "opening_not_found"),
        (split, [TOP], "ambiguous_opening"),
    ]:
        with pytest.raises(KernelError) as caught:
            _shell(stock, 2, *openings)
        assert caught.value.code == code


@pytest.mark.parametrize(("op", "key"), [("fillet", "radius"), ("chamfer", "distance")])
def test_physical_edge_selection_and_recovery(op, key):
    stock = _build(BOX)
    before = _surfaces.describe(stock)
    with pytest.raises(KernelError) as caught:
        _finish(stock, op, edges=VERTICAL, **{key: 16})
    assert caught.value.feature == "finish"
    assert _surfaces.describe(stock) == before
    lost_area = (4 - math.pi) * 4**2 if op == "fillet" else 4 * 4**2 / 2
    for points in (VERTICAL, VERTICAL[::-1]):
        result = _finish(stock, op, edges=points, **{key: 4})
        assert _kernel.volume(result) == pytest.approx((40 * 28 - lost_area) * 16, abs=1e-6)
        assert _state(result, 0.1, 0.1, 8) == TopAbs_OUT
    assert _surfaces.describe(stock) == before


def test_ambiguous_missing_duplicate_and_tangent_edges():
    stock = _build(BOX)
    for source, points, code in [
        (stock, [[0, 0, 0]], "ambiguous_edge"),
        (stock, [[1e-5, 0, 8]], "edge_not_found"),
        (stock, [[0, 0, 8], [0, 0, 1]], "duplicate_edge"),
        (_round(stock), [[20, 0, 16]], "implicit_contour"),
    ]:
        with pytest.raises(KernelError) as caught:
            _finish(source, "chamfer", edges=points, distance=1)
        assert caught.value.code == code
    chamfered = _finish(stock, "chamfer", edges=[[1e-8, 0, 8]], distance=1)
    assert _kernel.volume(chamfered) == pytest.approx(40 * 28 * 16 - 8)


def test_circular_edge_and_cylindrical_shell():
    stock = _build({"id": "rod", "op": "cylinder", "origin": [0, 0, 0], "radius": 10, "height": 16})
    cap = _finish(stock, "chamfer", edges=[[0, 10, 16]], distance=2)
    assert _kernel.volume(cap) == pytest.approx(math.pi * (100 * 14 + 2 * (100 + 80 + 64) / 3))
    assert _kernel.volume(_shell(stock, 2)) == pytest.approx(math.pi * (100 * 16 - 64 * 14))


def test_all_eight_edges_of_an_explicit_tangent_contour():
    stock = _round(_build(BOX))
    d = 4 / math.sqrt(2)
    lines = [[20, 0, 16], [40, 14, 16], [20, 28, 16], [0, 14, 16]]
    arcs = [[x, y, 16] for x in (4 - d, 36 + d) for y in (4 - d, 24 + d)]
    result = _finish(stock, "chamfer", edges=lines + arcs, distance=1)
    # Integrate the loss of cross-sectional area P*u - pi*u^2 from u=0 to u=1.
    perimeter = 2 * (32 + 20) + 8 * math.pi
    lost = _kernel.volume(stock) - _kernel.volume(result)
    assert lost == pytest.approx(perimeter / 2 - math.pi / 3, abs=1e-6)
