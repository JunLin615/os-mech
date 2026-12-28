"""Face selection, material extent and independently integrated modifier volumes."""

import math

import pytest
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN, TopAbs_OUT

from os_mech import KernelError, ModelError, _advanced, _kernel, _surfaces, advanced, build

BOX = {"id": "stock", "op": "box", "origin": [0, 0, 0], "size": [10, 15, 8]}
CYLINDER = {"id": "stock", "op": "cylinder", "origin": [0, 0, 0], "radius": 5, "height": 8}
WALL = {"type": "cylinder", "point": [0, 0, 0], "axis": [0, 0, 1], "side": "outer", "radius": 5}
BASE = {"type": "plane", "point": [0, 0, 0], "normal": [0, 0, 1]}
TOP = {**BASE, "point": [0, 0, 8]}
SIDES = [
    {**BASE, "point": [x, y, 0], "normal": [a, b, 0]}
    for x, y, a, b in ((0, 0, -1, 0), (10, 0, 1, 0), (0, 0, 0, -1), (0, 15, 0, 1))
]
DRAFT = {"op": "draft", "neutral": BASE, "angle_deg": 6, "faces": SIDES}
PATCH = {
    "op": "deform",
    "face": TOP,
    "center": [5, 7, 8],
    "x": [1, 0, 0],
    "size": [4, 6],
    "height": 2,
}
BORE = {**CYLINDER, "id": "bore", "origin": [5, 7, -1], "radius": 1.5, "height": 10}
DRILLED = {"id": "plate", "op": "cut", "left": "stock", "right": "bore"}


def _part(mod, *stock):
    stock = stock or (BOX,)
    feature = {"id": "result", "source": stock[-1]["id"], **mod}
    return build(
        {
            "schema": "os-mech/design/1",
            "units": "mm",
            "features": [*stock, feature],
            "result": "result",
        }
    )


def _inside(part, point):
    return BRepClass3d_SolidClassifier(part._shape, gp_Pnt(*point), 1e-7).State()


@pytest.mark.parametrize("angle", [-6, 6])
def test_four_sided_draft_and_single_taper_keep_neutral_section(angle):
    slope = math.tan(math.radians(angle))
    expected = 1200 - 25 * 8**2 * slope + 4 * 8**3 * slope**2 / 3
    part = _part({**DRAFT, "angle_deg": angle})
    assert part.volume_mm3 == pytest.approx(expected)
    x = 4 * slope
    assert _inside(part, [x + 0.01, 5, 4]) == TopAbs_IN
    assert _inside(part, [x - 0.01, 5, 4]) == TopAbs_OUT
    # Neutral plane through the middle preserves volume for a single side.
    one = _part(
        {**DRAFT, "angle_deg": angle, "neutral": {**BASE, "point": [0, 0, 4]}, "faces": [SIDES[0]]}
    )
    assert one.volume_mm3 == pytest.approx(1200)
    assert _inside(one, [0.01, 5, 4]) == TopAbs_IN
    assert _inside(one, [-0.01, 5, 4]) == TopAbs_OUT


def test_cylindrical_draft_accounts_for_inner_and_outer_wall_orientation():
    def frustum(r, dr):
        return math.pi * 8 * (r**2 + r * dr + dr**2 / 3)

    change = 8 * math.tan(math.radians(6))
    exterior = _part({**DRAFT, "faces": [WALL]}, CYLINDER)
    assert exterior.volume_mm3 == pytest.approx(frustum(5, -change))
    bore = {**WALL, "side": "inner", "radius": 1.5, "point": [5, 7, 0]}
    drilled = _part({**DRAFT, "faces": [bore]}, BOX, BORE, DRILLED)
    assert drilled.volume_mm3 == pytest.approx(1200 - frustum(1.5, change))


def test_draft_rejects_duplicates_unbound_selectors_and_axis_crossing():
    for faces in ([SIDES[0], SIDES[0]], [{**SIDES[0], "point": [1, 0, 0]}]):
        with pytest.raises(KernelError) as caught:
            _part({**DRAFT, "faces": faces})
        assert caught.value.feature == "result"
    with pytest.raises(KernelError):
        _part({**DRAFT, "faces": [WALL], "angle_deg": 60}, CYLINDER)
    with pytest.raises(ModelError):
        _part({**DRAFT, "faces": [TOP]})


def test_signed_offsets_intersection_and_rolling_ball_joins():
    inward = _part({"op": "offset", "distance": -1})
    assert inward.volume_mm3 == pytest.approx(8 * 13 * 6)
    assert inward.inspect()["bounds_mm"]["min"] == pytest.approx([1, 1, 1])
    outward = _part({"op": "offset", "distance": 1, "join": "intersection"})
    rounded = _part({"op": "offset", "distance": 1})
    assert outward.volume_mm3 == pytest.approx(12 * 17 * 10)
    area = 2 * (10 * 15 + 15 * 8 + 8 * 10)
    # Six face slabs, twelve quarter cylinders, eight octants.
    assert rounded.volume_mm3 == pytest.approx(
        1200 + area + math.pi * (10 + 15 + 8) + 4 * math.pi / 3
    )
    assert _inside(outward, [-0.8, -0.8, -0.8]) == TopAbs_IN
    assert _inside(rounded, [-0.8, -0.8, -0.8]) == TopAbs_OUT
    rod = _part({"op": "offset", "distance": -1}, CYLINDER)
    assert rod.volume_mm3 == pytest.approx(math.pi * 16 * 6)


def test_offsets_reject_tiny_distances_collapsed_stock_and_closed_bores():
    for distance in (1e-9, -4, -4.1):
        with pytest.raises(KernelError):
            _part({"op": "offset", "distance": distance})
    with pytest.raises(KernelError) as caught:
        _part({"op": "offset", "distance": 1.5}, BOX, BORE, DRILLED)
    assert caught.value.code == "invalid_offset"


@pytest.mark.parametrize("height", [-2, 2])
@pytest.mark.parametrize("z,sign", [(0, -1), (8, 1)])
def test_patch_integral_and_interior_height_are_signed_from_physical_normal(height, z, sign):
    face = {**BASE, "point": [0, 0, z], "normal": [0, 0, sign]}
    part = _part({**PATCH, "face": face, "height": height, "center": [5, 7, z]})
    assert part.volume_mm3 == pytest.approx(1200 + height * 24 * (8 / 15) ** 2)
    # Halfway from center to end the displacement is 9/16 of peak.
    for x, ratio in ((5, 1), (6, 9 / 16), (7, 0), (8, 0)):
        peak = z + sign * height * ratio
        assert _inside(part, [x, 7, peak - sign * 0.01]) == TopAbs_IN
        assert _inside(part, [x, 7, peak + sign * 0.01]) == TopAbs_OUT


def test_rotated_patch_and_breakthrough_guards():
    q = math.sqrt(0.5)
    part = _part({**PATCH, "x": [q, q, 0]})
    assert part.volume_mm3 == pytest.approx(1200 + 2 * 24 * (8 / 15) ** 2)
    for changes in ({"height": -8}, {"height": -9}, {"center": [5, 7, 7]}, {"size": [10, 6]}):
        with pytest.raises(KernelError):
            _part({**PATCH, **changes})
    # Center is on the plate, the patch footprint covers part of the bore.
    with pytest.raises(KernelError):
        _part({**PATCH, "center": [7, 7, 8]}, BOX, BORE, DRILLED)


def test_deformed_stock_offset_checks_bspline_focal_clearance():
    raised = {**PATCH, "id": "pad", "source": "stock"}
    expanded = _part({"op": "offset", "distance": 0.1}, BOX, raised)
    assert expanded.inspect()["bounds_mm"]["max"] == pytest.approx([10.1, 15.1, 10.1], abs=2e-7)
    with pytest.raises(KernelError) as caught:
        _part({"op": "offset", "distance": 0.4}, BOX, raised)
    assert caught.value.code == "invalid_offset"


def test_edit_and_failure_leave_their_shared_operand_unchanged():
    original = _kernel.build({"features": [BOX], "result": "stock"})
    before = _surfaces.describe(original)
    for edit in (DRAFT, {"op": "offset", "distance": 1}, PATCH, {**PATCH, "height": -12}):
        f = {"id": "edit", "source": "stock", **edit}
        resolved = advanced.resolve_feature(f, "feature", {}, {"stock"})
        try:
            _advanced.make({**f, **resolved}, {"stock": original})
        except KernelError as error:
            assert edit.get("height") == -12 and error.feature == "edit"
        assert _surfaces.describe(original) == before
