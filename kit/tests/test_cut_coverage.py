"""Counterexamples to center-line-only hole and single-section access checks."""

import math

import pytest
from os_mech import Frame, ModelError, build, material_intervals

import os_mech_kit as kit


def _blank(box, action, origin, size):
    stock = box((30, 30, 12), (-15, -15, -12))
    stock["features"].extend(
        [
            {"id": "local", "op": "box", "origin": origin, "size": size},
            {"id": "varied", "op": action, "left": "stock", "right": "local"},
        ]
    )
    stock["result"] = "varied"
    return stock


def _bore(stock, depth, end, floor, frame=None):
    hole = {"kind": "drill", "diameter_mm": 6, "depth_mm": depth, "frame": frame}
    return kit.cut_hole(stock, "b", hole, end=end, minimum_floor_mm=floor)


def _access(stock, depth=8, end="blind", floor=0, **options):
    return kit.machining_access(
        stock, 6, depth, 17, 20, 12, 24, end=end, minimum_floor_mm=floor, **options
    )


def _probe(design, x):
    result = material_intervals(build(design), [x, 0, 2], [x, 0, -16])
    assert result["status"] in ("ok", "empty")
    return [span["thickness_mm"] for span in result["intervals"]]


@pytest.mark.parametrize(
    ("action", "corner", "size", "depth", "end", "floor", "left"),
    [
        ("fuse", [1, -10, -14], [9, 20, 4], 12, "through", 0, 2),
        ("cut", [1, -10, -14], [9, 20, 6], 8, "blind", 1, 0),
        ("cut", [1, -10, -14], [9, 20, 6], 8, "blind", 0, 0),
        ("cut", [1, -10, -14], [9, 20, 5.5], 8, "blind", 1, 0.5),
        ("cut", [-10, -10, -8], [20, 20, 5], 3, "through", 0, 4),
    ],
)
def test_full_channel_or_floor_can_fail_at_correct_axis_depth(
    box, action, corner, size, depth, end, floor, left
):
    stock = _blank(box, action, corner, size)
    output = _bore(stock, depth, end, floor)
    wall = output["checks"][1]
    assert wall["axis_status"] == "pass"
    assert output["status"] == wall["status"] == "fail"
    assert _probe(output["design"], 2) == pytest.approx([left] if left else [])
    assert _access(stock, depth, end, floor)["status"] == "fail"
    if end == "through":
        gauge = next(c for c in wall["footprint"] if c["id"] == "full_passage")
        assert gauge["interference_mm3"] > 0
    else:
        guard = wall["footprint"][0]
        assert guard["instances"][0]["outside_mm3"] > 0


@pytest.mark.parametrize(
    ("action", "corner", "size", "depth"),
    [
        ("fuse", [1, -10, -14], [9, 20, 4], 14),
        ("cut", [-10, -10, -8], [20, 20, 5], 12),
    ],
)
def test_through_overtravel_can_remove_another_layer(box, action, corner, size, depth):
    stock = _blank(box, action, corner, size)
    output = _bore(stock, depth, "through", 0)
    assert output["status"] == "pass"
    assert _probe(output["design"], 2) == []
    assert _probe(output["design"], 0) == []
    volume = output["checks"][-1]
    assert volume["entry_layer_mm3"] < volume["actual_mm3"]
    assert volume["expected_mm3"] == pytest.approx(volume["actual_mm3"])
    assert _access(stock, depth, "through")["status"] == "pass"


@pytest.mark.parametrize(
    ("settings", "x", "rear_depth"),
    [
        ({"kind": "counterbore", "depth_mm": 10}, 4, 7),
        ({"kind": "countersink", "depth_mm": 10, "angle_deg": 90, "mouth_mm": 12.4}, 4, 2.5),
        ({"kind": "tap", "depth_mm": 9, "point_angle_deg": 118, "thread_depth_mm": 6}, 1, 10.5),
    ],
)
def test_required_floor_follows_point_and_recess_profiles(box, settings, x, rear_depth):
    blank = _blank(box, "cut", [x, -10, -14], [9, 20, 14 - rear_depth])
    hole = {**settings, "designation": "M6"}
    bad = kit.cut_hole(blank, "pilot", hole, end="blind", minimum_floor_mm=1)
    assert bad["checks"][1]["floor_mm"] >= 1
    assert bad["checks"][-1]["status"] == "pass"  # Volume alone cannot detect a thin floor.
    assert bad["status"] == "fail"
    good = kit.cut_hole(blank, "pilot", hole, end="blind", minimum_floor_mm=0.1)
    assert good["status"] == "pass"


def test_reoriented_footprint_and_exact_threshold(box):
    pose = Frame.axis_angle((0, 1, 0), 90, origin=(20, 10, 5))
    blank = _blank(box, "cut", [1, -10, -14], [9, 20, 6])
    blank["features"].append(
        {"id": "placed", "op": "transform", "source": "varied", "frame": pose.to_dict()}
    )
    blank["result"] = "placed"
    assert _bore(blank, 7, "blind", 1, pose)["status"] == "pass"
    assert _bore(blank, 7.1, "blind", 1, pose)["status"] == "fail"


def test_recipe_reserves_cut_and_cutter_as_a_pair(box):
    stock = box()
    # Deliberately take just the cutter name of the first candidate, then
    # just the operation name of the second. Both pairs must be skipped.
    for key in ("plunge.tool", "plunge.2"):
        stock["features"].append({**stock["features"][0], "id": key})
    first = _access(stock, frame=Frame(origin=(-7, 0, 0)))
    second = _access(first["design"], frame=Frame(origin=(7, 0, 0)))
    assert first["operation_id"] == "plunge.3"
    assert second["operation_id"] == "plunge.4"
    assert first["status"] == second["status"] == "pass"
    assert first["design_id"] == second["stock_id"]
    explicit = _access(second["design"], operation_id="port")
    assert explicit["operation_id"] == explicit["design"]["result"] == "port"
    with pytest.raises(ModelError) as exc:
        _access(second["design"], operation_id="plunge")
    assert exc.value.code == "duplicate_id"


def test_multiple_fasteners_in_one_plate(box):
    stock = box((30, 30, 12), (-15, -15, -12))
    first = kit.fastener_joint(stock, 12, frame=Frame(origin=(-7, 0, 0)))
    second = kit.fastener_joint(
        first["assembly"]["parts"]["plate"], 12, frame=Frame(origin=(7, 0, 0))
    )
    assert first["status"] == second["status"] == "pass"
    assert first["operation_id"] == "bolt_hole"
    assert second["operation_id"] == "bolt_hole.2"
    part = build(second["assembly"]["parts"]["plate"])
    assert part.volume_mm3 == pytest.approx((30 * 30 - 2 * math.pi * 3.3**2) * 12)
    assert second["hole_tool"]["defaults"]["diameter_mm"] == kit.catalog()["M6_seat"]["source"]
