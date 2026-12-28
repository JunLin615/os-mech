import math

import pytest
from os_mech import Frame, ModelError, build

import os_mech_kit as kit


def pocket(box, radius):
    blank = box()
    blank["features"].append(
        {"id": "tool", "op": "box", "size": [24, 14, 9], "origin": [-12, -7, -8]}
    )
    if radius:
        blank["features"].append(
            {
                "id": "rounded",
                "op": "fillet",
                "source": "tool",
                "edges": [[x, y, -4] for x in (-12, 12) for y in (-7, 7)],
                "radius": radius,
            }
        )
    blank["features"].append(
        {"id": "mill", "op": "cut", "left": "stock", "right": "rounded" if radius else "tool"}
    )
    blank["result"] = "mill"
    return blank


def test_milling_section_radius_and_depth(box):
    limits = {"cutter_mm": 6, "flute_mm": 12, "probe_xy_mm": [0, 0], "section_z_mm": -2}
    data = kit.process_check(pocket(box, 3.5), "milling", limits)
    assert data["status"] == "pass"
    assert data["checks"][0]["margin_mm"] == pytest.approx(4)
    assert data["checks"][2]["margin_mm"] == pytest.approx(0.5)
    for radius in (0, 2):
        other = kit.process_check(pocket(box, radius), "milling", limits)
        assert other["status"] == "fail"
        assert other["policy_id"] == data["policy_id"]
    short = {**limits, "flute_mm": 7}
    assert kit.process_check(pocket(box, 3.5), "milling", short)["status"] == "fail"
    assert kit.process_check(box(), "milling", limits)["status"] == "fail"
    outside = {**limits, "probe_xy_mm": [60, 0]}
    assert kit.process_check(pocket(box, 3.5), "milling", outside)["status"] == "unknown"


def test_milling_probe_can_reach_floor_when_cutter_will_not_fit(box):
    limits = {"cutter_mm": 6, "flute_mm": 12, "probe_xy_mm": [11, 0], "section_z_mm": -2}
    report = kit.process_check(pocket(box, 3.5), "milling", limits)
    decisions = {r["kind"]: r["status"] for r in report["checks"]}
    assert decisions["section_radius"] == "pass"
    assert decisions["flute_length"] == "pass"
    assert decisions["section_entry"] == "fail"
    assert report["status"] == "fail"


def test_adjust_machine_axes_without_moving_the_candidate(box):
    limits = {"travel_mm": [40, 50, 12], "minimum_edge_mm": 2}
    start = kit.process_check(box(), "cnc", limits)
    assert start["status"] == "fail"
    rotation = Frame.axis_angle((0, 0, 1), 90)
    changed = kit.process_check(box(), "cnc", limits, frame=rotation)
    assert changed["status"] == "pass"
    assert changed["design_id"] == start["design_id"]
    assert changed["policy_id"] != start["policy_id"]
    assert changed["setup_design_id"] != start["design_id"]
    thin = kit.process_check(box(), "cnc", {"travel_mm": [50, 40, 12], "minimum_edge_mm": 13})
    assert thin["status"] == "fail"


def test_turning_stock_and_cross_hole():
    sleeve = {
        "schema": "os-mech/design/1",
        "units": "mm",
        "result": "sleeve",
        "features": [
            {"id": "sleeve", "op": "revolve", "profile": [[9, 0], [16, 0], [16, 24], [9, 24]]}
        ],
    }
    limits = {"stock_diameter_mm": 36, "stock_length_mm": 24}
    passing = kit.process_check(sleeve, "turning", limits)
    assert passing["status"] == "pass"
    assert passing["checks"][1]["radial_allowance_mm"] == 2
    assert build(sleeve).volume_mm3 == pytest.approx(13194.689145, abs=1e-6)
    small = kit.process_check(sleeve, "turning", {**limits, "stock_diameter_mm": 30})
    assert small["status"] == "fail"
    sleeve["features"].extend(
        [
            {
                "id": "drill",
                "op": "cylinder",
                "origin": [0, 0, 0],
                "radius": 1.5,
                "height": 40,
                "frame": Frame(origin=(-20, 0, 12), x=(0, 1, 0), z=(1, 0, 0)).to_dict(),
            },
            {"id": "cross", "op": "cut", "left": "sleeve", "right": "drill"},
        ]
    )
    sleeve["result"] = "cross"
    cross = kit.process_check(sleeve, "turning", limits)
    assert cross["checks"][0]["status"] == "pass"
    assert cross["checks"][1]["nonaxial"]
    assert cross["status"] == "fail"


def test_fdm_gap_wall_and_downward_face(box):
    limits = {"extrusion_mm": 0.45, "perimeters": 2, "overhang_deg": 45}
    assert kit.process_check(box((20, 14, 1)), "fdm", limits)["status"] == "pass"
    assert kit.process_check(box((20, 14, 0.8)), "fdm", limits)["status"] == "fail"
    pin = {
        "schema": "os-mech/design/1",
        "units": "mm",
        "result": "pin",
        "features": [
            {"id": "pin", "op": "cylinder", "origin": [0, 0, -15], "radius": 5, "height": 18}
        ],
    }
    for d, expected in ((10.6, "pass"), (10.3, "fail")):
        plate = kit.cut_hole(box(), "bore", {"kind": "drill", "diameter_mm": d, "depth_mm": 12})[
            "design"
        ]
        result = kit.process_check(plate, "fdm", {**limits, "mate": pin, "minimum_gap_mm": 0.30})
        assert result["checks"][-1]["gap_mm"] == pytest.approx(d / 2 - 5)
        assert result["status"] == expected
    overhang = 10 * math.tan(math.radians(50))
    wedge = {
        "schema": "os-mech/design/1",
        "units": "mm",
        "result": "wedge",
        "features": [
            {
                "id": "wedge",
                "op": "extrude",
                "profile": [[0, 0], [20, 0], [20 + overhang, 10], [0, 10]],
                "z": 0,
                "height": 20,
                "frame": Frame(x=(1, 0, 0), z=(0, -1, 0)).to_dict(),
            }
        ],
    }
    result = kit.process_check(wedge, "fdm", limits)
    assert result["checks"][1]["flagged"][0]["from_vertical_deg"] == pytest.approx(50)
    assert result["status"] == "fail"


def test_axial_sweeps_measure_fixtures_and_allowed_cut(box):
    setup = {
        "cutter_mm": 6,
        "depth_mm": 8,
        "flute_mm": 12,
        "holder_mm": 20,
        "holder_height_mm": 12,
        "travel_mm": 24,
    }
    reference = kit.machining_access(box(), **setup)
    assert reference["status"] == "pass"
    assert reference["removed_mm3"] == pytest.approx(8 * math.pi * 9)
    assert build(reference["flute_sweep"]).volume_mm3 == pytest.approx(36 * math.pi * 9)
    assert build(reference["holder_sweep"]).volume_mm3 == pytest.approx(36 * math.pi * 100)
    blocked = kit.machining_access(
        box(), **setup, fixtures={"middle": box((1, 1, 1), (-0.5, -0.5, 2))}
    )
    assert blocked["status"] == "fail"
    clear = kit.machining_access(box(), **setup, fixtures={"side": box((1, 1, 1), (11, 0, 2))})
    assert clear["status"] == "pass"
    target = kit.hole_tool("drill", 8, diameter_mm=5.5)["design"]
    miss = kit.machining_access(box(), **setup, allowed_removal=target)
    assert miss["status"] == "fail"
    assert miss["checks"][-1]["status"] == "fail"
    coincidence = {**setup, "flute_mm": 8}
    assert kit.machining_access(box(), **coincidence)["status"] == "unknown"
    assert kit.machining_access(box(), **{**setup, "flute_mm": 6})["status"] == "fail"
    with pytest.raises(ModelError):
        kit.machining_access(box(), **{**setup, "travel_mm": 7})


@pytest.mark.parametrize(
    ("process", "limits"),
    [
        ("cnc", {"travel_mm": [15, 30]}),
        ("fdm", {"extrusion_mm": 0.45, "perimeters": True, "overhang_deg": 45}),
        ("turning", {"stock_diameter_mm": 36, "stock_length_mm": 24, "typo": 5}),
        ("milling", {"cutter_mm": 6, "flute_mm": 12, "probe_xy_mm": [0, 0]}),
    ],
)
def test_incomplete_or_invalid_policy(process, limits, box):
    with pytest.raises(ModelError):
        kit.process_check(box(), process, limits)
