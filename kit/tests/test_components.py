import math
from copy import deepcopy
from runpy import run_path

import pytest

import os_mech_kit as kit
from os_mech import Frame, ModelError, audit, build, loads


def test_verified_plate_with_point_and_flat_seats(examples):
    report = run_path(str(examples / "plate.py"))["report"]()
    expected = [410.543328, 186.546146, 805.881347, 523.272050]
    assert [h["removed_mm3"] for h in report["holes"]] == pytest.approx(expected, abs=1e-6)
    assert report["mass"]["volume_mm3"] == pytest.approx(17657.757129, abs=1e-6)
    assert report["mass"]["mass_g"] == pytest.approx(47.675944, abs=1e-6)
    assert report["drawing"]["status"] == "pass"
    assert report["drawing"]["design_id"] == report["mass"]["design_id"]
    assert build(report["design"]).step_bytes().startswith(b"ISO-10303-21")


@pytest.mark.parametrize(
    ("kind", "settings"),
    [
        ("drill", {"diameter_mm": 4, "point_angle_deg": 118}),
        ("tap", {"designation": "1/4-20", "thread_depth_mm": 7}),
        ("clearance", {"designation": "M3", "diameter_mm": 3.4}),
        ("counterbore", {"designation": "M6"}),
        ("countersink", {"designation": "M6", "mouth_mm": 12.4, "angle_deg": 90}),
    ],
)
def test_cutter_volume_and_signature(kind, settings):
    tool = kit.hole_tool(kind, 12, **settings)
    assert build(tool["design"]).volume_mm3 == pytest.approx(tool["volume_mm3"], rel=1e-10)
    if kind == "tap":
        assert tool["model"] == "pilot_only" and tool["thread"]["sex"] == "internal"
    if kind == "countersink":
        assert tool["recess_mm"] == pytest.approx(2.9)
        assert (tool["mouth_mm"] - kit.hardware("M6-flat")["spec"]["head_mm"]) / 2 == pytest.approx(
            0.2
        )


@pytest.mark.parametrize(
    ("kind", "settings"),
    [
        ("drill", {"diameter_mm": 4, "point_angle_deg": 180}),
        ("drill", {"diameter_mm": 4, "designation": "M6"}),
        ("tap", {"designation": "M6", "thread_depth_mm": 13}),
        ("tap", {"designation": "M6", "thread_depth_mm": 6, "diameter_mm": 6}),
        ("clearance", {"designation": "M6", "diameter_mm": 6}),
        ("counterbore", {"designation": "M6", "recess_mm": 12}),
        ("counterbore", {"designation": "M6", "mouth_mm": 6}),
        ("countersink", {"designation": "M6", "mouth_mm": 12.4, "angle_deg": 90, "recess_mm": 3}),
    ],
)
def test_incompatible_dimensions(kind, settings):
    with pytest.raises(ModelError):
        kit.hole_tool(kind, 12, **settings)


def test_witnesses_around_the_cut(box):
    stock = box()
    original = deepcopy(stock)
    tap = {
        "kind": "tap",
        "designation": "M6",
        "depth_mm": 9,
        "thread_depth_mm": 6,
        "point_angle_deg": 118,
    }
    blind = kit.cut_hole(stock, "pilot", tap, end="blind", minimum_floor_mm=1)
    assert blind["status"] == "pass"
    assert blind["checks"][1]["floor_mm"] == pytest.approx(1.497848, abs=1e-6)
    assert kit.cut_hole(stock, "pilot", tap, end="blind", minimum_floor_mm=2)["status"] == "fail"
    assert kit.cut_hole(stock, "pilot", {**tap, "depth_mm": 11}, end="blind")["status"] == "fail"
    assert kit.cut_hole(stock, "pilot", tap)["status"] == "fail"
    assert kit.cut_hole(stock, "pilot", {**tap, "depth_mm": 14})["status"] == "pass"
    for x in (23, 30):
        off = {**tap, "frame": Frame(origin=(x, 0, 0)).to_dict()}
        assert kit.cut_hole(stock, "pilot", off, end="blind")["status"] == "fail"
    assert stock == original


def test_horizontal_cut_builds_and_checks_entry_in_world_space(box):
    frame = Frame(origin=(24, 0, -6), x=(0, 1, 0), z=(1, 0, 0))
    tool = {"kind": "drill", "diameter_mm": 6, "depth_mm": 48, "frame": frame.to_dict()}
    result = kit.cut_hole(box(), "cross", tool)
    assert result["status"] == "pass"
    assert result["removed_mm3"] == pytest.approx(math.pi * 9 * 48)
    tool["frame"]["origin"][0] = 23
    assert kit.cut_hole(box(), "cross", tool)["status"] == "fail"


def test_catalog_hardware_and_sharp_nut():
    for key in kit.catalog()["hardware"]:
        assert build(kit.hardware(key)["design"]).volume_mm3 > 0
    cap = build(kit.hardware("M6-cap")["design"]).inspect()["bounds_mm"]
    assert cap["max"][2] - cap["min"][2] == pytest.approx(26)
    assert kit.hardware("M6-nut")["across_corners_mm"] == pytest.approx(20 / math.sqrt(3))
    washer = build(kit.hardware("M6-washer")["design"])
    assert washer.volume_mm3 == pytest.approx(math.pi * (12**2 - 6.4**2) * 1.6 / 4)
    assert build(kit.hardware("608")["design"]).volume_mm3 == pytest.approx(
        math.pi * (11**2 - 4**2) * 7
    )
    fixture = {
        "name": "custom bearing",
        "source": "mock stock",
        "kind": "bearing",
        "outer_mm": 15,
        "bore_mm": 5,
        "height_mm": 4,
    }
    assert kit.hardware(fixture)["revision"] is None
    for bad in [{"outer_mm": 4}, {"height_mm": False}, {"unused": 2}]:
        with pytest.raises(ModelError):
            kit.hardware({**fixture, **bad})


def test_real_wire_and_spring_bounds():
    data = kit.hardware("LCM095G-03-S", installed_mm=17, detail="wire")
    assert data["compression_mm"] == 2
    assert data["linear_force_n"] == pytest.approx(3.748)
    assert data["distance_to_solid_mm"] == pytest.approx(12.45)
    solid = build(data["design"])
    section = math.pi * (0.94 / 2) ** 2
    length = 4.66 * math.hypot(math.pi * (11.99 - 0.94), data["pitch_mm"])
    assert solid.volume_mm3 == pytest.approx(section * length)
    bounds = solid.inspect()["bounds_mm"]
    assert bounds["min"][2] == pytest.approx(0, abs=2e-6)
    assert bounds["max"][2] == pytest.approx(17, abs=2e-6)
    for bad in (4, 20):
        with pytest.raises(ModelError):
            kit.hardware("LCM095G-03-S", installed_mm=bad)
    with pytest.raises(ModelError, match="intersect"):
        kit.hardware("LCM095G-03-S", installed_mm=4.6, detail="wire")


@pytest.mark.parametrize(
    ("nominal", "h", "depth", "options"),
    [
        ("M6", 4, 0.5, {}),
        ("C", 2, 0.4, {"hand": "left"}),
        ("SM1", 2, 0.25, {"sex": "internal", "outer_mm": 31}),
        (
            "M6",
            4,
            0.5,
            {
                "flanks": {"root_width_mm": 0.25, "mouth_width_mm": 0.65},
                "sex": "internal",
                "outer_mm": 10,
            },
        ),
    ],
)
def test_helical_geometry_and_removed_volume(nominal, h, depth, options):
    result = kit.thread_solid(nominal, h, depth, **options)
    assert result["design"]["features"][1]["op"] == "thread"
    assert result["removed_mm3"] == pytest.approx(result["expected_removed_mm3"], rel=2e-6)
    if not options:
        assert result["removed_mm3"] == pytest.approx(
            math.pi * (3**2 - 2.5**2) * 0.5 * 3.1, rel=2e-6
        )
    if "flanks" in options:
        assert result["profile"] == "trapezoid"
        # The first radial moment by Simpson integration through the true stock.
        expected = math.tau * (4 - 1.05) * 0.5 / 6 * (3 * 0.25 + 4 * 2.75 * 0.45 + 2.5 * 0.65)
        assert result["removed_mm3"] == pytest.approx(expected, rel=2e-6)


@pytest.mark.parametrize(
    "settings",
    [
        {"outer_mm": 4},
        {"sex": "internal", "outer_mm": 6},
        {"flanks": {"root_width_mm": 0.4, "mouth_width_mm": 0.2}},
        {"flanks": {"root_width_mm": 0.25, "mouth_width_mm": 0.99}},
    ],
)
def test_no_invalid_thread_samples(settings):
    with pytest.raises(ModelError):
        kit.thread_solid("M6", 4, 0.5, **settings)


def test_joint_geometry_replays_and_driver_has_an_intermediate_obstacle(examples, box):
    request = loads((examples / "joint.json").read_text(encoding="utf-8"))
    result = kit.run(request)
    assert result["status"] == "pass"
    assert audit(result["assembly"], result["policy"])["status"] == "pass"
    assert next(x for x in result["checks"] if x["kind"] == "protrusion")[
        "actual_mm"
    ] == pytest.approx(1.2)
    # Installed holder ends at 41.1, staged holder begins at 51.1.
    driver = {"travel_mm": 30}
    barrier = box((3, 3, 1), (6, 0, 46))
    blocked = kit.fastener_joint(box(), 12, driver=driver, obstacles={"guard": barrier})
    checks = blocked["audit"]["checks"]
    assert next(x for x in checks if x["kind"] == "static_pairs")["status"] == "pass"
    tool = next(x for x in checks if x["kind"] == "tool_access")
    assert next(x for x in tool["pairs"] if x["instance"] == "guard")["status"] == "fail"
    assert blocked["status"] == "fail"


def test_nut_socket_bottom_hits_projecting_screw(examples):
    request = loads((examples / "joint.json").read_text(encoding="utf-8"))
    request["args"]["nut_socket"]["cavity_depth_mm"] = 5
    blocked = kit.run(request)
    socket = next(r for r in blocked["audit"]["checks"] if r.get("id") == "nut_socket")
    assert next(p for p in socket["pairs"] if p["instance"] == "screw")["status"] == "fail"
    assert blocked["status"] == "fail"


def test_pilot_overtravel_does_not_create_thread_stock(box):
    overrun = {"kind": "tap", "depth_mm": 15, "thread_depth_mm": 14, "designation": "M6"}
    result = kit.cut_hole(box(), "through", overrun)
    assert result["status"] == "fail"
    row = next(c for c in result["checks"] if c["kind"] == "thread_stock")
    assert row["available_mm"] == pytest.approx(12)


def test_caller_sized_inch_joint_detects_fine_pitch_nut(box):
    screw = {
        "name": "cap",
        "source": "test fixture",
        "kind": "cap_screw",
        "designation": "1/4-20",
        "head_mm": 11,
        "head_height_mm": 6,
        "length_mm": 22,
        "socket_af_mm": 5,
    }
    nut = {
        "name": "nut",
        "source": "test fixture",
        "kind": "nut",
        "designation": "1/4-20",
        "af_mm": 12,
        "height_mm": 5,
    }
    washer = {
        "name": "ring",
        "source": "test fixture",
        "kind": "washer",
        "bore_mm": 6.8,
        "outer_mm": 13,
        "height_mm": 1.5,
    }
    args = {"screw": screw, "nut": nut, "washer": washer, "diameter_mm": 7}
    assert kit.fastener_joint(box(), 12, **args)["status"] == "pass"
    nut["designation"] = "1/4-28"
    result = kit.fastener_joint(box(), 12, **args)
    assert result["audit"]["status"] == "pass"
    assert result["status"] == "fail"
    assert result["checks"][1]["differences"] == ["pitch_mm"]


def test_joint_requires_seats_and_engagement(box):
    result = kit.fastener_joint(box(), 12, frame=Frame(origin=(20, 0, 0)))
    assert result["checks"][0]["status"] == "pass"
    assert result["status"] == "fail"
    assert any(
        r["kind"] == "keep_material" and r["status"] == "fail" for r in result["audit"]["checks"]
    )
    assert kit.fastener_joint(box(), 12, minimum_protrusion_mm=2)["status"] == "fail"
    assert kit.fastener_joint(box(), 12, minimum_clearance_mm=0.25)["status"] == "fail"
    with pytest.raises(ModelError):
        kit.fastener_joint(box(), 12, nut="608")
