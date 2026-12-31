import math
from runpy import run_path

import pytest

import os_mech_kit as kit
from os_mech import ModelError


def test_fresh_catalog_and_exact_inch_conversion():
    original = kit.catalog()
    original["hardware"]["M6-cap"]["length_mm"] = 99
    assert kit.catalog()["catalog_id"] == original["catalog_id"]
    assert kit.hardware("M6-cap")["spec"]["length_mm"] == 20
    assert kit.thread("M6")["pitch_mm"] == 1
    assert kit.thread("1/4-28")["pitch_mm"] == 25.4 / 28
    assert kit.thread("1/4-20 UNC")["major_mm"] == 6.35
    assert kit.thread("1/4-20")["pilot_mm"] == pytest.approx(5.1054)
    info = kit.thread("SM1", turns=8)
    assert info["major_mm"] == pytest.approx(26.289)
    assert info["travel_mm"] == pytest.approx(5.08)
    assert kit.thread("M6", starts=3, turns=2)["travel_mm"] == 6
    assert kit.thread("S")["register_mm"] is None
    assert kit.thread("T")["major_mm"] == 42
    for item in original["threads"]:
        assert kit.thread_pair(item, item)["status"] == "pass"


@pytest.mark.parametrize(
    ("right", "why"),
    [
        ("M6x0.75", "pitch_mm"),
        ("M3", "major_mm"),
        ({"designation": "M6", "sex": "external"}, "sex"),
        ({"designation": "M6", "hand": "left"}, "hand"),
        ({"designation": "M6", "starts": 2}, "starts"),
    ],
)
def test_nominal_mismatch(right, why):
    result = kit.thread_pair("M6", right)
    assert result["status"] == "fail"
    assert why in result["checks"][0]["differences"]


def test_register_and_glass_are_independent(examples):
    cam = run_path(str(examples / "camera.py"))["camera"]
    assert all(v["status"] == "pass" for v in cam().values())
    assert cam(5, 8.4)["barrel"]["status"] == "fail"
    assert cam(5, 8.8)["barrel"]["status"] == "fail"
    assert cam(0)["register"]["status"] == "fail"
    reverse = kit.thread_pair("CS-mount", "C-mount", spacer_mm=5)
    assert reverse["checks"][0]["status"] == "pass"
    assert reverse["checks"][1]["required_spacer_mm"] == pytest.approx(-5)
    assert reverse["status"] == "fail"
    assert kit.thread_pair("S", "S", spacer_mm=5)["status"] == "unknown"


@pytest.mark.parametrize("bad", [True, False, {}, [], 0, -1, "1", math.inf, math.nan, 10**500])
def test_invalid_dimensions(bad):
    with pytest.raises(ModelError):
        kit.thread("M6", starts=bad)
    with pytest.raises(ModelError):
        kit.hole_tool("drill", depth_mm=bad, diameter_mm=3)


def test_custom_inputs_do_not_inherit_source_values():
    assert kit.thread("C-Mount")["major_mm"] == 25.4
    custom = {"name": "local M6", "major_mm": 6, "pitch_mm": 1, "source": "test"}
    with pytest.raises(ModelError):
        kit.hole_tool("clearance", 5, designation=custom)
    a = {"name": "internal interface", "source": "fixture 8", "major_in": 0.25, "tpi": 20}
    assert kit.thread_pair("1/4-20", a)["status"] == "pass"
    assert kit.thread(a)["pilot_mm"] is None
    with pytest.raises(ModelError):
        kit.thread({**a, "pitch_mm": 1.27})
    with pytest.raises(ModelError):
        kit.thread("M12")
    with pytest.raises(ModelError):
        kit.thread({"name": "x", "source": "fixture", "major_mm": 2, "pitch_mm": 1, "pilot_mm": 2})
    with pytest.raises(ModelError):
        kit.hole_tool("tap", 4, designation=a, thread_depth_mm=3)


@pytest.mark.parametrize(
    ("stock", "grams", "growth", "coverage"),
    [
        ("6061", 27, 0.0472, "pass"),
        ("steel-plate", 78.5, 0.024, "unknown"),
        ("304L", 79, 0.033, "pass"),
        ("POM-C", 14.1, 0.26, "pass"),
    ],
)
def test_stock_mass_and_temperature_range(box, stock, grams, growth, coverage):
    weight = kit.mass(box([100, 10, 10]), stock)
    assert weight["mass_g"] == pytest.approx(grams)
    result = kit.expansion(stock, 100, 30, 50)
    assert result["delta_mm"] == pytest.approx(growth)
    assert result["status"] == coverage
    assert result["material"]["material_id"] == weight["material"]["material_id"]
    assert kit.expansion(stock, 100, 30, 500)["status"] == "unknown"


def test_material_revision_and_differential_motion(box):
    demo = {
        "name": "example",
        "revision": "r1",
        "stock": "coupon",
        "density_kg_m3": 1500,
        "cte_um_m_k": -5,
        "source": "local coupon",
        "interval_c": [0, 50],
    }
    info = kit.material(demo)
    assert info["material_id"] != kit.material({**demo, "revision": "r2"})["material_id"]
    assert kit.mass(box([100, 10, 10]), demo)["mass_g"] == pytest.approx(15)
    assert kit.expansion(demo, 100, 30, 50)["delta_mm"] == pytest.approx(-0.01)
    result = kit.thermal_gap(25.4, 25.4, "6061", "304L", 30, 50)
    assert result["status"] == "pass"
    assert result["change_radial_mm"] * 2 == pytest.approx(0.0036068)
    assert kit.thermal_gap(25.4, 25.4, "304L", "6061", 30, 50)["status"] == "fail"
    assert kit.thermal_gap(25.4, 25.4, "6061", "steel-plate", 30, 50)["status"] == "unknown"
    for key, val in [("interval_c", [50, 0]), ("density_kg_m3", 0), ("source", " ")]:
        with pytest.raises(ModelError):
            kit.material({**demo, key: val})
    with pytest.raises(ModelError, match="envelopes"):
        kit.mass(kit.hardware("608"), "304L")
