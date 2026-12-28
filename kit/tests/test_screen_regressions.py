"""Disambiguate omitted evidence, nominal contact and measured violations."""

import json
import math

import pytest
from os_mech import build, material_intervals

import os_mech_kit as kit
from os_mech_kit import processes
from os_mech_kit.cli import main


def _cusp(box):
    blank = box((30, 30, 12), (-15, -15, -12))
    # A straight segment, a 270-degree arc and a quarter circle. The
    # directed tangent at the origin flips despite the parallel supports.
    u = math.sqrt(8)
    profile = {
        "start": [0, 0],
        "segments": [
            {"line": [8, 0]},
            {"arc": {"through": [12, 4], "to": [4, 4]}},
            {"arc": {"through": [u, 4 - u], "to": [0, 0]}},
        ],
    }
    blank["features"].extend(
        [
            {"id": "tool", "op": "extrude", "z": -6, "height": 8, "profile": profile},
            {"id": "cut", "op": "cut", "left": "stock", "right": "tool"},
        ]
    )
    blank["result"] = "cut"
    return blank


def _milling(design, d=6, xy=(0, 0), z=-3):
    return kit.process_check(
        design,
        "milling",
        {"probe_xy_mm": list(xy), "flute_mm": 11, "section_z_mm": z, "cutter_mm": d},
    )


def test_reversing_tangent_makes_a_zero_radius_cusp(box):
    design = _cusp(box)
    actual = _milling(design, xy=(8, 4))
    assert actual["status"] == "fail"
    radius = next(c for c in actual["checks"] if c["kind"] == "section_radius")
    assert radius["corners_mm"][0] == pytest.approx([0, 0], abs=1e-8)
    assert radius["minimum_radius_mm"] == 0
    assert radius["margin_mm"] == -3
    # Independent witness for the narrow opening in the same section.
    segments = material_intervals(build(design), [1, -16, -3], [1, 16, -3])["intervals"]
    width = segments[1]["entry_mm"][1] - segments[0]["exit_mm"][1]
    assert width == pytest.approx(4 - math.sqrt(15))


def test_floor_reach_does_not_stop_at_a_wide_section(box):
    stock = box()
    seat = kit.cut_hole(
        stock, "seat", dict(kind="counterbore", designation="M6", depth_mm=10), end="blind"
    )["design"]
    for section in (-3, -8):
        over = _milling(seat, 8, z=section)
        assert over["status"] == "fail"
        rows = {c["kind"]: c for c in over["checks"]}
        assert rows["floor_entry"]["measurement"]["interference_mm3"] > 0
        if section == -3:
            assert rows["section_entry"]["status"] == "pass"
            assert rows["section_radius"]["status"] == "pass"
        assert _milling(seat, 6, z=section)["status"] == "pass"
        # Intentional nominal wall contact is admissible at either section.
        assert _milling(seat, 6.6, z=section)["status"] == "pass"


def test_uncertain_orientation_never_earns_a_radius_pass(monkeypatch, box):
    original = processes.section

    def missing_samples(*args):
        report = original(*args)
        for region in report["regions"]:
            for loop in region["loops"]:
                for curve in loop["curves"]:
                    if curve["type"] == "circle":
                        curve["samples_mm"] = None
        return report

    monkeypatch.setattr(processes, "section", missing_samples)
    assert _milling(_cusp(box), xy=(8, 4))["status"] == "unknown"


def test_coefficient_coverage_never_masks_initial_interference():
    for bore, minimum in [(10, 0), (11.1, 0.2)]:
        result = kit.thermal_gap(bore, 11, "6061", "steel-plate", 30, 50, minimum_radial_mm=minimum)
        assert [row["status"] for row in result["checks"]] == ["fail", "unknown"]
        assert result["status"] == "fail"
    assert kit.thermal_gap(11.1, 11, "6061", "steel-plate", 30, 50)["status"] == "unknown"


def test_decimal_radial_limit_survives_large_diameter_subtraction():
    result = kit.thermal_gap(100.002, 100, "6061", "6061", 30, 50, minimum_radial_mm=0.001)
    assert result["initial_radial_mm"] == 0.001
    assert result["status"] == "pass"
    cooling = kit.thermal_gap(100.002, 100, "6061", "6061", 50, 30, minimum_radial_mm=0.000999528)
    assert cooling["final_radial_mm"] == 0.000999528
    assert cooling["status"] == "pass"
    # A representably smaller bore is below the limit. Even at zero minimum,
    # a negative initial gap must not be absorbed by a rounding allowance.
    for bore, minimum in [(100.002, 0.001), (100, 0)]:
        smaller = math.nextafter(bore, 0.0)
        low = kit.thermal_gap(smaller, 100, "6061", "6061", 30, 50, minimum_radial_mm=minimum)
        assert low["initial_radial_mm"] < minimum
        assert low["status"] == low["checks"][0]["status"] == "fail"


def test_tiny_final_interference_is_distinct_from_exact_contact():
    sample = dict(
        name="sample",
        stock="coupon",
        source="fixture",
        revision="1",
        density_kg_m3=1000,
        interval_c=[20, 80],
    )
    ring = dict(sample, cte_um_m_k=0)
    for rate, expected in [(1, "pass"), (math.nextafter(1.0, 2), "fail")]:
        shaft = dict(sample, cte_um_m_k=rate)
        result = kit.thermal_gap(100.002, 100, ring, shaft, 30, 50)
        assert result["status"] == result["checks"][1]["status"] == expected
        assert (result["final_radial_mm"] == 0) == (expected == "pass")


def test_explicit_zero_requests_register_evidence():
    missing = kit.thread_pair("S", "S")
    supplied = kit.thread_pair("S", "S", spacer_mm=0)
    assert missing["status"] == "pass"
    assert missing["checks"][1]["status"] == "not_run"
    assert supplied["status"] == supplied["checks"][1]["status"] == "unknown"
    assert supplied["checks"][1]["explicit_spacer"]
    assert kit.thread_pair("C", "CS")["status"] == "fail"
    assert kit.thread_pair("C", "C", spacer_mm=0)["status"] == "pass"


def test_status_and_source_snapshot_reach_cli(tmp_path, capsys):
    path = tmp_path / "fixture.json"
    cases = [
        ("thread_pair", dict(left="S", right="S", spacer_mm=0), 3, "unknown"),
        (
            "thermal_gap",
            dict(
                bore_mm=10,
                shaft_mm=11,
                bore_material="6061",
                shaft_material="steel-plate",
                start_c=30,
                end_c=50,
            ),
            1,
            "fail",
        ),
    ]
    for operation, args, code, decision in cases:
        req = {"schema": "os-mech-kit/request/1", "op": operation, "units": "mm", "args": args}
        path.write_text(json.dumps(req), encoding="utf-8")
        assert main(["run", str(path)]) == code
        result = json.loads(capsys.readouterr().out)
        assert result["status"] == decision
        assert (
            result["catalog_id"] == kit.catalog()["catalog_id"] == kit.capabilities()["catalog_id"]
        )


def test_catalog_annotates_origin_without_impersonating_custom_inputs():
    product = kit.catalog()["hardware"]["608"]
    assert kit.hardware("608")["origin"] == "catalog"
    assert kit.hardware({**product, "name": "my bearing"})["origin"] == "caller"
    assert (
        kit.thread({"major_mm": 6, "pitch_mm": 1, "source": "notes", "name": "M6"})["origin"]
        == "caller"
    )
    assert kit.material("6061")["origin"] == "catalog"
