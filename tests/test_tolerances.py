"""Independent checks of declared manufacturing dimensions, without a CAD backend."""

import hashlib
import json
import math
from copy import deepcopy
from itertools import product
from pathlib import Path
from random import Random
from statistics import mean, pstdev

import pytest

from os_mech import ModelError
from os_mech.tolerances import tolerance_report


def dim(nominal, minus=0, plus=0, **extra):
    return {"nominal_mm": nominal, "minus_mm": minus, "plus_mm": plus, **extra}


def spec(**fields):
    base = {
        "schema": "os-mech/tolerances/1",
        "units": "mm",
        "dimensions": {
            "hole": dim(11, 0.02, 0.01),
            "shaft": dim(10.9, 0.02, 0.01),
        },
        "fits": [{"id": "pair", "hole": "hole", "shaft": "shaft", "minimum_mm": 0.1}],
    }
    return {**base, **fields}


def test_shared_drives_cancel_before_extrema_or_comparison():
    data = spec(samples=20, seed=17)
    result = tolerance_report(data)
    assert result["status"] == "fail"
    assert result["fits"][0]["radial_limits_mm"] == [0.035, 0.065]
    for item in data["dimensions"].values():
        item["source"] = "reamer"
    original = deepcopy(data)
    report = tolerance_report(data)
    assert report == tolerance_report(data) and data == original
    assert report["status"] == "pass"
    pair = report["fits"][0]
    assert pair["lower_mm"] == pair["upper_mm"] == pair["nominal_mm"] == 0.1
    assert pair["sensitivity"] == [{"source": "reamer", "max_swing_mm": 0}]
    assert pair["sample"]["population_stddev_mm"] == 0
    assert report["sample_summary"]["pass_fraction"] == 1
    evidence = report.pop("evidence_id")
    encoded = json.dumps(report, sort_keys=True, separators=(",", ":"), allow_nan=False)
    assert evidence == "sha256:" + hashlib.sha256(encoded.encode("ascii")).hexdigest()
    data["dimensions"]["shaft"]["reverse"] = True
    inverted = tolerance_report(data)
    assert inverted["status"] == "fail"
    assert inverted["fits"][0]["sensitivity"][0]["max_swing_mm"] == 0.06


def test_documented_example_exposes_offset_limit_despite_clean_sampling():
    data = json.loads(
        (Path(__file__).parents[1] / "examples" / "tolerances.json").read_text("utf-8")
    )
    result = tolerance_report(data)
    assert result["fits"][0]["lower_mm"] == 0.0255636
    assert result["stacks"][0]["lower_mm"] == 0.0077818
    assert result["status"] == "fail" and result["sample_summary"]["pass_fraction"] == 1
    data["dimensions"]["offset"]["plus_mm"] = 0.0015
    improved = tolerance_report(data)
    assert improved["status"] == "pass" and improved["stacks"][0]["lower_mm"] == 0.0082818


@pytest.mark.parametrize(
    ("diameter", "kind"),
    [(9, "interference"), (10, "line_to_line"), (11, "clearance")],
)
def test_fit_categories_without_an_acceptance_policy(diameter, kind):
    data = spec(dimensions={"hole": dim(diameter), "shaft": dim(10)})
    del data["fits"][0]["minimum_mm"]
    result = tolerance_report(data)
    assert result["status"] == "ok"
    assert result["fits"][0]["fit"] == kind


def test_shared_temperature_thermal_expansion_and_stack_match_independent_enumeration():
    # A single thermal load, two materials and two correlated diameters. No
    # physically possible realization uses a hot bore and a cold shaft.
    terms = [
        {"dimension": "hole", "coefficient": 1.5},
        {"dimension": "shaft", "coefficient": -1},
        {"dimension": "shim", "coefficient": -1},
        {"dimension": "hole", "coefficient": -0.5},
        {"dimension": "shim", "coefficient": 0.5},
    ]
    data = spec(
        temperature={"reference_c": 20, "minimum_c": -80, "maximum_c": 120},
        materials={"a": {"alpha_ppm_per_k": 23}, "b": {"alpha_ppm_per_k": 10}},
        dimensions={
            "hole": dim(10.005, 0.03, 0.02, source="batch", material="a"),
            "shaft": dim(10, 0.03, 0.02, source="batch", material="b"),
            "shim": dim(1, 0.02, 0.04, source="shim", reverse=True),
        },
        stacks=[{"id": "axial", "terms": terms, "offset_mm": 0.5, "maximum_mm": 0.03}],
    )
    result = tolerance_report(data)
    fit, stack = result["fits"][0], result["stacks"][0]
    assert fit["fit"] == "transition"
    assert fit["status"] == "fail" and stack["status"] == "pass"

    def actual(temp, batch, shim):
        delta = -0.03 + 0.05 * batch
        hole = (10.005 + delta) * (1 + (temp - 20) * 23e-6)
        shaft = (10 + delta) * (1 + (temp - 20) * 10e-6)
        return hole - shaft, 0.5 + hole - shaft - (1.04 - 0.06 * shim) / 2

    values = [actual(*x) for x in product((-80, 120), (0, 1), (0, 1))]
    for i, entry in enumerate((fit, stack)):
        for endpoint, extreme in (("lower", min), ("upper", max)):
            witness = entry[endpoint + "_case"]
            got = actual(
                witness["temperature_c"],
                witness["sources"]["batch"],
                witness["sources"].get("shim", 0),
            )
            assert entry[endpoint + "_mm"] == pytest.approx(extreme(v[i] for v in values))
            assert entry[endpoint + "_mm"] == pytest.approx(got[i])
    assert [r["source"] for r in stack["sensitivity"]] == ["shim", "temperature_c", "batch"]
    assert stack["sensitivity"][0]["max_swing_mm"] == pytest.approx(0.03)


def test_repeated_reference_and_fixed_operating_temperature():
    data = spec(
        temperature={"reference_c": 0, "minimum_c": 50, "maximum_c": 50},
        materials={"a": {"alpha_ppm_per_k": 100}},
        dimensions={"hole": dim(10, 0.1, 0.1, material="a"), "shaft": dim(10)},
        stacks=[
            {
                "id": "opposed",
                "terms": [
                    {"dimension": "hole", "coefficient": 1},
                    {"dimension": "hole", "coefficient": -1},
                ],
                "offset_mm": 0.3,
                "minimum_mm": 0.3,
                "maximum_mm": 0.3,
            }
        ],
    )
    report = tolerance_report(data)
    assert report["dimensions"]["hole"]["nominal_mm"] == 10
    assert report["dimensions"]["hole"]["lower_mm"] == 9.9495
    assert report["dimensions"]["hole"]["upper_mm"] == 10.1505
    assert report["stacks"][0]["status"] == "pass"
    assert report["stacks"][0]["sensitivity"][0]["max_swing_mm"] == 0


def test_material_with_explicit_zero_expansion_retains_size():
    data = spec(
        temperature={"reference_c": 20, "minimum_c": -20, "maximum_c": 80},
        materials={"fixed": {"alpha_ppm_per_k": 0}},
    )
    data["dimensions"]["hole"]["material"] = "fixed"
    result = tolerance_report(data)
    assert result["dimensions"]["hole"]["lower_mm"] == 10.98
    assert result["fits"][0]["sensitivity"][-1] == {"source": "temperature_c", "max_swing_mm": 0}


def test_bounded_distributions_and_seed_are_reproducible():
    data = spec(
        samples=256,
        seed=54,
        distributions={
            "hole": {"kind": "triangular", "mode": 0},
            "shaft": {"kind": "truncated_normal", "sigma": 0.05},
        },
    )
    actual = tolerance_report(data)
    hole = actual["dimensions"]["hole"]["sample"]
    shaft = actual["dimensions"]["shaft"]["sample"]
    rng = Random(54)
    expected = [10.98 + 0.03 * (1 - math.sqrt(1 - rng.random())) for _ in range(512)][::2]
    assert hole["mean_mm"] == pytest.approx(mean(expected))
    assert hole["population_stddev_mm"] == pytest.approx(pstdev(expected))
    assert 10.98 <= hole["minimum_mm"] < hole["maximum_mm"] <= 11.01
    assert 10.88 <= shaft["minimum_mm"] < shaft["maximum_mm"] <= 10.91
    assert shaft["population_stddev_mm"] < 0.002
    data["dimensions"] = dict(reversed(data["dimensions"].items()))
    assert tolerance_report(data) == actual
    data["seed"] += 1
    changed = tolerance_report(data)
    assert changed["study_id"] != actual["study_id"]
    assert changed["dimensions"]["shaft"]["sample"] != shaft


def test_partial_correlation_changes_sampling_but_preserves_analytic_support():
    def simulate(rho):
        data = spec(samples=500, correlations=[{"left": "hole", "right": "shaft", "rho": rho}])
        return tolerance_report(data)["fits"][0]

    direct, independent, inverse = (simulate(rho) for rho in (0.98, 0, -0.98))
    assert direct["lower_mm"] == independent["lower_mm"] == inverse["lower_mm"] == 0.07
    assert direct["sample"]["population_stddev_mm"] < 0.003
    assert independent["sample"]["population_stddev_mm"] > 0.009
    assert inverse["sample"]["population_stddev_mm"] > 0.015


def test_tiny_tail_probabilities_do_not_override_a_proven_failure():
    data = spec(
        samples=4, distributions={"hole": {"kind": "truncated_normal", "mean": 0.9, "sigma": 0.005}}
    )
    data["dimensions"]["shaft"] = dim(10.9)
    result = tolerance_report(data)
    assert result["sample_summary"]["pass_fraction"] == 1
    assert result["fits"][0]["lower_mm"] < 0.1
    assert result["status"] == "fail"


@pytest.mark.parametrize(
    "change",
    [
        {"units": "in"},
        {"schema": "bad"},
        {"dimensions": {}},
        {"samples": True},
        {"dimensions": {"hole": dim(2, -1, 1)}},
        {"dimensions": {"hole": dim(1, 1, 1)}},
        {"dimensions": {"hole": dim(1, 0, True)}},
        {"dimensions": {"hole": dim(float("inf"))}},
        {"dimensions": {"hole": dim(1, 0, 1e-50)}},
        {"dimensions": {"hole": dim(1, material="x")}},
        {"dimensions": {"hole": dim(1, reverse="True")}},
        {"dimensions": {"hole": dim(1, unknown=2)}},
        {"fits": [{"id": "pair", "hole": "hole", "shaft": "hole"}]},
        {
            "fits": [
                {"id": "pair", "hole": "hole", "shaft": "shaft", "minimum_mm": 2, "maximum_mm": 1}
            ]
        },
        {"stacks": [{"id": "pair", "terms": []}]},
        {"stacks": [{"id": "S", "terms": [{"dimension": "other", "coefficient": 1}]}]},
        {"materials": {"x": {"alpha_ppm_per_k": 20}}},
        {"temperature": {"reference_c": 20, "minimum_c": 90, "maximum_c": 10}},
        {"distributions": {"shaft": {"kind": "normal"}}},
        {"distributions": {"shaft": {"kind": "truncated_normal", "sigma": 0}}},
        {"distributions": {"shaft": {"kind": "triangular", "mode": -0.5}}},
        {"distributions": {"absent": {"kind": "uniform"}}},
        {"correlations": [{"left": "hole", "right": "shaft", "rho": 1}]},
        {"correlations": [{"left": "unknown", "right": "shaft", "rho": 0.5}]},
        {"correlations": [{"left": "hole", "right": "shaft", "rho": 0.5}] * 2},
        {"samples": 100_001},
        {"seed": -1},
        {"extra": True},
    ],
)
def test_malformed_requests_are_rejected(change):
    with pytest.raises(ModelError):
        tolerance_report(spec(**change))


def test_correlation_matrix_must_be_positive_definite():
    data = spec()
    data["dimensions"]["shim"] = dim(1, 0.1, 0.1)
    data["correlations"] = [
        {"left": left, "right": right, "rho": -0.9}
        for left, right in [("hole", "shaft"), ("hole", "shim"), ("shaft", "shim")]
    ]
    with pytest.raises(ModelError) as caught:
        tolerance_report(data)
    assert caught.value.code == "invalid_correlation"
