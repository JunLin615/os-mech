"""Rebuild parts and articulated assemblies. A corner survey is never a continuous proof."""

import json
import math
import runpy
from copy import deepcopy
from pathlib import Path

import pytest

from os_mech import Frame, KernelError, ModelError, project
from os_mech.variation import robustness


def study(**kw):
    return {
        "schema": "os-mech/variation/1",
        "units": "mm",
        "dimensions": {"x": {"minus_mm": 0.02, "plus_mm": 0.03}},
        **kw,
    }


def pin():
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "parameters": {"x": 0.03, "r": 1.0, "height": 2.0},
        "features": [
            {
                "id": "blank",
                "op": "cylinder",
                "radius": "$r",
                "origin": ["$x", 0, 0],
                "height": "$height",
            }
        ],
        "result": "blank",
        "datums": {
            "wall": {
                "type": "cylinder",
                "radius": "$r",
                "point": ["$x", 0, 0],
                "axis": [0, 0, 1],
                "side": "outer",
            },
            "seat": {"type": "plane", "point": [0, 0, "$height"], "normal": [0, 0, 1]},
        },
    }


def rules():
    return {
        "schema": "os-mech/requirements/1",
        "units": "mm",
        "checks": [
            {
                "id": "keepout",
                "kind": "clearance",
                "minimum_mm": 0.9,
                "against": {**pin(), "parameters": {"x": 3, "r": 1, "height": 2}},
            }
        ],
    }


def position(**extra):
    return {
        "kind": "position",
        "id": "locate",
        "feature": {"datum": "wall"},
        "target": {"point": [0, 0, 0], "axis": [0, 0, -1]},
        "tolerance_mm": 0.08,
        "stations_mm": [[0, 0, 0], [0, 0, 2]],
        **extra,
    }


def test_original_beam_rebuild_rejects_nominal_winner_and_selects_larger_bore():
    script = Path(__file__).parents[1] / "examples" / "variation_beam.py"
    example = runpy.run_path(str(script))
    original = example["inputs"]()[2]["report"]
    compared = example["compare"]()
    assert compared["selected_bore_mm"] == 8.68
    first, second = compared["candidates"]
    assert first["nominal"]["design_id"] == original["design_id"]
    assert first["nominal"]["requirements_id"] == original["requirements_id"]
    for report, expected, gap in ((first, "fail", 0.46), (second, "pass", 0.504)):
        assert report["nominal"]["status"] == "pass"
        assert report["status"] == expected
        assert report["scope"] == "evaluated_cases_only"
        assert report["observed"][0]["minimum"] == pytest.approx(gap, abs=1e-8)
        assert report["observed"][0]["minimum_case"] == "corner-0"
        assert report["sensitivity"][0]["ranking"][0]["max_abs_change"] == pytest.approx(0.08)
        assert report["cases"][0]["report"]["checks"][0]["gap_mm"] == pytest.approx(gap)
        assert all(
            c["report"]["requirements_id"] == original["requirements_id"] for c in report["cases"]
        )
    assert first["nominal"]["checks"][0]["gap_mm"] == pytest.approx(0.5)
    assert first["cases"][0]["overrides"]["bore"] == 8.575
    assert first["sample_summary"]["pass_fraction"] == 0.25
    assert second["sample_summary"]["pass_fraction"] == 1
    assert [c["sources"] for c in first["cases"]] == [c["sources"] for c in second["cases"]]


def test_measured_position_and_perpendicularity_with_no_base_checks():
    perpendicular = {
        "kind": "perpendicular",
        "id": "square",
        "feature": {"datum": "wall"},
        "reference": {"datum": "seat"},
        "tolerance_deg": 0,
    }
    result = robustness(pin(), None, study(controls=[position(), perpendicular]))
    assert result["nominal"]["status"] == "not_run" and result["nominal_status"] == "pass"
    assert result["nominal_controls"][0]["diameter_mm"] == pytest.approx(0.06)
    assert result["nominal_controls"][1]["deviation_deg"] == 0
    assert result["cases"][0]["controls"][0]["diameter_mm"] == pytest.approx(0.02)
    measured = result["cases"][1]["controls"][0]
    assert result["status"] == measured["status"] == "fail"
    assert measured["scope"] == "analytic_support_only"
    assert measured["diameter_mm"] == pytest.approx(0.12)
    assert measured["measurements"][1]["axis_mm"] == pytest.approx([0.06, 0, 2])


def test_two_names_for_one_face_cannot_verify_coaxiality():
    doc = pin()
    doc["datums"]["other"] = {**doc["datums"]["wall"], "axis": [0, 0, -1]}
    control = {
        "id": "self",
        "kind": "coaxial",
        "feature": {"datum": "wall"},
        "reference": {"datum": "other"},
        "stations_mm": [[0, 0, 0], [0, 0, 2]],
        "tolerance_mm": 0.05,
    }
    result = robustness(doc, None, study(dimensions={}, controls=[control]))
    assert result["status"] == "unknown"
    assert result["nominal_controls"][0]["reason"] == "indistinguishable_datums"


def test_nominal_expression_errors_preserve_rebuild_evidence_of_valid_neighbors():
    doc = pin()
    doc["parameters"]["height"] = {"op": "div", "args": [1, "$x"]}
    report = robustness(doc, rules(), study(), overrides={"x": 0})
    assert report["nominal"]["error"]["code"] == "expression_domain"
    assert report["status"] == "error"
    assert report["cases"][1]["status"] == "pass"


def assembly():
    unit = pin()
    unit["parameters"]["x"] = 0
    frame = Frame.axis_angle((0, 1, 0), 0.5, (0, 0, 5)).to_dict()
    frame["origin"][0] = {"$": "x"}
    top = {
        "id": "top",
        "part": "pin",
        "frame": frame,
        "joint": {"type": "prismatic", "axis": [1, 0, 0], "limits": [-0.2, 0.2], "value": 0},
    }
    scene = {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {"pin": unit},
        "instances": [{"id": "base", "part": "pin"}, top],
    }
    doc = {"schema": "os-mech/project/1", "units": "mm", "model": scene, "parameters": {"x": 0.03}}
    req = {
        "schema": "os-mech/assembly-requirements/1",
        "units": "mm",
        "checks": [
            {
                "kind": "clearance",
                "id": "vertical",
                "left": "base",
                "right": "top",
                "minimum_mm": 2.8,
            }
        ],
    }
    wall = {"datum": "wall", "instance": "top"}
    axis = {
        "kind": "coaxial",
        "id": "center",
        "feature": wall,
        "reference": {"datum": "wall", "instance": "base"},
        "stations_mm": [[0, 0, 5], [0, 0, 7]],
        "tolerance_mm": 0.21,
    }
    square = {
        "kind": "perpendicular",
        "id": "square",
        "feature": wall,
        "reference": {"datum": "seat", "instance": "base"},
        "tolerance_deg": 0.51,
    }
    return doc, req, study(controls=[axis, square])


def test_final_assembly_frames_joint_pose_and_scaled_diametral_zone():
    doc, req, spec = assembly()
    original = deepcopy((doc, req, spec))
    result = robustness(doc, req, spec, positions={"top": 0.05})
    assert result["nominal_status"] == "pass" and result["status"] == "fail"
    axis, square = result["nominal_controls"]
    assert square["deviation_deg"] == pytest.approx(0.5)
    assert axis["angle_deg"] == pytest.approx(0.5)
    assert axis["diameter_mm"] == pytest.approx(2 * (0.08 + 2 * math.tan(math.radians(0.5))))
    assert result["cases"][-1]["controls"][0]["status"] == "fail"
    for c in result["cases"]:
        assert c["report"]["positions"] == {"top": 0.05}
        assert c["report"]["project"]["parameters"]["x"] == c["overrides"]["x"]
        assert c["report"]["checks"][0]["status"] == "pass"
    assert (doc, req, spec) == original
    json.dumps(result, allow_nan=False)


def test_audited_seat_gaps_measure_station_values_instead_of_the_limits():
    doc, _, _ = assembly()
    unit = doc["model"]["parts"]["pin"]
    unit["datums"]["base"] = {"type": "plane", "point": [0, 0, 0], "normal": [0, 0, -1]}
    top = doc["model"]["instances"][1]
    top["frame"] = {**Frame.identity().to_dict(), "origin": [0, 0, {"$": "lift"}]}
    doc["parameters"]["lift"] = 2.5
    mate = {
        "id": "seat",
        "relation": "seats",
        "left": {"instance": "base", "datum": "seat"},
        "right": {"instance": "top", "datum": "base"},
        "stations_mm": [[0, 0, 2]],
        "trim_mm": 1e-5,
        "tolerance_deg": 0.01,
        "gap_mm": [0.45, 0.55],
    }
    policy = {"schema": "os-mech/audit/1", "units": "mm", "mates": [mate]}
    result = robustness(doc, policy, study(dimensions={"lift": {"minus_mm": 0.02, "plus_mm": 0.1}}))
    assert result["nominal_status"] == "pass" and result["status"] == "fail"
    observed = {item["metric"]["field"]: item for item in result["observed"]}
    assert "gap_mm" not in observed
    assert observed["minimum_signed_gap_mm"]["minimum"] == pytest.approx(0.48)
    assert observed["maximum_signed_gap_mm"]["maximum"] == pytest.approx(0.6)


def test_unknown_and_error_cases_are_never_silently_accepted(monkeypatch):
    previous = project.evaluate
    seen = []

    def limited(doc, req, *, overrides, positions):
        seen.append((overrides, positions))
        v = overrides.get("x", 0.03)
        if v < 0.03:
            raise KernelError("demo", "Synthetic missing measurement", "blank")
        if v > 0.03:
            raise ModelError("policy", "x", "Rejected input")
        return previous(doc, req, overrides=overrides, positions=positions)

    monkeypatch.setattr(project, "evaluate", limited)
    result = robustness(pin(), rules(), study(samples=4), overrides={"height": 4})
    assert len(seen) == 7
    assert all(override["height"] == 4 for override, _ in seen)
    assert result["cases"][0]["report"]["error"]["feature"] == "blank"
    assert result["cases"][1]["report"]["error"]["path"] == "x"
    assert result["status"] == "error"
    assert result["sample_summary"]["pass_fraction"] == 0
    assert sum(result["counts"].values()) == 7 and result["counts"]["pass"] == 1


def test_degenerate_geometry_missing_bindings_and_no_requirements():
    bad = study(dimensions={"r": {"minus_mm": 1, "plus_mm": 0}})
    invalid = robustness(pin(), rules(), bad)
    assert invalid["status"] == "error"
    assert invalid["cases"][0]["report"]["error"]["code"] == "invalid_number"
    loose = pin()
    loose["datums"]["wall"]["radius"] = 2
    result = robustness(loose, rules(), study(controls=[position()]))
    assert result["status"] == "unknown"
    assert result["nominal_controls"][0]["bindings"]["feature"]["status"] == "not_found"
    assert robustness(pin(), None, study())["status"] == "unknown"


def test_audit_missing_scope_and_unmeasurable_station_geometry():
    policy = {"schema": "os-mech/audit/1", "units": "mm", "required": ["global_walls"]}
    result = robustness(pin(), policy, study(controls=[position(tolerance_mm=0.5)]))
    assert result["status"] == "unknown"
    assert result["nominal_controls"][0]["status"] == "pass"
    assert result["cases"][1]["report"]["coverage"]["required_missing"] == ["global_walls"]
    for axis, reason in [
        ([1, 0, 0], "axis_parallel_to_station_plane"),
        ([0, 0, 1], "coincident_station_planes"),
    ]:
        control = position(
            target={"point": [0, 0, 0], "axis": axis}, stations_mm=[[0, 0, 0], [0, 1, 0]]
        )
        report = robustness(pin(), None, study(dimensions={}, controls=[control]))
        assert report["status"] == "unknown"
        assert report["nominal_controls"][0]["reason"] == reason


def test_measured_corners_are_insufficient_for_a_nonlinear_expression():
    doc = pin()
    # x peaks at drive=0.5. The nominal drive and both extreme drives pass.
    doc["parameters"].update(
        drive=0,
        x={
            "op": "sub",
            "args": [0.2, {"op": "pow", "args": [{"op": "sub", "args": ["$drive", 0.5]}, 2]}],
        },
    )
    variation = study(dimensions={"drive": {"minus_mm": 1, "plus_mm": 1}})
    sparse = robustness(doc, rules(), variation)
    assert sparse["status"] == "pass" and sparse["scope"] == "evaluated_cases_only"
    denser = robustness(doc, rules(), {**variation, "samples": 6, "seed": 0})
    assert denser["status"] == "fail"
    assert any(c["kind"] == "sample" and c["status"] == "fail" for c in denser["cases"])
    assert denser["sample_summary"]["pass_fraction"] < 1


def test_correlated_interactions_thermal_rebuild_and_ranked_sensitivity():
    variation = study(
        dimensions={
            "x": {"minus_mm": 0.01, "plus_mm": 0.01},
            "r": {"minus_mm": 0.04, "plus_mm": 0.04, "material": "pin"},
        },
        materials={"pin": {"alpha_ppm_per_k": 100}},
        temperature={"reference_c": 20, "minimum_c": -30, "maximum_c": 70},
        samples=4,
        seed=83,
        correlations=[{"left": "x", "right": "r", "rho": 0.6}],
    )
    result = robustness(pin(), rules(), variation)
    assert result == robustness(pin(), rules(), variation)
    assert result["corner_count"] == 8
    assert result["counts"]["pass"] + result["counts"]["fail"] == 13
    assert result["observed"][0]["minimum"] == pytest.approx(3 - 1 - 0.04 - 1.04 * 1.005)
    ranking = result["sensitivity"][0]["ranking"]
    assert [r["source"] for r in ranking] == ["r", "x", "temperature_c"]
    assert all(r["paired_corners"] == 4 for r in ranking)
    assert ranking[0]["max_abs_change"] == pytest.approx(0.08 * 1.005)
    assert ranking[0]["pearson_r"] is not None
    for case in result["cases"]:
        radius = (0.96 + 0.08 * case["sources"]["r"]) * (1 + (case["temperature_c"] - 20) / 10000)
        assert case["report"]["volume_mm3"] == pytest.approx(math.pi * radius**2 * 2)


def test_only_sampling_uses_each_shared_source_once_and_includes_analytic_failures():
    variation = study(
        dimensions={
            "x": {"minus_mm": 0.01, "plus_mm": 0.01, "source": "tool"},
            "r": {"minus_mm": 0.01, "plus_mm": 0.01, "source": "tool", "reverse": True},
        },
        corners=False,
        samples=4,
        stacks=[{"id": "radius", "terms": [{"dimension": "r", "coefficient": 1}], "minimum_mm": 1}],
    )
    result = robustness(pin(), rules(), variation)
    assert result["status"] == "fail" and result["tolerances"]["status"] == "fail"
    assert result["sample_summary"]["pass_fraction"] == 1
    assert result["sources"] == ["tool"] and result["corner_count"] == 0
    for case in result["cases"]:
        assert case["overrides"]["x"] + case["overrides"]["r"] == pytest.approx(1.03)


@pytest.mark.parametrize(
    "params",
    [
        {"units": "cm"},
        {"samples": False},
        {"corners": 1},
        {"corners": False},
        {"seed": -1},
        {"samples": 4095},
        {"dimensions": {}},
        {"dimensions": {"extra": {"minus_mm": 0, "plus_mm": 1}}},
        {"dimensions": {"x": {"minus_mm": 0, "plus_mm": 1, "nominal_mm": 1}}},
        {"controls": [position(tolerance_mm=-1)]},
        {"controls": [position(feature={"datum": "wall", "instance": "n/a"})]},
        {"controls": [position(target={"point": [0, 0, 0], "axis": [2, 0, 0]})]},
        {"controls": [position(stations_mm=[[0, 0, 0], [0, 0, 0]])]},
        {"controls": [position(kind="angle")]},
        {"controls": [position(), position()]},
    ],
)
def test_invalid_geometry_studies_are_model_errors(params):
    with pytest.raises(ModelError):
        robustness(pin(), rules(), study(**params))


def test_derived_drives_are_not_independent_and_corner_explosion_is_rejected():
    doc = pin()
    doc["parameters"]["x"] = {"op": "mul", "args": [0.03, "$r"]}
    with pytest.raises(ModelError) as caught:
        robustness(doc, rules(), study())
    assert caught.value.code == "derived_parameter"
    dimensions = {f"x{i}": {"minus_mm": 0, "plus_mm": 1} for i in range(13)}
    doc["parameters"].update(dict.fromkeys(dimensions, 1))
    with pytest.raises(ModelError) as caught:
        robustness(doc, rules(), study(dimensions=dimensions))
    assert caught.value.code == "resource_limit"
