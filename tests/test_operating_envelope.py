"""Operating windows retain excluded trials, disconnected regions and actual path proofs."""

import json
from copy import deepcopy

import pytest

from os_mech import Assembly, KernelError, ModelError, evaluate, project, robustness
from os_mech.operating import operating_envelope


def part(width=1):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": [dict(id="body", op="box", origin=[0, 0, 0], size=[width, 1, 1])],
        "result": "body",
    }


def slide(name, axis, value=0):
    return dict(
        id=name, part="bar", joint=dict(type="prismatic", axis=axis, value=value, limits=[-8, 8])
    )


def assembly():
    return {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {"bar": part()},
        "instances": [slide("stop", [0, 1, 0]), slide("slide", [1, 0, 0])],
    }


def design():
    source = assembly()
    source["instances"][1]["joint"]["value"] = {"$": "origin"}
    source["parts"]["bar"] = part({"$": "width"})
    return {
        "schema": "os-mech/project/1",
        "units": "mm",
        "parameters": {"width": 1, "origin": 0, "twice": {"op": "mul", "args": [2, "$width"]}},
        "model": source,
    }


def policy(minimum=0.2):
    return {
        "schema": "os-mech/assembly-requirements/1",
        "units": "mm",
        "checks": [
            dict(id="travel", kind="clearance", left="stop", right="slide", minimum_mm=minimum)
        ],
    }


def study(**extras):
    return {
        "schema": "os-mech/operating-envelope/1",
        "units": "mm",
        "drive": {"joint": "stop", "values": [0]},
        **extras,
    }


def scan(xs, y=0, minimum=0.2, **extras):
    spec = study(
        drive=dict(joint="stop", values=[y]), response=dict(joint="slide", values=xs), **extras
    )
    result = operating_envelope(assembly(), policy(minimum), spec)
    drive = result["cases"][0]["drives"][0]
    assert drive["status"] == result["status"]
    return drive


def intervals(row):
    return [(run["start"], run["end"]) for run in row["runs"]]


def test_descending_drive_and_common_windows_do_not_join_across_a_failure():
    spec = study(
        drive=dict(joint="stop", start=4, end=-4, segments=4),
        deviations=[dict(id="outward", positions={"slide": 2})],
    )
    doc, req = assembly(), policy()
    saved = deepcopy((doc, req, spec))
    report = operating_envelope(doc, req, spec)
    assert saved == (doc, req, spec)
    assert report["status"] == "fail" and report["trial_count"] == 10
    assert not report["continuous_drive_checked"]
    assert report["drive"] == dict(kind="joint", name="stop", values=[4, 2, 0, -2, -4], unit="mm")
    first, second = report["cases"]
    assert intervals(first["sampled_drive"]) == [(4, 2), (-2, -4)]
    assert intervals(second["sampled_drive"]) == [(4, -4)]
    common = report["common_sampled_drive"]
    assert intervals(common) == [(4, 2), (-2, -4)]
    assert common["first_loss"]["start"] == 2 and common["first_loss"]["end"] == 0
    assert common["first_recovery"]["start"] == 0 and common["first_recovery"]["end"] == -2
    assert report["tightest"]["margin_mm"] == pytest.approx(-0.2)
    assert report["tightest"]["interference_mm3"] == pytest.approx(1.0)
    assert report["tightest_passing"]["margin_mm"] == pytest.approx(0.8)
    assert report["tightest"]["sample_id"] == first["drives"][2]["samples"][0]["id"]
    assert json.loads(json.dumps(report, allow_nan=False)) == report


def test_response_islands_are_separate_and_each_interval_is_bounded_on_its_own():
    range_values = list(range(-4, 5))
    drive = scan(range_values, validate_motion={"segments": 1, "refine": 4})
    assert drive["status"] == drive["sampled_status"] == "pass"
    assert drive["counts"] == {"pass": 6, "fail": 3, "error": 0, "unknown": 0}
    assert intervals(drive) == [(-4, -2), (2, 4)]
    assert drive["widest_sampled_run"] == drive["widest_bounded_span"] == 2.0
    assert drive["unmeasured_intervals"] == [{"start": x, "end": x + 1} for x in range(-2, 2)]
    assert drive["first_loss"]["start"] == -2 and drive["first_recovery"]["end"] == 2
    for run in drive["runs"]:
        assert run["coverage"] == "complete"
        assert run["motion"]["tightest_bound"]["margin_lower_bound_mm"] > 0
        assert run["motion"]["intervals"] == [
            dict(t0=0, t1=1, start=run["start"], end=run["end"], bounded=True, span=2.0)
        ]
        sample = drive["samples"][run["first"]]
        replay = evaluate(assembly(), run["motion"]["requirements"], positions=sample["positions"])
        assert replay == run["motion"]["report"]
    reverse = scan(range_values[::-1], maximum_span=3, validate_motion={"segments": 4})
    assert intervals(reverse) == [(4, 2), (-2, -4)]
    assert reverse["widest_bounded_span"] == 2.0
    assert reverse["status"] == "unknown" and reverse["span_limit"]["reason"] == "no_upper_bound"


def test_hidden_collision_invalidates_the_sweep_without_turning_a_run_into_a_continuous_width():
    sparse = scan([-4, 4], maximum_span=5)
    assert sparse["sampled_status"] == "pass" and sparse["widest_sampled_run"] == 8
    assert sparse["runs"][0]["coverage"] == "samples_only"
    assert sparse["unmeasured_intervals"] == [{"start": -4, "end": 4}]
    assert sparse["status"] == "unknown" and sparse["widest_bounded_span"] is None
    tested = scan([-4, 4], maximum_span=5, validate_motion={"segments": 8})
    proof = tested["runs"][0]["motion"]
    assert tested["sampled_status"] == "pass" and tested["status"] == proof["status"] == "fail"
    assert proof["first_failure"]["positions"]["slide"] == -1
    assert proof["coverage"] == "partial"
    assert proof["tightest_bound"] is None
    assert [s["bounded"] for s in proof["intervals"]] == [True, False, True]
    assert tested["widest_bounded_span"] == 2.0
    assert tested["span_limit"]["status"] == "unknown"


def test_budget_exhaustion_limit_equality_and_certified_counterexample():
    partial = scan([-1, 1], y=1.4, validate_motion={"segments": 1})
    assert partial["status"] == "unknown"
    assert partial["widest_bounded_span"] is None
    assert partial["runs"][0]["motion"]["report"]["checks"][0]["coverage"] == "partial"
    opts = dict(y=1.4, validate_motion={"segments": 1, "refine": 4})
    proof = scan([-1, 1], maximum_span=1.9, **opts)
    assert proof["motion_status"] == "pass" and proof["status"] == "fail"
    assert proof["span_limit"]["reason"] == "bounded_excess"
    assert proof["span_limit"]["margin_to_lower_bound"] == pytest.approx(-0.1)
    equal = scan([2, 2.1], maximum_span=0.1, **opts)
    assert equal["motion_status"] == "pass" and equal["span_limit"]["status"] == "unknown"


def test_intersection_requires_both_pairs_even_when_the_first_is_clear():
    doc, req = assembly(), policy()
    doc["instances"].append(slide("far", [0, 1, 0], 7))
    req["checks"].insert(
        0, dict(id="clear", kind="clearance", left="far", right="slide", minimum_mm=0.2)
    )
    result = operating_envelope(
        doc,
        req,
        study(
            response=dict(joint="slide", values=[-4, 4]),
            validate_motion={"segments": 8},
            maximum_span=4,
        ),
    )
    drive = result["cases"][0]["drives"][0]
    proof = drive["runs"][0]["motion"]
    assert [c["coverage"] for c in proof["report"]["checks"]] == ["complete", "partial"]
    assert proof["first_failure"]["check"] == "travel"
    assert drive["widest_bounded_span"] == 2.0
    assert drive["span_limit"]["status"] == "unknown"


def test_contact_and_invalid_coordinates_interrupt_runs_without_forging_transitions():
    drive = scan([-2, -1, 0, 1, 2, 9], minimum=0)
    assert [s["status"] for s in drive["samples"]] == [
        "pass",
        "unknown",
        "fail",
        "unknown",
        "pass",
        "error",
    ]
    assert drive["samples"][1]["tightest"] is None
    assert drive["samples"][-1]["report"]["error"]["code"] == "joint_limit"
    assert drive["samples"][-1]["positions"]["slide"] == 9
    assert intervals(drive) == [(-2, -2), (2, 2)]
    assert drive["first_loss"] is drive["first_recovery"] is None
    assert drive["status"] == "error"
    assert scan([-2, -1], minimum=0)["status"] == "unknown"


def test_absent_and_singleton_response_have_distinct_evidence():
    empty = scan([-0.5, 0, 0.5], maximum_span=1)
    assert empty["status"] == "fail" and empty["runs"] == []
    assert empty["widest_sampled_run"] is None and empty["span_limit"]["status"] == "unknown"
    single = scan([2], maximum_span=1, validate_motion={"segments": 1})
    assert single["status"] == "unknown" and single["sampled_status"] == "pass"
    assert single["widest_sampled_run"] == 0 and single["widest_bounded_span"] is None
    assert single["runs"][0]["coverage"] == "point_only"


def test_realizations_match_robustness_and_correlated_offsets_do_not_cross_individually():
    doc, req = design(), policy()
    variation = {
        "dimensions": {
            "width": dict(minus_mm=0.1, plus_mm=0.2),
            "origin": dict(minus_mm=0.3, plus_mm=0.4),
        },
        "samples": 3,
        "seed": 177,
        "correlations": [dict(left="width", right="origin", rho=0.7)],
        "distributions": {"width": {"kind": "triangular"}},
    }
    fixed = {"width": 1.1}
    spec = study(
        **variation,
        drive=dict(joint="stop", values=[3]),
        deviations=[
            dict(
                id="opposed", parameters={"origin": -0.1, "width": 0.05}, positions={"slide": 0.25}
            )
        ],
    )
    result = operating_envelope(doc, req, spec, overrides=fixed)
    reference = robustness(
        doc,
        req,
        {"schema": "os-mech/variation/1", "units": "mm", **variation},
        overrides=fixed,
        positions={"stop": 3},
    )
    assert result["corner_count"] == 4 and result["draw_count"] == 3
    assert result["case_count"] == 16 and result["status"] == "pass"
    observed = result["cases"][::2]
    assert [r["sources"] for r in observed[1:]] == [r["sources"] for r in reference["cases"]]
    assert result == operating_envelope(doc, req, spec, overrides=fixed)
    for case, opposed in zip(observed, result["cases"][1::2], strict=True):
        a = case["drives"][0]["samples"][0]
        b = opposed["drives"][0]["samples"][0]
        assert b["overrides"]["width"] == pytest.approx(a["overrides"]["width"] + 0.05)
        assert b["positions"]["slide"] == pytest.approx(a["positions"]["slide"] - 0.1 + 0.25)
        assert b["report"] == evaluate(doc, req, overrides=b["overrides"], positions=b["positions"])
    assert (
        result["evidence_id"]
        != operating_envelope(doc, req, {**spec, "seed": 178}, overrides=fixed)["evidence_id"]
    )


def test_parameter_response_rebuilds_every_bound_shape_and_honors_reversed_sources():
    doc = design()
    doc["parameters"]["stroke"] = 4
    doc["model"]["instances"][0]["joint"]["value"] = {"$": "stroke"}
    spec = study(
        drive={"parameter": "stroke", "values": [0, 4]},
        response={"parameter": "origin", "values": [0, 3]},
        dimensions={"width": dict(minus_mm=0.2, plus_mm=0.3, source="die", reverse=True)},
        deviations=[dict(id="off", positions={"slide": 0.1})],
    )
    report = operating_envelope(doc, policy(), spec)
    assert report["trial_count"] == 24 and report["case_count"] == 6
    assert [c["overrides"].get("width") for c in report["cases"][::2]] == [None, 1.3, 0.8]
    first, second = report["cases"][0]["drives"]
    assert intervals(first) == [(3, 3)] and intervals(second) == [(0, 3)]
    assert second["runs"][0]["coverage"] == "samples_only"
    a, b = first["samples"]
    assert a["report"]["project"]["revision_id"] != b["report"]["project"]["revision_id"]
    assert a["report"]["assembly_id"] != b["report"]["assembly_id"]


def test_invalid_nominal_formula_and_kernel_failure_keep_valid_later_samples(monkeypatch):
    doc = design()
    doc["parameters"]["factor"] = 0
    doc["parameters"]["width"] = {"op": "div", "args": [1, {"op": "abs", "args": ["$factor"]}]}
    spec = study(
        drive=dict(joint="stop", values=[3]), dimensions={"factor": dict(minus_mm=1, plus_mm=1)}
    )
    report = operating_envelope(doc, policy(), spec)
    assert report["status"] == "error" and report["counts"]["pass"] == 2
    sample = report["cases"][0]["drives"][0]["samples"][0]
    assert sample["report"]["error"]["code"] == "expression_domain"
    original = project.materialize

    def materialize(source, overrides):
        if overrides.get("factor") == -1:
            raise KernelError("build_failed", "lost measurement", "body")
        return original(source, overrides)

    monkeypatch.setattr(project, "materialize", materialize)
    report = operating_envelope(doc, policy(), spec)
    assert [c["status"] for c in report["cases"]] == ["error", "unknown", "pass"]
    assert report["cases"][1]["drives"][0]["samples"][0]["report"]["error"]["feature"] == "body"


def test_native_part_and_audit_policy_are_replayable_with_fixed_inputs():
    doc = part("$x")
    doc["parameters"] = {"x": 1}
    block = part()
    block["features"][0]["origin"] = [4, 0, 0]
    req = {
        "schema": "os-mech/requirements/1",
        "units": "mm",
        "checks": [dict(id="stop", kind="clearance", against=block, minimum_mm=0.75)],
    }
    report = operating_envelope(doc, req, study(drive=dict(parameter="x", values=[2, 3.5])))
    assert report["tightest"]["margin_mm"] == pytest.approx(-0.25)
    assert report["common_sampled_drive"]["first_loss"]["end"] == 3.5
    req = {
        "schema": "os-mech/audit/1",
        "units": "mm",
        "requirements": policy(),
        "screen": {"sample_walls": False},
    }
    spec = study(deviations=[dict(id="bias", positions={"slide": 0.25})])
    report = operating_envelope(design(), req, spec, positions={"slide": 3})
    sample = report["cases"][1]["drives"][0]["samples"][0]
    assert sample["positions"]["slide"] == 3.25
    assert sample["report"] == evaluate(design(), req, positions=sample["positions"])


@pytest.mark.parametrize(
    ("fields", "code"),
    [
        (dict(drive=dict(joint="absent", values=[0])), "unknown_joint"),
        (dict(drive=dict(parameter="twice", values=[0])), "derived_parameter"),
        (dict(drive=dict(joint="stop", values=[2, 1, 3])), "invalid_grid"),
        (dict(drive=dict(joint="stop", values=[1, 1])), "invalid_grid"),
        (dict(drive=dict(joint="stop", start=1e16, end=1e16 + 2, segments=2)), "invalid_grid"),
        (dict(drive=dict(joint="stop", values=[True])), "invalid_number"),
        (dict(response=dict(joint="stop", values=[2])), "conflicting_input"),
        (dict(deviations=[dict(id="x", positions=dict(stop=1))]), "conflicting_input"),
        (dict(deviations=[dict(id="x", positions=dict(slide=1))] * 2), "duplicate_id"),
        (dict(deviations=[dict(id="x")]), "no_variation"),
        (
            dict(response=dict(parameter="origin", values=[0]), validate_motion=dict(segments=2)),
            "invalid_target",
        ),
        (dict(maximum_span=0.1), "invalid_limits"),
        (dict(response=dict(parameter="origin", values=[0]), maximum_span=-1), "invalid_limits"),
        (
            dict(
                response=dict(parameter="origin", values=[0]),
                dimensions=dict(origin=dict(minus_mm=0.1, plus_mm=0.1)),
            ),
            "conflicting_input",
        ),
        (dict(response=dict(joint="slide", values=[0], transform="x+1")), "unknown_field"),
    ],
)
def test_invalid_study_inputs_are_rejected(fields, code):
    with pytest.raises(ModelError) as err:
        operating_envelope(design(), policy(), study(**fields))
    assert err.value.code == code


def test_grid_and_validation_budgets_are_checked_before_build(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("built a specimen")

    monkeypatch.setattr(project, "materialize", forbidden)
    doc = design()
    dims = {f"d{i}": dict(minus_mm=0.1, plus_mm=0.1) for i in range(13)}
    doc["parameters"].update(dict.fromkeys(dims, 1))
    grid = dict(joint="stop", start=-3, end=3, segments=200)
    for spec in (
        study(dimensions=dims),
        study(drive=grid, response={**grid, "joint": "slide"}),
        study(
            drive=grid,
            response=dict(joint="slide", values=[-2, 2]),
            validate_motion=dict(segments=2, refine=12),
        ),
    ):
        with pytest.raises(ModelError) as error:
            operating_envelope(doc, policy(), spec)
        assert error.value.code == "resource_limit"


def test_guide_example_and_missing_path_measurement(monkeypatch):
    spec = study(
        drive={"joint": "stop", "values": [0, 3]},
        response={"joint": "slide", "start": -4, "end": 4, "segments": 8},
        validate_motion={"segments": 1, "refine": 4},
    )
    report = operating_envelope(assembly(), policy(), spec)
    first, second = report["cases"][0]["drives"]
    assert report["status"] == "pass"
    assert first["widest_bounded_span"] == 2 and second["widest_bounded_span"] == 8
    original = Assembly.report

    def interrupted(self, requirements, *, positions):
        if requirements["checks"][0]["kind"] == "path":
            raise KernelError("measurement_lost", "injected")
        return original(self, requirements, positions=positions)

    monkeypatch.setattr(Assembly, "report", interrupted)
    row = scan([2, 3], validate_motion={"segments": 1})
    assert row["status"] == "unknown" and row["sampled_status"] == "pass"
    assert row["unmeasured_intervals"] == [{"start": 2, "end": 3}]
    assert row["runs"][0]["motion"]["error"]["code"] == "measurement_lost"


def test_motion_validation_rejects_path_and_audit_policies():
    spec = study(response=dict(joint="slide", values=[-4, 4]), validate_motion=dict(segments=1))
    req = policy()
    req["checks"][0].update(kind="path", start={"slide": -4}, end={"slide": 4}, segments=2)
    with pytest.raises(ModelError) as error:
        operating_envelope(assembly(), req, spec)
    assert error.value.code == "unsupported_check"
    with pytest.raises(ModelError):
        operating_envelope(assembly(), {"schema": "os-mech/audit/1", "units": "mm"}, spec)


def test_thermal_range_joint_defaults_and_unresolvable_offsets():
    spec = study(
        drive=dict(joint="stop", values=[3]),
        dimensions={"width": dict(minus_mm=0, plus_mm=0, material="stock")},
        materials={"stock": dict(alpha_ppm_per_k=1000)},
        temperature=dict(reference_c=20, minimum_c=10, maximum_c=30),
        deviations=[dict(id="too_fine", parameters={"width": 1e-25})],
    )
    report = operating_envelope(design(), policy(), spec)
    assert [c["temperature_c"] for c in report["cases"][::2]] == [20, 10, 30]
    assert [c["overrides"].get("width", 1) for c in report["cases"][::2]] == [1, 0.99, 1.01]
    assert report["trial_counts"] == {"pass": 3, "fail": 0, "unknown": 0, "error": 3}
    assert report["cases"][1]["drives"][0]["samples"][0]["report"]["error"]["code"] == "precision"


def signed_width(value, divisor):
    doc = design()
    angle = dict(op="atan2", args=["$y", -1])
    doc["parameters"].update(
        y=value, width=dict(op="add", args=[2, dict(op="div", args=[angle, divisor])])
    )
    return doc


def test_signed_zero_cannot_select_a_stale_follower():
    from os_mech import run_stations

    doc = signed_width(0.0, 360)
    doc["parameters"]["origin"] = 2.1
    plan = dict(
        schema="os-mech/stations/1",
        units="mm",
        always={"requirements": policy()},
        configurations={
            "negative": dict(at={"parameters": {"y": -0.0}}, parts={"bar": part(1.5)}),
            "positive": dict(at={"parameters": {"y": 0.0}}, parts={"bar": part(2.5)}),
        },
        stations=[
            dict(id="first", configuration="negative", overrides={"y": -0.0}),
            dict(id="stale", configuration="negative", overrides={"y": 0.0}),
            dict(id="new", configuration="positive", overrides={"y": 0.0}),
        ],
    )
    result = run_stations(doc, json.loads(json.dumps(plan)))
    first, stale, current = result["stations"]
    assert first["status"] == "pass"
    assert stale["reason"] == "configuration_mismatch" and not stale["checks"]
    assert current["status"] == "fail" and current["reason"] == "check_fail"


@pytest.mark.parametrize("dimension", [True, False])
def test_zero_variation_keeps_signed_nominal_branch(dimension):
    doc = signed_width(-0.0, -360)
    doc["parameters"]["origin"] = 2.9
    if dimension:
        inputs = study(
            dimensions={"y": dict(minus_mm=0, plus_mm=0), "origin": dict(minus_mm=0.7, plus_mm=0.7)}
        )
    else:
        inputs = study(
            deviations=[dict(id="biased", parameters={"y": 0.0}, positions={"slide": -0.7})]
        )
    result = operating_envelope(doc, policy(), inputs)
    assert result["status"] == "fail"
    for case in result["cases"]:
        sample = case["drives"][0]["samples"][0]
        assert sample["report"]["project"]["parameters"]["width"] == 2.5
