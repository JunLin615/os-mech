"""Independent acceptance, inverse queries and bounded physical repairs on real solids."""

import json
from copy import deepcopy
from math import pi
from pathlib import Path

import pytest

from os_mech import ModelError, evaluate, loads
from os_mech.diagnosis import diagnose, sensitivity
from os_mech.optimization import optimize
from os_mech.repair import repair


def example(key):
    return loads(
        (Path(__file__).parents[1] / "examples" / (key + ".json")).read_text(encoding="utf8")
    )


def box(origin, size):
    return dict(
        schema="os-mech/design/1",
        units="mm",
        result="solid",
        features=[dict(id="solid", op="box", origin=origin, size=size)],
    )


def stock():
    return {
        **box(["$offset", 0, 0], ["$span", 2, "$height"]),
        "parameters": {"offset": 0, "span": 10, "height": 2, "unused": 1},
    }


def clearance(minimum=0.5, start=10.2):
    return dict(
        id="stop", kind="clearance", against=box([start, 0, 0], [2] * 3), minimum_mm=minimum
    )


def criteria(*checks):
    return dict(schema="os-mech/requirements/1", units="mm", checks=list(checks or [clearance()]))


def audit(**options):
    return dict(schema="os-mech/audit/1", units="mm", **options)


def study(variables, **options):
    return dict(schema="os-mech/repair/1", units="mm", variables=variables, **options)


def grid(*points):
    return {"values": list(points)}


def test_incomplete_wall_evidence_cannot_select_a_winning_candidate():
    part = box([0, 0, 0], [20, 20, "$height"])
    part["parameters"] = {"height": 5}
    part["features"].extend(
        [
            dict(id="drill", op="cylinder", origin=[7, 5, -1], radius=2, height=10),
            dict(id="port", op="cut", left="solid", right="drill"),
        ]
    )
    part["result"] = "port"
    metric = {"kind": "sampled_walls", "metric": "thinnest_sample_mm"}
    search = study({"height": grid(5, 6)})
    for fn, spec in [
        (repair, {"target": {**metric, "minimum": 1}}),
        (optimize, {"objectives": [{**metric, "sense": "max"}]}),
    ]:
        result = fn(part, audit(), {**search, **spec})
        assert result["status"] != "pass" and result["best"] is None
        row = next(
            r for r in result["baseline"]["report"]["checks"] if r["kind"] == "sampled_walls"
        )
        assert row["thinnest"] and row["measurement_status"] == "unknown"


def trial(result, **point):
    return next(r for r in result["candidates"] if r["point"] == point)


def driver(result, name):
    return next(d for d in result["drivers"] if d["name"] == name)


def test_real_example_exact_material_and_replay():
    plate, fixed, task = map(example, ("plate", "shaft", "repair"))
    snapshot = deepcopy([plate, fixed, task])
    result = repair(plate, fixed, task, overrides={"bore": 10.7})
    best = result["best"]
    assert result["status"] == best["status"] == "pass"
    assert best["overrides"] == {"bore": 11}
    assert best["report"]["checks"][0]["gap_mm"] == pytest.approx(0.5)
    assert best["cost"]["bounds_change_mm"] == 0
    assert best["cost"]["material_change_mm3"] == pytest.approx(6 * pi * (11**2 - 10.7**2))
    impact = best["impact"]["parts"][0]
    assert impact["volume_mm3"]["added"] == 0
    assert impact["affected_features"][0] == "tool"
    assert result["search"]["exhaustive"] and result["search"]["evaluations"] == 6
    assert (
        result["requirements_id"]
        == evaluate(plate, fixed, overrides=best["overrides"])["requirements_id"]
    )
    assert [plate, fixed, task] == snapshot
    json.dumps(result, allow_nan=False)


def test_changed_input_interference_isolated_by_reversal():
    current = stock()
    current["parameters"]["span"] = 9.5
    result = diagnose(current, criteria(), overrides={"span": 11, "unused": 8})
    assert result["status"] == "fail"
    assert result["baseline"]["report"]["checks"][0]["interference_mm3"] == pytest.approx(3.2)
    finding = result["findings"][0]
    assert finding["reason"] == "interference"
    (suspect,) = finding["possible_drivers"]
    assert suspect["input"] == "span"
    assert suspect["entry_features"][0]["feature"] == "solid"
    assert suspect["restored_check_at"] == [result["best"]["id"]]
    assert result["best"]["overrides"] == {"span": 9.5, "unused": 8}
    assert result["changed_inputs"]["span"] == {"before": 9.5, "after": 11}
    assert result["search"]["evaluations"] == 3
    structural = diagnose(current, criteria())
    assert structural["status"] == "pass"
    assert not structural["search"]["exhaustive"]


def test_measured_secant_and_inactive_control_under_fixed_overrides():
    part = stock()
    part["parameters"].update(half=5, span={"op": "mul", "args": [2, "$half"]})
    task = study(
        {"half": {"min": 4.5, "max": 5.1, "probe": 0.02}, "unused": grid(0, 1, 2)},
        target={"check": "stop", "metric": "gap_mm", "increase_by": 0.3},
        budget=12,
    )
    result = sensitivity(part, criteria(), task, overrides={"height": 3})
    assert result["status"] == "pass"
    assert result["best"]["overrides"] == pytest.approx({"height": 3, "half": 4.85})
    assert result["best"]["method"] == "secant"
    active = driver(result, "half")
    assert active["features"][0]["feature"] == "solid"
    for name, expected in (("half", -2), ("unused", 0)):
        sample = driver(result, name)["trials"][0]
        slope = next(x for x in sample["effects"] if x["metric"] == "gap_mm")
        assert slope["per_input"] == pytest.approx(expected)
    assert driver(result, "unused")["passing_values"] == []
    assert result["search"]["evaluations"] == 12
    assert not result["search"]["exhaustive"]


def test_protected_interface_immutable_regression_and_bounding_envelope():
    part = stock()
    plane = dict(type="plane", point=[0, 0, 0], normal=[-1, 0, 0])
    part["datums"] = {"seat": {**plane, "point": ["$offset", 0, 0]}}
    fixed = criteria(
        clearance(),
        dict(
            id="mount",
            kind="interface",
            datum="seat",
            expect=plane,
            tolerance_mm=1e-6,
            tolerance_deg=1e-6,
        ),
    )
    options = study({"offset": grid(-0.3, 0), "span": grid(10, 9.7)})
    answer = repair(part, fixed, options)
    assert answer["best"]["overrides"] == {"span": 9.7}
    moved = trial(answer, offset=-0.3, span=10)
    assert moved["report"]["checks"][0]["status"] == "pass"
    assert moved["report"]["checks"][1]["reason"] == "support_mismatch"
    assert driver(answer, "offset")["trials"][0]["regressions"][0]["id"] == "mount"
    assert moved["cost"]["bounds_change_mm"] == pytest.approx(0.3)
    blocked = repair(part, fixed, {**options, "preserve_bounds_mm": 0.25})
    assert blocked["status"] == "fail" and blocked["best"] is None
    assert trial(blocked, offset=0, span=9.7)["gates"]["bounds"] == "fail"


def test_regional_clearance_verified_against_retained_stock():
    keepout = dict(
        id="fixture", kind="keep_empty", region=box([10.2, 0, 0], [2] * 3), minimum_mm=0.5
    )
    pad = dict(id="pad", kind="keep_material", region=box([9.5, 0, 0], [0.2, 2, 2]))
    fixed = audit(regions=[keepout, pad], required=["keepouts", "material"])
    task = study(
        {"span": grid(10, 9.7, 9.6)},
        target={"check": "fixture", "metric": "gap_mm", "increase_by": 0.3},
    )
    result = repair(stock(), fixed, task)
    assert result["best"]["point"] == {"span": 9.7}
    assert result["best"]["target"]["value"] == pytest.approx(0.5)
    removed = trial(result, span=9.6)
    assert removed["target"]["status"] == "pass"
    assert removed["status"] == "fail"
    assert any(
        change.get("id") == "pad" and change["after"] == "fail"
        for change in removed["check_changes"]
    )
    assert next(
        m for m in removed["metrics"] if m.get("check") == "pad" and m.get("instance") == "part"
    )["value"] == pytest.approx(0.4)


def test_relative_goal_refuses_to_compare_an_unresolved_contact():
    fixed = criteria(clearance(0, 10))
    task = study(
        {"span": grid(10, 9.5)}, target={"check": "stop", "metric": "gap_mm", "increase_by": 0.2}
    )
    result = repair(stock(), fixed, task)
    assert result["baseline"]["report"]["checks"][0]["reason"] == "unresolved_contact"
    assert result["status"] == "unknown" and result["best"] is None
    assert result["candidates"][0]["target"]["minimum"] is None
    assert result["candidates"][0]["report"]["status"] == "pass"
    task["target"] = {"check": "stop", "metric": "gap_mm", "minimum": 0.2}
    assert repair(stock(), fixed, task)["best"]["overrides"] == {"span": 9.5}


def test_missing_required_scope_unknown_finite_and_limited_cases():
    fixed = audit(required=["loads"])
    answer = repair(stock(), fixed, study({"span": grid(9, 10)}))
    assert answer["status"] == "unknown" and answer["best"] is None
    assert answer["findings"][0]["scope"] == "loads"
    failed = repair(stock(), criteria(), study({"span": grid(10, 10.1)}))
    assert failed["status"] == "fail" and failed["search"]["exhaustive"]
    limited = repair(stock(), criteria(), study({"span": grid(10, 10.1, 10.2)}, budget=2))
    assert limited["status"] == "unknown" and not limited["search"]["exhaustive"]
    invalid = repair(stock(), criteria(), study({"span": grid(0, 10)}))
    assert invalid["status"] == "unknown"
    assert invalid["candidates"][0]["status"] == "error"
    assert invalid["candidates"][0]["error"]["path"].endswith("size[0]")


def test_unchanged_point_never_forced_to_move_unless_out_of_domain():
    fixed = criteria(clearance(0.1))
    unchanged = repair(stock(), fixed, study({"span": grid(9, 10)}))
    assert unchanged["search"]["evaluations"] == 1 and unchanged["search"]["stop"] == "unchanged"
    assert unchanged["best"]["cost"]["material_change_mm3"] == 0
    assert unchanged["best"]["overrides"] == {}
    moved = repair(stock(), fixed, study({"span": grid(9)}))
    assert moved["best"]["overrides"] == {"span": 9}
    assert not moved["baseline"]["in_domain"]


def test_nominal_and_robust_candidates_differ_even_with_passing_corner_requirements():
    task = study(
        {"span": grid(10, 9.7, 9.65, 9.6)},
        target={"check": "stop", "metric": "gap_mm", "minimum": 0.55},
    )
    fixed = criteria()
    assert repair(stock(), fixed, task)["best"]["overrides"] == {"span": 9.65}
    task["robustness"] = dict(
        schema="os-mech/variation/1",
        units="mm",
        dimensions={"span": {"minus_mm": 0.05, "plus_mm": 0.05}},
        samples=2,
        seed=7,
    )
    result = repair(stock(), fixed, task)
    assert result["best"]["overrides"] == {"span": 9.6}
    weak = trial(result, span=9.65)
    assert weak["robustness"]["status"] == "pass"
    assert weak["gates"]["case_guards"] == "fail"
    assert weak["case_guards"][1]["target"]["value"] == pytest.approx(0.5)
    assert result["search"]["variation_cases"] == 12
    tighter = repair(stock(), fixed, {**task, "preserve_bounds_mm": 0.41})
    assert tighter["best"] is None
    assert any(g["bounds_change_mm"] > 0.41 for g in trial(tighter, span=9.6)["case_guards"])


def test_mixed_controls_fix_wall_and_clearance_together():
    wall = dict(
        kind="wall", id="web", start=[1, 1, -1], end=[1, 1, 4], interval_count=1, minimum_mm=2.5
    )
    task = study({"height": grid(2, 2.5), "span": {"min": 9.6, "max": 10}}, budget=25)
    result = repair(stock(), criteria(clearance(), wall), task)
    assert result["best"]["overrides"] == pytest.approx({"height": 2.5, "span": 9.7}, abs=0.002)
    assert all(d["passing_values"] == [] for d in result["drivers"])
    assert result["best"]["cost"]["changed_inputs"] == 2
    assert result["best"]["report"]["checks"][1]["minimum_observed_mm"] == pytest.approx(2.5)
    assert not result["search"]["exhaustive"]


def test_objective_order_frontier_and_no_rejected_candidate():
    fixed = criteria(clearance(0.1))
    task = study(
        {"span": grid(9.5, 9.9, 10, 10.2)},
        objectives=[
            {"metric": "gap_mm", "check": "stop", "sense": "max"},
            {"metric": "material_change_mm3", "sense": "min"},
        ],
    )
    answer = optimize(stock(), fixed, task)
    assert answer["best"]["point"] == {"span": 9.5}
    assert len(answer["pareto"]) == 3
    assert trial(answer, span=10.2)["id"] not in answer["pareto"]
    task["objectives"].reverse()
    assert optimize(stock(), fixed, task)["best"]["id"] == 0


def assembled():
    body = box([0, 0, 0], [{"$": "width"}, 2, 2])
    body["datums"] = {
        "start": dict(type="plane", point=[0, 0, 0], normal=[-1, 0, 0]),
        "end": dict(type="plane", point=[{"$": "width"}, 0, 0], normal=[1, 0, 0]),
    }
    node = dict(
        id="slider",
        part="block",
        frame=dict(origin=[{"$": "pitch"}, 0, 0], x=[1, 0, 0], z=[0, 0, 1]),
        joint=dict(type="prismatic", axis=[1, 0, 0], limits=[-1, 1], value={"$": "rest"}),
    )
    return dict(
        schema="os-mech/project/1",
        units="mm",
        parameters={"pitch": 2.1, "width": 2, "rest": 0},
        model=dict(
            schema="os-mech/assembly/1",
            units="mm",
            parts={"block": body},
            instances=[dict(id="base", part="block"), node],
        ),
    )


def pair():
    return dict(
        schema="os-mech/assembly-requirements/1",
        units="mm",
        checks=[dict(id="gap", kind="clearance", left="base", right="slider", minimum_mm=0.5)],
    )


def test_pose_frozen_placement_and_shared_definition_costs():
    data = assembled()
    task = study(
        {"pitch": grid(2.1, 2.4), "width": grid(1.7, 2)},
        target={"metric": "gap_mm", "check": "gap", "increase_by": 0.3},
    )
    answer = repair(data, pair(), task, positions={"slider": 0.1})
    best = answer["best"]
    assert best["overrides"] == {"pitch": 2.4}
    assert best["cost"]["material_change_mm3"] == 0
    assert best["impact"]["instances"][0]["placement_changed"]
    assert best["report"]["positions"] == answer["positions"] == {"slider": 0.1}
    assert best["report"]["checks"][0]["gap_mm"] == pytest.approx(0.5)
    assert answer["findings"][0]["instances"] == ["base", "slider"]
    assert driver(answer, "pitch")["placements"] == ["slider"]
    resized = trial(answer, width=1.7, pitch=2.1)
    assert resized["cost"]["material_change_mm3"] == pytest.approx(2 * 2 * 2 * 0.3)
    assert len(resized["impact"]["instances"]) == 2
    pinned = repair(data, pair(), study({"rest": grid(0, 1)}))
    assert pinned["status"] == "fail" and pinned["positions"] == {"slider": 0}
    assert pinned["candidates"][0]["report"]["checks"][0]["gap_mm"] == pytest.approx(0.1)


def seat():
    return dict(
        id="seat",
        relation="seats",
        left=dict(instance="base", datum="end"),
        right=dict(instance="slider", datum="start"),
        tolerance_deg=1e-5,
        stations_mm=[[2, 1, 1]],
        trim_mm=1e-5,
        gap_mm=[0, 0.55],
    )


def test_explicit_mate_and_world_region_may_veto_pair_clearance():
    limit = audit(
        requirements=pair(),
        mates=[seat()],
        required=["static_pairs", "mates"],
        regions=[
            dict(
                id="keepout",
                kind="keep_empty",
                instance="slider",
                region=box([5, 0, 0], [1, 2, 2]),
                minimum_mm=0.1,
            )
        ],
    )
    task = study(
        {"pitch": grid(2.1, 2.5, 2.7, 3)},
        target={"check": "seat", "metric": "signed_gap_mm", "minimum": 0.5},
    )
    answer = repair(assembled(), limit, task)
    assert answer["best"]["overrides"] == {"pitch": 2.5}
    assert answer["best"]["target"]["value"] == pytest.approx(0.5)
    veto = trial(answer, pitch=2.7)
    assert veto["status"] == "fail" and veto["target"]["status"] == "pass"
    assert any(c.get("id") == "seat" and c["after"] == "fail" for c in veto["check_changes"])
    assert trial(answer, pitch=3)["report"]["checks"][-1]["status"] == "fail"
    task["target"] = {"check": "keepout", "metric": "gap_mm", "instance": "slider", "minimum": 0.5}
    measured = sensitivity(assembled(), limit, task)
    assert measured["best"]["target"]["value"] == pytest.approx(0.5)
    assert measured["best"]["point"] == {"pitch": 2.5}


def test_optimize_uses_measured_seat_gap_and_rejects_variation_at_both_ends():
    limit = audit(requirements=pair(), mates=[seat()], required=["mates", "static_pairs"])
    task = study(
        {"pitch": grid(2.1, 2.5, 2.52, 2.53, 2.55)},
        objectives=[{"check": "seat", "metric": "signed_gap_mm", "sense": "max"}],
        robustness={
            "schema": "os-mech/variation/1",
            "units": "mm",
            "dimensions": {"pitch": {"minus_mm": 0.015, "plus_mm": 0.015}},
        },
    )
    result = optimize(assembled(), limit, task)
    assert trial(result, pitch=2.5)["gates"]["robustness"] == "fail"
    assert trial(result, pitch=2.55)["gates"]["robustness"] == "fail"
    assert result["best"]["point"] == {"pitch": 2.53}
    observed = result["best"]["robustness"]["observed"]
    gap = next(item for item in observed if item["metric"]["field"] == "minimum_signed_gap_mm")
    assert gap["minimum"] == pytest.approx(0.515)
    assert gap["maximum"] == pytest.approx(0.545)
    assert result["drivers"][0]["passing_ranges"] == [
        {
            "min": 2.52,
            "max": 2.53,
            "observations": 2,
            "best_candidate": result["best"]["id"],
            "scope": "listed_values",
        }
    ]


def test_tiny_relative_target_cannot_pass_without_movement():
    fixed = criteria(clearance(0.1, 11))
    task = study(
        {"unused": grid(1, 2)}, target={"check": "stop", "metric": "gap_mm", "increase_by": 1e-13}
    )
    answer = repair(stock(), fixed, task)
    assert answer["status"] == "fail" and answer["best"] is None


def test_conservative_path_metrics_and_unnamed_pair_findings():
    motion = pair()
    motion["checks"][0].update(
        kind="path", start={"slider": 0}, end={"slider": 0.25}, segments=2, refine=3
    )
    task = study(
        {"pitch": grid(2.1, 2.8)},
        target={"check": "gap", "metric": "path_lower_bound_mm", "minimum": 0.5},
    )
    answer = repair(assembled(), motion, task)
    assert answer["best"]["target"]["value"] >= 0.5
    assert answer["baseline"]["target"]["value"] is None
    collision = diagnose(assembled(), audit(), overrides={"pitch": 1.8})
    assert collision["findings"][0]["kind"] == "static_pairs"
    assert collision["findings"][0]["instances"] == ["base", "slider"]
    assert collision["findings"][0]["possible_drivers"][0]["input"] == "pitch"


def test_repeated_part_requirements_must_be_disambiguated():
    data = assembled()
    data["model"]["parts"]["extra"] = box([0, 0, 0], [1, 1, 1])
    fixed = audit(part_requirements={"block": criteria(), "extra": criteria()})
    task = study({"width": grid(1, 2)}, target={"check": "stop", "metric": "gap_mm", "minimum": 1})
    with pytest.raises(ModelError) as exc:
        repair(data, fixed, task)
    assert exc.value.code == "ambiguous_metric"
    task["target"]["part"] = "block"
    assert repair(data, fixed, task)["best"]["target"]["value"] == pytest.approx(8.2)


@pytest.mark.parametrize(
    "patch",
    [
        {"schema": "os-mech/audit/1"},
        {"units": "cm"},
        {"variables": {}},
        {"variables": {"bogus": grid(1, 2)}},
        {"variables": {"derived": grid(1, 2)}},
        {"variables": {"span": grid(True, 2)}},
        {"variables": {"span": grid(1, 1)}},
        {"variables": {"span": {"min": 1, "max": 10, "step": 0.7}}},
        {"variables": {"span": {"min": 1, "max": 10, "step": 0.1, "probe": 0.2}}},
        {"variables": {"span": {"min": 1, "max": 10, "step": 0.00001}}},
        {"variables": {"span": {"min": 1, "max": float("inf")}}},
        {"variables": {"span": {"min": 1, "max": 2, "probe": -1}}},
        {"variables": {"span": {"values": [1, 2], "min": 0}}},
        {"target": None},
        {"target": {"check": "stop", "metric": "gap_mm", "increase_by": 0}},
        {"target": {"check": "stop", "metric": "minimum_mm", "minimum": 100}},
        {"target": {"check": "stop", "metric": "gap_mm", "minimum": 0, "maximum": 10}},
        {"target": {"check": "missing", "metric": "gap_mm", "minimum": 0.5}},
        {"target": {"metric": "gap_mm", "minimum": 0.5}},
        {"objectives": [{"metric": "volume_mm3", "sense": "largest"}]},
        {"objectives": [{"metric": "volume_mm3", "sense": "min"}] * 2},
        {"robustness": {}},
        {"requirements": {}},
        {"budget": False},
        {"budget": 257},
        {"preserve_bounds_mm": -1},
        {"preserve_bounds_mm": float("nan")},
    ],
)
def test_strict_rejection_before_search(patch):
    part = stock()
    part["parameters"]["derived"] = {"op": "mul", "args": ["$span", 2]}
    with pytest.raises(ModelError):
        repair(part, criteria(), {**study({"span": grid(10, 9.5)}), **patch})


def test_unbuildable_trial_does_not_poison_next_point_or_gain_a_pass():
    design = example("plate")
    task = study({"bore": grid(10.7, -1, 11, 100)})
    answer = optimize(design, example("shaft"), task, overrides={"bore": 10.7})
    assert answer["best"]["overrides"] == {"bore": 11}
    assert trial(answer, bore=100)["status"] == "unknown"
    assert trial(answer, bore=-1)["status"] == "error"
    assert answer["search"]["counts"] == {"pass": 1, "fail": 1, "unknown": 1, "error": 1}
    assert all(r.get("status") != "pass" for r in answer["candidates"] if "error" in r)
    json.dumps(answer, allow_nan=False)
