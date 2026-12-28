"""Virtual shop-floor regression cases. All dimensions are illustrative."""

import json
from math import pi
from pathlib import Path

import pytest

from os_mech import Assembly, ModelError, audit, build, check_tool, evaluate, loads, plan_assembly


def read(name):
    return loads(
        (Path(__file__).parents[1] / "examples" / (name + ".json")).read_text(encoding="utf8")
    )


def one(f):
    return dict(schema="os-mech/design/1", units="mm", features=[f], result=f["id"])


def box(o, s):
    return one(dict(id="solid", op="box", origin=o, size=s))


def policy(**kw):
    return dict(schema="os-mech/audit/1", units="mm", **kw)


def row(report, kind):
    json.dumps(report, allow_nan=False)
    return next(r for r in report["checks"] if r["kind"] == kind)


def test_protect_the_unspecified_fastener_with_fixed_solid():
    bracket = read("bracket")
    original = read("mount")
    criteria = policy(
        requirements=original,
        regions=[
            dict(
                id="screw",
                kind="keep_empty",
                minimum_mm=0.05,
                region=one(
                    dict(id="tip", op="cylinder", origin=[-21, -8, -1], radius=1.9, height=11)
                ),
            )
        ],
    )
    good = evaluate(bracket, criteria)
    assert good["status"] == "pass"
    assert good["declared_checks"] == 3
    drill = next(f for f in bracket["features"] if f["id"] == "drill")
    drill["origin"][0] += 5
    assert build(bracket).report(original)["status"] == "pass"
    result = evaluate(bracket, criteria)
    assert result["status"] == "fail"
    witness = row(result, "keep_empty")["instances"][0]
    assert witness["interference_mm3"] == pytest.approx(pi * 1.9**2 * 6)
    assert good["requirements_id"] == result["requirements_id"]
    assert good["subject_id"] != result["subject_id"]


def test_move_beyond_the_manually_supplied_wall_probes():
    body = read("housing")
    body["features"] += [
        dict(id="pocket", op="cylinder", origin=[27, 17, 0.5], radius=2, height=6),
        dict(id="milled", op="cut", left=body["result"], right="pocket"),
    ]
    body["result"] = "milled"
    criteria = read("rules/production")
    assert build(body, overrides={"wall": 3}).report(criteria)["status"] == "pass"
    result = audit(
        body, policy(requirements=criteria, screen={"minimum_wall_mm": 2.5}), overrides={"wall": 3}
    )
    probe = row(result, "sampled_walls")
    assert probe["status"] == result["status"] == "fail"
    assert probe["thinnest"]["thickness_mm"] == pytest.approx(0.5)
    assert "global_walls" in result["coverage"]["unchecked"]
    survey = audit(body, overrides={"wall": 3})
    evidence = row(survey, "sampled_walls")
    assert evidence["thinnest"]["thickness_mm"] == pytest.approx(0.5)
    assert evidence["status"] == "not_run" and evidence["minimum_mm"] is None
    assert "sampled_walls" in survey["coverage"]["unchecked"]
    assert "solid_validity" in survey["coverage"]["evaluated"]


def test_screen_does_not_claim_global_thickness_or_hide_truncation():
    p = box([0, 0, 0], [10, 10, 8])
    report = audit(
        p, policy(screen={"minimum_wall_mm": 1.25}, required=["sampled_walls", "global_walls"])
    )
    assert report["status"] == "unknown"
    assert report["coverage"]["required_missing"] == ["global_walls"]
    assert report["coverage"]["sampled"] == ["sampled_walls"]
    probe = row(audit(p, policy(screen={"minimum_wall_mm": 1.25, "budget": 1})), "sampled_walls")
    assert probe["truncated"] and probe["status"] == "unknown"
    assert probe["lines"] == 1
    edges = row(audit(p, policy(screen={"minimum_edge_mm": 9})), "small_edges")
    assert edges["status"] == "fail"
    assert len(edges["violations"]) == 4


def test_closed_cavity_gets_a_location_and_an_explicit_decision():
    d = box([0, 0, 0], [8, 8, 8])
    d["features"] += [
        dict(id="void", op="box", origin=[2, 2, 2], size=[3, 3, 3]),
        dict(id="skin", op="cut", left="solid", right="void"),
    ]
    d["result"] = "skin"
    assert audit(d)["status"] == "unknown"
    bad = audit(d, policy(screen={"sealed": "forbid"}))
    assert row(bad, "sealed_cavities")["bounds_mm"][0]["min"] == pytest.approx([2, 2, 2])
    assert bad["status"] == "fail"
    assert audit(d, policy(screen={"sealed": "allow"}))["status"] == "pass"


def blocked():
    d = read("barrel")
    d["parts"]["extra"] = box([-16, -16, -1.4], [32, 32, 0.8])
    d["instances"].append(dict(id="base", part="extra"))
    return d


def test_every_instance_is_swept_including_an_unlisted_base():
    d = blocked()
    req = read("insertion")
    del req["checks"][1]
    assert Assembly(d).report(req)["status"] == "pass"
    result = audit(d, policy(requirements=req))
    assert row(result, "static_pairs")["status"] == "pass"
    assert "keepouts" in result["coverage"]["unchecked"]
    path = row(result, "path_pairs")
    assert path["status"] == result["status"] == "fail"
    collision = path["witnesses"][0]
    assert (collision["left"], collision["right"]) == ("base", "ring")
    assert collision["witness"]["t"] == 0.25
    assert collision["witness"]["interference_mm3"] == pytest.approx(32 * pi * 0.4)


def test_path_scope_disallows_undersampling_and_marks_failure():
    path = dict(id="path", start={"ring": -4}, end={"ring": 8}, segments=1, refine=0)
    result = audit(blocked(), policy(paths=[path], required=["path_pairs"]))
    assert result["status"] == "unknown"
    assert result["coverage"]["required_missing"] == ["path_pairs"]
    assert row(result, "path_pairs")["witnesses"][0]["unresolved"]
    path["refine"] = 5
    assert audit(blocked(), policy(paths=[path]))["status"] == "fail"


def linear(xs):
    return dict(
        schema="os-mech/assembly/1",
        units="mm",
        parts={f"p{i}": box([x, 0, 0], [2, 2, 2]) for i, x in enumerate(xs)},
        instances=[dict(id=f"a{i}", part=f"p{i}") for i in range(len(xs))],
    )


def test_narrow_phase_budget_and_explicit_contact_never_excuse_overlap():
    contact = {"left": "a1", "right": "a0", "reason": "locating stop"}
    assert audit(linear([0, 2]))["status"] == "unknown"
    result = audit(linear([0, 2]), policy(minimum_mm=0.3, contacts=[contact]))
    assert result["status"] == "pass"
    assert row(result, "static_pairs")["witnesses"][0]["reason"] == "nominal_contact_allowed"
    assert audit(linear([0, 1.9]), policy(contacts=[contact]))["status"] == "fail"
    r = row(audit(linear([0, 2, 4]), policy(max_pairs=1, contacts=[contact])), "static_pairs")
    assert r["status"] == "unknown" and r["reason"] == "pair_budget"
    assert r["narrow_count"] == 1 and not r["complete"]
    with pytest.raises(ModelError):
        audit(linear([0, 2]), policy(contacts=[contact, contact]))


def test_region_volume_controls_are_directional_and_world_aligned():
    d = linear([0, 4])
    keep = dict(id="stock", kind="keep_material", region=box([4, 0, 0], [2, 2, 1]), instance="a1")
    inside = dict(id="boundary", kind="inside", region=box([-1, -1, -1], [7, 4, 4]))
    allowed = policy(regions=[keep, inside], required=["material", "extent"])
    assert audit(d, allowed)["status"] == "pass"
    keep["region"] = box([4, 0, 0], [3, 2, 1])
    inside["region"] = box([-1, -1, -1], [6, 4, 4])
    bad = audit(d, allowed)
    assert bad["status"] == "fail"
    assert row(bad, "keep_material")["instances"][0]["outside_mm3"] == pytest.approx(2)
    assert row(bad, "inside")["instances"][-1]["outside_mm3"] == pytest.approx(4)
    del keep["instance"]
    with pytest.raises(ModelError):
        audit(d, allowed)


def test_tool_handle_swing_hits_at_midpoint_only():
    obstacle = box([-1, 5, 0], [2, 2, 3])
    wrench = dict(
        id="wrench",
        design=box([0, -1, 1], [10, 2, 1]),
        approach=dict(offset=[0, 0, 0], angle_deg=180),
    )
    result = row(audit(obstacle, policy(tools=[wrench])), "tool_access")
    assert result["status"] == "fail"
    assert result["pairs"][0]["witness"]["t"] == 0.5
    assert result["pairs"][0]["witness"]["interference_mm3"] == pytest.approx(4)
    assert check_tool(obstacle, {**wrench, "approach": [0, 0, 6]})["status"] == "pass"
    assert check_tool(obstacle, {**wrench, "segments": 1, "refine": 0})["status"] == "unknown"
    with pytest.raises(ModelError):
        check_tool(obstacle, {**wrench, "approach": [0, 0, 0]})


def test_order_search_selects_clear_approach_or_reports_blockers():
    d = read("barrel")
    lip = plan_assembly(d, {"approaches": {"ring": [[0, 0, 20]]}})
    assert lip["status"] == "fail" and lip["order"] == []
    assert "housing" in lip["blockers"][0]["blocked_by"]
    choose = policy(
        sequence={"approaches": {"ring": [[0, 0, 20], [0, 0, -12]]}}, required=["assembly_sequence"]
    )
    sequence = row(audit(d, choose), "assembly_sequence")
    assert sequence["status"] == "pass"
    assert sequence["order"][0]["approach"]["offset"] == [0, 0, -12]
    assert sequence["fixed"] == ["housing"]
    assert sequence["order"][0]["checked"]["housing"]["lower_bound_mm"] > 0
    assert row(audit(blocked(), choose), "assembly_sequence")["status"] == "fail"


def test_order_evidence_depends_on_the_remaining_bodies():
    doc = linear([0, 4, 8])
    settings = {"approaches": {"a0": [[12, 0, 0]], "a1": [[12, 0, 0]], "a2": [[12, 0, 0]]}}
    result = plan_assembly(doc, settings)
    assert result["status"] == "pass"
    assert [r["instance"] for r in result["order"]] == ["a0", "a1", "a2"]
    assert plan_assembly(doc, {**settings, "max_checks": 1})["reason"] == "path_budget"
    with pytest.raises(ModelError):
        plan_assembly(doc, {"approaches": {"a1": []}})


@pytest.mark.parametrize(
    "kw",
    [
        dict(screen={"grid": 12}),
        dict(screen={"sealed": True}),
        dict(required=["safety"]),
        dict(minimum_mm=-1),
        dict(required=["material", "material"]),
        dict(tools=[]),
        dict(
            regions=[
                dict(id="region", kind="inside", instance="missing", region=box([0] * 3, [2] * 3))
            ]
        ),
        dict(sequence={"approaches": {"ring": [dict(offset=[1] * 3, axis=[1, 0, 1])]}}),
    ],
)
def test_model_validation(kw):
    with pytest.raises(ModelError):
        audit(read("barrel"), policy(**kw))


def test_diameters_and_axes_alone_do_not_establish_engagement():
    d = read("barrel")

    def cylinder(r, side):
        return dict(type="cylinder", point=[0, 0, 0], axis=[0, 0, 1], side=side, radius=r)

    d["parts"]["retainer"]["datums"] = {"od": cylinder(9, "outer")}
    d["parts"]["housing"]["datums"] = {"id": cylinder(10, "inner")}
    m = dict(
        id="engage",
        relation="axes",
        left=dict(instance="housing", datum="id"),
        right=dict(instance="ring", datum="od"),
        stations_mm=[[0, 0, 8.5], [0, 0, 9.5]],
        trim_mm=0.0001,
        maximum_mm=0.02,
        tolerance_deg=0.01,
        diametral_mm=[1.9, 2.1],
    )
    check = policy(mates=[m], required=["mates"])
    good = audit(d, check)
    assert good["status"] == "pass" and "mates" in good["coverage"]["sampled"]
    away = audit(d, check, positions={"ring": 22})
    assert row(away, "static_pairs")["status"] == "pass"
    assert away["status"] == "fail"
    assert row(away, "mate")["violations"] == ["trim[0]", "trim[1]"]
    d["instances"][1]["frame"] = dict(origin=[0.03, 0, 0], x=[1, 0, 0], z=[0, 0, 1])
    bad = row(audit(d, check), "mate")
    assert bad["measurements"][1]["axis_offset_mm"] == pytest.approx(0.03)
    assert bad["violations"] == ["separation[0]", "separation[1]"]
    m["diametral_mm"] = [1, 1.95]
    assert "diametral_clearance" in row(audit(d, check), "mate")["violations"]
    m["left"]["datum"] = "none"
    assert row(audit(d, check), "mate")["reason"] == "unresolved_mate"
    m["diametral_mm"] = [4, 2]
    with pytest.raises(ModelError):
        audit(d, check)


def test_measured_face_seats_orientation_and_gap():
    d = linear([0, 2.5])

    def plane(x, normal):
        return dict(type="plane", point=[x, 0, 0], normal=normal)

    d["parts"]["p0"]["datums"] = {"seat": plane(2, [1, 0, 0])}
    d["parts"]["p1"]["datums"] = {"face": plane(2.5, [-1, 0, 0]), "side": plane(3, [0, -1, 0])}
    m = dict(
        id="opposed",
        relation="seats",
        left=dict(instance="a0", datum="seat"),
        right=dict(instance="a1", datum="face"),
        stations_mm=[[2, 1, 1]],
        trim_mm=1e-5,
        tolerance_deg=0.001,
        gap_mm=[0.45, 0.55],
    )
    direction = dict(
        id="side",
        left=m["left"],
        right=dict(instance="a1", datum="side"),
        relation="perpendicular",
        tolerance_deg=0.001,
    )
    rules = policy(mates=[m, direction])
    assert audit(d, rules)["status"] == "pass"
    m["gap_mm"] = [0, 0.2]
    bad = row(audit(d, rules), "mate")
    assert bad["status"] == "fail"
    assert bad["measurements"][0]["signed_gap_mm"] == pytest.approx(0.5)
    direction["relation"] = "parallel"
    assert audit(d, policy(mates=[direction]))["status"] == "fail"


def test_no_actual_pair_or_occurrence_cannot_fulfill_required_scope():
    doc = read("barrel")
    doc["instances"] = doc["instances"][1:]
    doc["parts"]["orphan"] = read("bracket")
    required = ["static_pairs", "path_pairs", "assembly_sequence", "interfaces"]
    rules = policy(
        required=required,
        part_requirements={"orphan": read("mount")},
        sequence={"approaches": {"ring": [[0, 0, -12]]}},
        paths=[dict(id="open", start={"ring": -4}, end={"ring": 8}, segments=4)],
    )
    result = audit(doc, rules)
    assert result["status"] == "unknown"
    assert result["coverage"]["required_missing"] == sorted(required)
    assert result["coverage"]["unused_definitions"] == ["housing", "orphan"]
