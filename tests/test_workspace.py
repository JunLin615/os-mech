import json
from copy import deepcopy
from math import pi
from pathlib import Path

import pytest

from os_mech import ModelError, change_impact, loads, merge_designs, propose, rollback, workspace
from os_mech._structural import reconcile


def read(name):
    return loads(
        (Path(__file__).parents[1] / "examples" / (name + ".json")).read_text(encoding="utf-8")
    )


def policy(**kw):
    return dict(schema="os-mech/audit/1", units="mm", **kw)


def stock():
    return dict(
        schema="os-mech/design/1",
        units="mm",
        result="plate",
        parameters={"left": 1, "right": 1, "thickness": 4},
        features=[
            dict(id="raw", op="box", origin=[0, 0, 0], size=[30, 10, "$thickness"]),
            dict(id="a", op="cylinder", origin=[5, 5, -1], radius="$left", height=8),
            dict(id="b", op="cylinder", origin=[25, 5, -1], radius="$right", height=8),
            dict(id="first", op="cut", left="raw", right="a"),
            dict(id="plate", op="cut", left="first", right="b"),
        ],
    )


def change(path, value):
    return dict(op="replace", path=path, value=value)


def edit(snapshot, name, value):
    return propose(snapshot, edits=[change(["parameters", name], value)])


def bar():
    cube = dict(
        schema="os-mech/design/1",
        units="mm",
        result="solid",
        features=[dict(id="solid", op="box", origin=[0, 0, 0], size=[2] * 3)],
    )

    def node(name, x):
        return dict(id=name, part="cube", frame=dict(origin=[x, 0, 0], x=[1, 0, 0], z=[0, 0, 1]))

    return dict(
        schema="os-mech/assembly/1",
        units="mm",
        parts={"cube": cube},
        instances=[node("a", 0), node("b", 12), node("c", 24)],
    )


def move(root, name, x):
    return propose(root, edits=[change(["instances", {"id": name}, "frame", "origin", 0], x)])


def test_disjoint_edits_merge_and_rollback_is_another_validated_revision():
    base = workspace(stock())
    original = deepcopy(base)
    left, right = edit(base, "left", 1.5), edit(base, "right", 2)
    assert left["accepted"] and right["accepted"]
    assert left["impact"]["parts"][0]["affected_features"] == ["a", "first", "plate"]
    variants = [right["snapshot"], left["snapshot"]]
    result = merge_designs(base, variants)
    assert result["accepted"] and result["candidate_report"]["status"] == "pass"
    assert result == merge_designs(base, list(reversed(variants)))
    new = result["snapshot"]
    assert new["source"]["parameters"] == {"left": 1.5, "right": 2, "thickness": 4}
    delta = result["impact"]["parts"][0]
    assert len(delta["material"]["removed"]) == 2
    assert delta["volume_mm3"]["removed"] == pytest.approx(pi * 4 * 4.25)
    assert len(new["parents"]) == 2 and base["revision_id"] in new["ancestors"]
    restored = rollback(json.loads(json.dumps(new)), base)
    assert restored["accepted"] and restored["snapshot"]["source"] == base["source"]
    assert restored["snapshot"]["revision_id"] != base["revision_id"]
    assert restored["snapshot"]["parents"] == [new["revision_id"]]
    assert not rollback(left["snapshot"], right["snapshot"])["accepted"]
    result["snapshot"]["source"].clear()
    assert base == original


def test_non_additive_interaction_is_reported_despite_a_passing_audit():
    base = workspace(read("bracket"), policy(requirements=read("mount")))
    a = edit(base, "bolt_radius", 2.2)["snapshot"]
    b = edit(base, "thickness", 7)["snapshot"]
    coupled = merge_designs(base, [a, b])
    assert not coupled["accepted"] and coupled["snapshot"] == base
    assert coupled["candidate_report"]["status"] == "pass"
    issue = coupled["conflicts"][0]
    assert issue["kind"] == "coupled_geometry"
    assert issue["residuals"]["added"]["lost_mm3"] == pytest.approx(0.84 * pi)


def test_independently_valid_placements_can_collide_after_merge():
    base = workspace(bar(), policy(minimum_mm=1))
    a = move(base, "a", 5.5)
    b = move(base, "b", 7)
    assert a["accepted"] and b["accepted"]
    decision = merge_designs(base, [a["snapshot"], b["snapshot"]])
    assert decision["status"] == "fail" and decision["snapshot"] == base
    assert decision["conflicts"][0]["kind"] == "acceptance"
    witness = decision["candidate_report"]["checks"][0]["witnesses"][0]
    assert witness["interference_mm3"] == pytest.approx(2)
    assert [i["instance"] for i in decision["impact"]["instances"]] == ["a", "b"]


def test_only_audited_branches_and_immutable_contracts_are_consumed():
    base = workspace(stock(), locks=[["features", {"id": "b"}, "origin"]])
    proposal = [change(["features", {"id": "b"}, "origin", 0], 21)]
    declined = propose(base, edits=proposal)
    assert declined["snapshot"] == base and declined["conflicts"][0]["code"] == "locked_value"
    a = edit(base, "left", 1.2)["snapshot"]
    b = edit(base, "left", 1.3)["snapshot"]
    c = merge_designs(base, [a, b])
    assert c["conflicts"] == [{"kind": "concurrent_edit", "path": ["parameters", "left"]}]
    assert not merge_designs(base, [a, a])["accepted"]
    unrelated = edit(workspace(stock()), "right", 1.3)["snapshot"]
    assert merge_designs(base, [a, unrelated])["conflicts"][0]["code"] == "unrelated_branch"
    a["contract"]["policy"]["screen"] = {"sealed": "allow"}
    assert merge_designs(base, [a, b])["conflicts"][0]["code"] == "stale_snapshot"
    with pytest.raises(ModelError, match="identity"):
        edit(a, "right", 2)


@pytest.mark.parametrize(
    "edits",
    [
        [change(["parameters", "left"], -1)],
        [dict(op="remove", path=["instances", 0])],
        [dict(op="test", path=["parameters", "right"], value=2), change(["parameters", "left"], 2)],
        [dict(op="replace", path=["features", -1], value=True)],
        [dict(op="add", path=["features"], value=[])],
        [dict(op="remove", path=["features", {"id": "f"}])],
        [dict(op="remove", path=["features", 1])],
        [dict(op="append", path=["parameters"], value=2)],
        [dict(op="overwrite", path=["parameters", "left"], value=2)],
        [dict(op="replace", path=["features", 0], value=object())],
        [dict(op="replace", path=["parameters", "left"], value=True)],
    ],
)
def test_invalid_edits_roll_back_atomically(edits):
    root = workspace(stock())
    result = propose(root, edits=edits)
    assert not result["accepted"] and result["snapshot"] == root and result["conflicts"]


def test_ordered_operations_and_protected_members():
    root = workspace(bar())
    node = deepcopy(bar()["instances"][-1])
    node["id"] = "extra"
    node["frame"]["origin"][0] = 36
    result = propose(
        root,
        edits=[
            dict(op="test", path=["instances", 0, "id"], value="a"),
            dict(op="append", path=["instances"], value=node),
            dict(op="add", path=["instances", 1, "parent"], value="a"),
            dict(op="remove", path=["instances", 1, "parent"]),
        ],
    )
    assert result["accepted"]
    (record,) = result["impact"]["instances"]
    assert (record["instance"], record["change"]) == ("extra", "added")
    assert record["after"] == node["frame"] and record["solid_volume_mm3"] == pytest.approx(8)
    assert rollback(result["snapshot"], root)["accepted"]
    lost = propose(root, edits=[dict(op="remove", path=["instances", 1])])
    assert not lost["accepted"] and lost["conflicts"][0]["code"] == "lost_occurrence"
    assert not propose(result["snapshot"], bar())["accepted"]


def test_change_propagation_and_coupled_motion():
    doc = bar()
    doc["instances"][2]["parent"] = "b"
    root = workspace(doc)
    a, b = move(root, "b", 13), move(root, "c", 25)
    assert [x["instance"] for x in a["impact"]["instances"]] == ["b", "c"]
    result = merge_designs(root, [a["snapshot"], b["snapshot"]])
    merged = deepcopy(doc)
    merged["instances"][1]["frame"]["origin"][0] = 13
    merged["instances"][2]["frame"]["origin"][0] = 25
    assert result["conflicts"] == [
        {
            "kind": "coupled_motion",
            "instance": "c",
            "merged_motion_id": change_impact(doc, merged)["instances"][-1]["after_motion_id"],
            "proposed_motion_ids": sorted(
                x["impact"]["instances"][-1]["after_motion_id"] for x in (a, b)
            ),
            "frame": {"origin": [38.0, 0.0, 0.0], "x": [1.0, 0.0, 0.0], "z": [0.0, 0.0, 1.0]},
        }
    ]
    grown = deepcopy(doc)
    grown["parts"]["cube"]["features"][0]["size"][1] = 3
    changed = change_impact(doc, grown)
    assert len(changed["instances"]) == 3 and len(changed["parts"]) == 1
    x = propose(root, grown)
    result = merge_designs(root, [a["snapshot"], x["snapshot"]])
    assert all(c["kind"] == "moved_and_reshaped" for c in result["conflicts"])
    assert len(result["conflicts"]) == 2


def test_base_needs_a_real_pass_and_rejected_unknown_cannot_displace_it():
    with pytest.raises(ModelError, match="audit pass"):
        workspace(bar(), policy(required=["loads"]))
    root = workspace(bar())
    unresolved = move(root, "b", 2)
    assert unresolved["status"] == "unknown" and unresolved["snapshot"] == root
    with pytest.raises(ModelError):
        propose(root)
    with pytest.raises(ModelError):
        merge_designs(root, [root])
    with pytest.raises(ModelError):
        change_impact(bar(), stock())


def test_three_way_array_order_and_delete_conflicts():
    a, b, c, d = ({"id": k, "x": 1} for k in "abcd")
    result, problems = reconcile([a, b], [[a, c, b], [a, d, b]])
    assert not problems and result == [a, c, d, b]
    assert reconcile([a, b], [[a], [a, {**b, "x": 2}]])[1][0]["kind"] == "delete_and_edit"
    assert reconcile([a, b], [[b, a], [a, {**b, "x": 2}]])[1][0]["kind"] == "incompatible_order"
    assert (
        reconcile([a, b], [[a, c, b], [a, {**c, "x": 2}, b]])[1][0]["kind"] == "competing_additions"
    )
    assert reconcile([1, 2], [[1, 3], [3, 2]])[1][0]["kind"] == "concurrent_edit"


@pytest.mark.parametrize("what", ["parent", "part"])
def test_new_instance_must_retain_the_approved_geometry_at_its_world_pose(what):
    doc = bar()
    base = workspace(doc)
    branch = deepcopy(doc)
    node = deepcopy(doc["instances"][0])
    node["id"] = "extra"
    node["parent"] = "a"
    node["frame"]["origin"][0] = 50
    branch["instances"].append(node)
    addition = propose(base, branch)
    if what == "parent":
        other = move(base, "a", 5)
    else:
        doc["parts"]["cube"]["features"][0]["size"] = [5, 5, 5]
        other = propose(base, doc)
    assert other["accepted"] and addition["accepted"]
    merged = merge_designs(base, [other["snapshot"], addition["snapshot"]])
    assert merged["candidate_report"]["status"] == "pass" and not merged["accepted"]
    problem = merged["conflicts"][0]
    assert problem["kind"] == "unreviewed_occurrence" and problem["instance"] == "extra"
    assert problem["proposed"][0]["frame"]["origin"][0] == 50
    assert merged["snapshot"] == base
    unrelated = move(base, "c", 30)
    assert merge_designs(base, [addition["snapshot"], unrelated["snapshot"]])["accepted"]


def test_merge_rejects_stale_base_that_could_hide_a_rollback():
    base = workspace(bar())
    shared = move(base, "a", 5)["snapshot"]
    reversal = rollback(shared, base)["snapshot"]
    other = move(shared, "c", 36)["snapshot"]
    bad = merge_designs(base, [reversal, other])
    assert bad["conflicts"][0]["code"] == "stale_merge_base"
    result = merge_designs(shared, [reversal, other])
    assert result["accepted"]
    assert [n["frame"]["origin"][0] for n in result["snapshot"]["source"]["instances"]] == [
        0,
        12,
        36,
    ]


def test_joint_rewrites_are_visible_even_at_zero_and_propagate():
    doc = bar()
    doc["instances"][1]["joint"] = dict(
        type="revolute", axis=[0, 0, 1], pivot=[10, 10, 0], limits=[0, 90], value=0
    )
    doc["instances"][2]["parent"] = "b"
    root = workspace(doc)
    axis, pivot, resize = (deepcopy(doc) for _ in range(3))
    axis["instances"][1]["joint"]["axis"] = [1, 0, 0]
    pivot["instances"][1]["joint"]["pivot"][1] = 12
    resize["parts"]["cube"]["features"][0]["size"] = [3] * 3
    a, b, c = (propose(root, source) for source in (axis, pivot, resize))
    assert a["accepted"] and b["accepted"] and c["accepted"]
    rows = a["impact"]["instances"]
    assert [row["instance"] for row in rows] == ["b", "c"]
    assert all(row["motion_changed"] and not row["placement_changed"] for row in rows)
    assert rows[0]["after_joint"]["axis"] == [1, 0, 0]
    rows[0]["after_joint"]["axis"].clear()
    assert a["snapshot"]["source"] == axis
    for branch, kind in [(b, "coupled_motion"), (c, "moved_and_reshaped")]:
        result = merge_designs(root, [a["snapshot"], branch["snapshot"]])
        assert not result["accepted"] and result["snapshot"] == root
        assert [(r["instance"], r["kind"]) for r in result["conflicts"]] == [
            ("b", kind),
            ("c", kind),
        ]
