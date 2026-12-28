"""Contact permissions, obligations and sampled bearing lands."""

import json
from copy import deepcopy

import pytest

from os_mech import Assembly, ModelError, audit, check_contacts, example, run_task


@pytest.fixture
def seat():
    demo = example("check_contacts")["args"]
    doc = demo["assembly"]
    doc["instances"] = doc["instances"][:2]
    del doc["parts"]["block"]
    return doc, demo["contacts"][0]


def policy(*rules):
    return dict(
        schema="os-mech/audit/1",
        units="mm",
        contacts=list(rules),
        required=["contacts"],
        screen={"sample_walls": False},
    )


def test_replay_pose_limits_coverage_and_provenance(seat):
    doc, rule = seat
    task = example("check_contacts")
    assert run_task(task)["status"] == "pass"
    scene = Assembly(doc)
    ref = deepcopy(rule)
    result = scene.check_contacts([rule])
    assert result["status"] == "pass" and result["complete"]
    assert result["pose_id"] == scene.report()["pose_id"]
    assert result["station_count"] == 3
    assert result["pairs"][0]["patches"][0]["minimum_margin_mm"] == 0
    shifted = scene.check_contacts([rule], positions={"lid": 2.05})
    assert (
        shifted["request_id"] == result["request_id"] and shifted["query_id"] != result["query_id"]
    )
    assert shifted["status"] == "fail"
    assert scene.check_contacts([rule]) == result and rule == ref
    json.dumps(shifted, allow_nan=False)
    accepted = audit(scene, policy(dict(rule, required=True)))
    assert accepted["status"] == "pass"
    assert "contacts" in accepted["coverage"]["sampled"]
    assert accepted["checks"][1]["pairs"] == result["pairs"]
    loosened = dict(rule, maximum_gap_mm=0.051)
    positive = scene.check_contacts([loosened], positions={"lid": 2.05})
    assert positive["status"] == "pass"
    assert positive["pairs"][0]["patches"][0]["minimum_margin_mm"] == pytest.approx(0.001)


def test_permission_cannot_discharge_missing_requirement_or_mask_penetration(seat):
    doc, rule = seat
    rule.pop("patches")
    scene = Assembly(doc)
    lifted = {"lid": 8}
    omitted = audit(scene, policy(rule), positions=lifted)
    assert omitted["status"] == "unknown"
    assert omitted["coverage"]["required_missing"] == ["contacts"]
    assert omitted["checks"][0]["narrow_count"] == 0
    obligation = policy(dict(rule, required=True))
    assert audit(scene, obligation, positions=lifted)["status"] == "fail"
    touch = audit(scene, obligation)
    assert touch["status"] == "pass" and "contacts" in touch["coverage"]["evaluated"]
    assert check_contacts(scene, [rule], positions={"lid": 2.0000002})["status"] == "unknown"
    embedded = check_contacts(scene, [dict(rule, maximum_gap_mm=10)], positions={"lid": 1.9999})
    assert embedded["status"] == "fail"
    assert embedded["pairs"][0]["measurement"]["interference_mm3"] > 0


def test_side_stop_does_not_count_as_bottom_support(seat):
    doc, rule = seat
    base = doc["parts"]["base"]
    base["features"] += [
        dict(id="stop", op="box", origin=[8, 0, 1], size=[2, 8, 4]),
        dict(id="with_stop", op="fuse", left="slab", right="stop"),
    ]
    base["result"] = "with_stop"
    scene = Assembly(doc)
    assert scene.check_contacts([rule])["status"] == "pass"
    raised = scene.check_contacts([rule], positions={"lid": 2.05})["pairs"][0]
    assert raised["proximity"]["status"] == "pass"
    assert raised["status"] == "fail" and raised["reason"] == "patch_fail"
    patch = raised["patches"][0]
    assert patch["first_problem"] == 0
    assert patch["stations"][0]["signed_gap_mm"] == pytest.approx(0.05)
    assert patch["stations"][0]["left_mm"] == pytest.approx([1, 1, 2])
    assert patch["stations"][0]["right_mm"] == pytest.approx([1, 1, 2.05])

    # Increasing the probe length must never turn numerical uncertainty into
    # additional clearance at the lower land, even with a touching side stop.
    rule["maximum_gap_mm"] = 0.05
    pose = dict(lid=2.0500002)
    for depth in (0.25, 1e7):
        rule["patches"][0]["depth_mm"] = depth
        row = scene.check_contacts([rule], positions=pose)["pairs"][0]
        assert row["patches"][0]["status"] != "pass"
        assert audit(scene, policy(dict(rule, required=True)), positions=pose)["status"] != "pass"

    patch = rule["patches"][0]
    patch.update(depth_mm=50000, stations_mm=[[1, 1, 2]])
    rule["maximum_gap_mm"] = 0.0625
    for location in (False, True):
        pose = {"lid": 2.062500000003}
        if location:
            patch.update(location_tolerance_mm=0.0625, stations_mm=[[1, 1, 2.062500000003]])
            rule["maximum_gap_mm"] = 0.125
            pose["lid"] = 2.0625
        row = scene.check_contacts([rule], positions=pose)["pairs"][0]
        assert row["patches"][0]["status"] != "pass"
        assert audit(scene, policy(dict(rule, required=True)), positions=pose)["status"] != "pass"


def test_local_frame_normal_and_trim(seat):
    doc, rule = seat
    # A translated, rotated assembly. The bottom face is now a wall.
    doc["instances"][0]["frame"] = {"origin": [30, 20, 0], "x": [0, 1, 0], "z": [1, 0, 0]}
    doc["instances"][1]["parent"] = "base"
    patch = rule["patches"][0]
    patch["relative_to"] = "base"
    scene = Assembly(doc)
    world = scene.check_contacts([rule])["pairs"][0]["patches"][0]
    assert world["status"] == "pass" and world["stations"][0]["station_mm"] == [32, 21, 1]
    assert world["stations"][0]["normal"] == [1, 0, 0]
    patch["normal"] = [0, 0, -1]
    assert scene.check_contacts([rule])["status"] == "fail"
    rule.update(left="lid", right="base")
    assert scene.check_contacts([rule])["status"] == "pass"
    patch["stations_mm"][1] = [20, 20, 2]
    report = scene.check_contacts([rule])["pairs"][0]["patches"][0]
    assert report["first_problem"] == 1 and report["stations"][1]["reason"] == "missing_material"


def test_localization_is_independent_of_opening(seat):
    doc, rule = seat
    patch = rule["patches"][0]
    patch["stations_mm"][0][2] += 0.01
    assert check_contacts(doc, [rule])["status"] == "fail"
    patch["location_tolerance_mm"] = 0.011
    assert check_contacts(doc, [rule])["status"] == "pass"
    assert check_contacts(doc, [rule], positions={"lid": 2.005})["status"] == "fail"


@pytest.mark.parametrize(
    "patch",
    [
        {"depth_mm": 0},
        {"depth_mm": 1e-7},
        {"relative_to": "missing"},
        {"normal": [1, 1, 1]},
        {"stations_mm": []},
        {"location_tolerance_mm": -1},
        {"location_tolerance_mm": 0.25},
        {"stations_mm": [[1, 2, float("nan")]]},
    ],
)
def test_reject_bad_station_inputs(seat, patch):
    doc, rule = seat
    rule["patches"][0].update(patch)
    with pytest.raises(ModelError):
        check_contacts(doc, [rule])


def test_no_implicit_permissions_or_repeated_pairs(seat):
    doc, rule = seat
    for rows in (
        [],
        [dict(rule, required=False)],
        [dict(rule, required=1)],
        [dict(rule, maximum_gap_mm=-1)],
        [rule, dict(rule, left="lid", right="base")],
    ):
        with pytest.raises(ModelError):
            check_contacts(doc, rows)
    with pytest.raises(ModelError):
        audit(Assembly(doc), policy(rule))


def test_translation_cannot_enlarge_zero_gap_allowance(seat):
    doc, rule = seat
    for node in doc["instances"]:
        node["frame"] = dict(origin=[1e7, 0, 0], x=[1, 0, 0], z=[0, 0, 1])
    rule["patches"][0]["relative_to"] = "base"
    scene = Assembly(doc)
    pose = dict(lid=2.0000001)
    result = scene.check_contacts([rule], positions=pose)["pairs"][0]
    assert result["proximity"]["status"] != "pass"
    assert result["patches"][0]["status"] != "pass"
    assert audit(scene, policy(dict(rule, required=True)), positions=pose)["status"] != "pass"
