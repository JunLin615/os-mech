"""Rigid staging, reversal, physical endpoint witnesses and negative controls."""

import json
from copy import deepcopy
from pathlib import Path

import pytest

from os_mech import Assembly, Frame, KernelError, ModelError, loads, plan_assembly
from os_mech.planning import check_group_motion

EXAMPLE = Path(__file__).parents[1] / "examples" / "group-motion"


def example():
    return tuple(
        loads((EXAMPLE / name).read_text(encoding="utf-8"))
        for name in ("assembly.json", "request.json")
    )


def two_parts():
    doc, request = example()
    doc["instances"] = doc["instances"][:2]
    request.update(fixed=["base"], removed=[])
    return doc, request


def pair(report, moving="lid", fixed="base"):
    return next(p for p in report["pairs"] if (p["moving"], p["fixed"]) == (moving, fixed))


def test_installed_contact_is_an_opt_in_at_only_the_correct_end():
    doc, request = example()
    original = deepcopy((doc, request))
    forward = check_group_motion(doc, request)
    back = check_group_motion(Assembly(doc), {**request, "direction": "removal"})
    assert (doc, request) == original
    assert forward["subject_id"] == back["subject_id"]
    assert forward["request_id"] != back["request_id"]
    assert forward["start_frames"] == back["end_frames"]
    assert forward["end_frames"] == back["start_frames"]
    assert forward["start_frames"]["grip"]["origin"] == [3, 3, 11]
    for report, t, interval in ((forward, 1, "[0,1)"), (back, 0, "(0,1]")):
        json.dumps(report, allow_nan=False)
        assert report["status"] == "pass" and report["reason"] == "nominal_seating_only"
        assert report["first_obstruction"] is None
        assert report["moving"] == ["grip", "lid"]
        assert report["pair_count"] == 4
        assert {(p["moving"], p["fixed"]) for p in report["pairs"]} == {
            (a, b) for a in ("grip", "lid") for b in ("base", "rail")
        }
        row = pair(report)
        assert row["status"] == "pass" and row["coverage"] == "complete"
        assert row["path"]["status"] == "unknown"
        assert row["path"]["unresolved_reasons"] == {"unresolved_contact": 1}
        assert row["path"]["bounded_lower_mm"] > 0
        assert row["seat"]["endpoint"]["t"] == t
        support = row["seat"]["support"]
        assert support["t"] == interval and support["travel_mm"] == 8
        assert support["moving"]["support_mm"] == support["fixed"]["support_mm"] == 2
        assert all(support[k]["interior"] == [True] * 3 for k in ("moving", "fixed"))
        assert pair(report, "grip", "rail")["path"]["method"] == "swept_bounds"
    del request["seats"]
    assert check_group_motion(doc, request)["status"] == "unknown"
    assert (
        plan_assembly(two_parts()[0], {"approaches": {"lid": [[0, 0, 8]]}})["status"] == "unknown"
    )


def test_blocked_child_and_pose_binding_even_after_removing_another_component():
    doc, request = example()
    scene = Assembly(doc)
    blocked = {**request, "fixed": ["base", "rail", "clamp"], "removed": []}
    result = check_group_motion(scene, blocked)
    assert result["status"] == "fail" and result["pair_count"] == 6
    hit = pair(result, "grip", "clamp")["path"]["witness"]
    assert hit["t"] == 0 and hit["interference_mm3"] == pytest.approx(0.875)
    assert result["first_obstruction"] == {
        "possible_from_t": 0,
        "witness_t": 0,
        "moving": "grip",
        "fixed": "clamp",
        "reason": hit["reason"],
    }
    assert pair(result, "lid", "clamp")["status"] == "pass"
    clear = check_group_motion(scene, request)
    away = check_group_motion(scene, request, positions={"lid": 2.25})
    assert away["request_id"] == clear["request_id"]
    assert away["subject_id"] != clear["subject_id"]
    assert away["subject_id"] == scene.report(positions={"lid": 2.25})["pose_id"]
    assert away["positions"] == {"lid": 2.25}
    assert away["end_frames"]["grip"]["origin"] == [3, 3, 3.25]
    assert away["status"] == "fail" and away["reason"] == "missing_contact"
    assert scene.positions() == {"lid": 2}
    with pytest.raises(ModelError, match="outside limits"):
        check_group_motion(scene, request, positions={"lid": 20})


def test_explicit_group_rotation_about_a_world_pivot_preserves_offsets():
    doc, _ = example()
    grip = doc["instances"][2]
    del grip["parent"]
    grip["frame"]["origin"] = [3, 3, 3]
    doc["instances"][3]["frame"]["origin"] = [30, 0, 5]
    request = {
        "moving": ["lid", "grip"],
        "fixed": ["rail"],
        "removed": ["clamp", "base"],
        "approach": {"offset": [2, 3, 4], "angle_deg": 90, "pivot": [1, 1, 0]},
    }
    report = check_group_motion(doc, request)
    assert report["status"] == "pass"
    assert report["start_frames"]["lid"]["origin"] == [4, 3, 6]
    assert report["start_frames"]["grip"]["origin"] == [1, 6, 7]
    assert report["start_frames"]["lid"]["x"] == [0, 1, 0]
    assert pair(report, "grip", "rail")["path"]["method"] == "motion_bound"


def test_swept_arc_hits_between_clear_endpoints_with_parent_already_removed():
    doc, _ = example()
    doc["instances"][3]["frame"]["origin"] = [-4, 3, 3]
    request = {
        "moving": ["grip"],
        "fixed": ["rail"],
        "removed": ["lid", "clamp", "base"],
        "approach": {"offset": [0, 0, 0], "angle_deg": 180},
        "segments": 1,
        "refine": 0,
    }
    unresolved = check_group_motion(doc, request)
    assert unresolved["status"] == "unknown"
    assert unresolved["pairs"][0]["path"]["unresolved_reasons"] == {"insufficient_bound": 1}
    report = check_group_motion(doc, {**request, "refine": 1})
    hit = report["pairs"][0]["path"]["witness"]
    assert hit["t"] == 0.5 and hit["interference_mm3"] == pytest.approx(1)
    assert unresolved["first_obstruction"] is None
    assert report["first_obstruction"]["possible_from_t"] == 0
    assert report["first_obstruction"]["witness_t"] == 0.5
    bracket = report["pairs"][0]["path"]["first_failed_interval"]
    assert (bracket["t0"], bracket["t1"]) == (0, 0.5)


def test_descendants_are_transitive_and_explicit_removals_cut_the_link():
    doc, request = example()
    doc["instances"][4].update(parent="grip")
    with_child = check_group_motion(doc, {**request, "removed": []})
    assert with_child["moving"] == ["clamp", "grip", "lid"]
    assert with_child["pair_count"] == 6
    request.update(removed=["grip"], fixed=["base", "rail", "clamp"])
    report = check_group_motion(doc, request)
    assert report["moving"] == ["lid"]
    assert report["status"] == "pass" and report["pair_count"] == 3


def test_empty_external_inventory_has_no_clearance_verdict():
    doc, _ = example()
    request = dict(moving=list(Assembly(doc).instances), fixed=[], approach=[0, 0, 8])
    report = check_group_motion(doc, request)
    assert report["status"] == "not_run" and report["reason"] == "no_external_pairs"
    assert not report["pairs"]


def test_positive_minimum_and_contact_guard_apply_without_seats():
    doc, request = two_parts()
    del request["seats"]
    report = check_group_motion(doc, {**request, "minimum_mm": 0.25}, positions={"lid": 2.2})
    assert report["status"] == "fail" and report["reason"] == "insufficient_gap"
    near = check_group_motion(doc, request, positions={"lid": 2.0000001})
    assert near["status"] == "unknown" and near["reason"] == "unresolved_contact"


def test_each_contact_on_a_split_base_needs_its_own_seat():
    doc, request = two_parts()
    doc["parts"]["base"]["features"][0]["size"][0] = 3.5
    doc["instances"].append(dict(id="other", part="base", frame=Frame([4.5, 0, 0]).to_dict()))
    request["fixed"].append("other")
    request["seats"][0]["stations_mm"] = [[1, 1, 2]]
    assert check_group_motion(doc, request)["status"] == "unknown"
    second = deepcopy(request["seats"][0])
    second.update(id="right", fixed=dict(instance="other", datum="top"), stations_mm=[[7, 1, 2]])
    request["seats"].append(second)
    report = check_group_motion(doc, request)
    assert report["status"] == "pass"
    assert {p["seat"]["id"] for p in report["pairs"]} == {"lid_seat", "right"}


def test_failed_trim_measurement_keeps_the_original_path(monkeypatch):
    from os_mech import _seating

    def fail(*args):
        raise KernelError("trim_error", "Could not establish trim")

    monkeypatch.setattr(_seating, "_interior", fail)
    report = check_group_motion(*two_parts())
    assert report["status"] == "unknown"
    assert pair(report)["seat"]["error"]["code"] == "trim_error"
    assert pair(report)["path"]["reason"] == "unresolved_contact"


@pytest.mark.parametrize("direction", ["assembly", "removal"])
def test_a_named_seat_never_hides_interference_or_sliding(direction):
    doc, request = two_parts()
    request.update(direction=direction)
    wrong_way = check_group_motion(doc, {**request, "approach": [0, 0, -8]})
    assert wrong_way["status"] == "fail"
    witness = pair(wrong_way)["path"]["witness"]
    assert witness["interference_mm3"] > 0
    assert witness["t"] == (0.75 if direction == "assembly" else 0.25)
    for move in ([8, 0, 0], [1, 0, 8], {"offset": [0, 0, 8], "angle_deg": 5}):
        result = check_group_motion(doc, {**request, "approach": move})
        assert result["status"] == "unknown"
    too_close = check_group_motion(doc, {**request, "approach": [0, 0, 1e-7]})
    assert too_close["status"] == "unknown" and too_close["reason"] == "not_endpoint_only"


def test_unlisted_contact_and_midpath_obstacles_retain_their_own_verdicts():
    doc, request = example()
    rail = doc["instances"][3]["frame"]
    for origin, expected in (([6, 2, 1], "unknown"), ([6, 2, 6.5], "fail")):
        rail["origin"] = origin
        result = check_group_motion(doc, request)
        assert pair(result)["status"] == "pass"
        assert pair(result, "lid", "rail")["status"] == result["status"] == expected
    assert pair(result, "lid", "rail")["path"]["witness"]["t"] == 0.5


@pytest.mark.parametrize(
    ("normal", "x"),
    [([0, 0, -1], [1, 0, 0]), ([1, 0, 0], [0, 0, 1]), ([0, -1, 0], [1, 0, 0])],
)
def test_world_seat_is_resolved_on_placed_geometry(normal, x):
    doc, request = two_parts()
    frame = Frame([1, 8, 9], x, normal)
    base, lid = doc["instances"]
    base["frame"] = frame.to_dict()
    del lid["joint"]
    lid["frame"] = frame.compose(Frame([0, 0, 2])).to_dict()
    request["approach"] = frame.direction(request["approach"])
    seat = request["seats"][0]
    seat["stations_mm"] = [frame.point(p) for p in seat["stations_mm"]]
    result = check_group_motion(doc, request)
    assert result["status"] == "pass"
    assert pair(result)["seat"]["support"]["normal"] == normal


def test_bad_face_trim_ghost_station_and_small_gap_cannot_qualify():
    doc, request = two_parts()
    seat = request["seats"][0]
    seat["fixed"]["datum"] = "bottom"
    assert check_group_motion(doc, request)["status"] == "fail"
    seat["fixed"]["datum"] = "top"
    for p in ([20, 20, 2], [3, 3, 2.1]):
        seat["stations_mm"] = [p]
        assert check_group_motion(doc, request)["status"] == "fail"
    seat["stations_mm"] = [[1, 1, 2]]
    for z in (1.9, 2.0000001, 2 + 1e-11):
        assert check_group_motion(doc, request, positions={"lid": z})["status"] != "pass"
    doc["instances"][1]["frame"] = Frame([10, 0, 0]).to_dict()
    seat["stations_mm"] = [[10, 1, 2]]
    result = check_group_motion(doc, request)
    assert result["status"] == "unknown" and result["reason"] == "seat_trim_boundary"


def test_split_coplanar_support_stays_ambiguous():
    doc, request = two_parts()
    base = doc["parts"]["base"]
    base["features"].extend(
        [
            dict(id="slot", op="box", origin=[-1, 3, 1], size=[12, 2, 2]),
            dict(id="split", op="cut", left="slab", right="slot"),
        ]
    )
    base["result"] = "split"
    result = check_group_motion(doc, request)
    assert result["status"] == "unknown"
    assert pair(result)["seat"]["mate"]["binding"] == ["ambiguous", "resolved"]


@pytest.mark.parametrize("lip", [True, False])
def test_a_protruding_support_cannot_clear_even_with_a_valid_mate(lip):
    doc, request = two_parts()
    base = doc["parts"]["base"]
    base["features"].extend(
        [
            dict(id="post", op="box", origin=[9, 1, 1], size=[1, 1, 6]),
            dict(id="stand", op="fuse", left="slab", right="post"),
        ]
    )
    base["result"] = "stand"
    if lip:
        base["features"].extend(
            [
                dict(id="lip", op="box", origin=[8, 1, 6.5], size=[2, 1, 1]),
                dict(id="hook", op="fuse", left="stand", right="lip"),
            ]
        )
        base["result"] = "hook"
    result = check_group_motion(doc, request)
    assert result["status"] == "unknown"
    assert result["reason"] == ("not_endpoint_only" if lip else "support_not_established")


@pytest.mark.parametrize(
    "patch",
    [
        {"moving": []},
        {"moving": "lid"},
        {"fixed": []},
        {"fixed": ["base"]},
        {"removed": ["unknown"]},
        {"removed": ["clamp", "lid"]},
        {"descendants": 1},
        {"fixed": ["base", "rail", "grip"]},
        {"fixed": ["base", "base", "rail"]},
        {"direction": "sideways"},
        {"approach": [0, 0, 0]},
        {"approach": [0, 0, float("inf")]},
        {"approach": [1.5e308, 1.5e308, 0]},
        {"seats": []},
        {"minimum_mm": 0.1},
        {"ignore_pairs": [["lid", "base"]]},
        {"segments": True},
        {"refine": 25},
    ],
)
def test_invalid_inventory_and_route_controls(patch):
    doc, request = example()
    with pytest.raises(ModelError):
        check_group_motion(doc, {**request, **patch})


def test_seats_reject_repeated_pairs_bad_roles_and_nonfinite_points():
    doc, request = example()
    seat = request["seats"][0]
    for invalid in (
        [seat, seat],
        [seat, {**seat, "id": "second"}],
        [{**seat, "fixed": seat["moving"]}],
        [{**seat, "stations_mm": []}],
        [{**seat, "stations_mm": [[0, float("nan"), 1]]}],
        [{**seat, "trim_mm": 1}],
    ):
        with pytest.raises(ModelError):
            check_group_motion(doc, {**request, "seats": invalid})
