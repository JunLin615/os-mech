"""A clear path alone says nothing about hex engagement."""

import io
import json
import math
import sys
from copy import deepcopy

import pytest
from os_mech import Assembly, Frame, ModelError, build, check_tool, loads

import os_mech_kit as kit
from os_mech_kit.cli import main


def test_socket_is_optional_and_both_solids_have_the_expected_volume():
    frame = Frame(origin=(0, 10, 20), x=(0, 1, 0), z=(-1, 0, 0))
    plain = kit.hardware("M6-cap", frame=frame)
    cut = kit.hardware("M6-cap", socket_depth_mm=3, socket_phase_deg=15, frame=frame)
    assert plain["representation"] == "envelope" and "socket recess" in plain["omitted"]
    assert cut["representation"] == "internal_hex" and "socket recess" not in cut["omitted"]
    assert cut["spec"] == plain["spec"] and "threads" in cut["omitted"]
    assert cut["socket"]["floor_z_mm"] == 3
    assert cut["origin"] == "catalog" and cut["socket"]["depth_origin"] == "caller"
    removed = build(plain["design"]).volume_mm3 - build(cut["design"]).volume_mm3
    assert removed == pytest.approx(math.sqrt(3) / 2 * 5**2 * 3)

    args = kit.example("hex_driver")["args"]
    tool = kit.hex_driver(**args, frame=frame)
    solid = build(tool["design"])
    expected = math.sqrt(3) / 2 * 2.42**2 * 1.6 + math.pi * (1.6**2 * 9.8 + 6**2 * 73)
    assert solid.volume_mm3 == pytest.approx(expected)
    assert solid.inspect()["bounds_mm"]["min"][0] == pytest.approx(-84.4, abs=2e-6)
    assert tool["spec"] == args == kit.example("driver_access")["args"]["driver"]


@pytest.mark.parametrize(
    ("size", "head", "af", "depth", "bit", "insertion", "axis"),
    [
        ("M2", 3.8, 1.5, 1.12, 1.45, 0.92, (-1, 0, 0)),
        ("M3", 5.5, 2.5, 1.6, 2.42, 1.4, (0, 0, -1)),
        ("M4", 7, 3, 2.24, 2.95, 1.84, (0, 0, 1)),
    ],
)
def test_installed_socket_at_a_joint_pose(size, head, af, depth, bit, insertion, axis):
    item = {
        "kind": "cap_screw",
        "name": "fixture",
        "source": "test dimensions",
        "designation": size,
        "length_mm": 12,
        "head_mm": head,
        "head_height_mm": int(size[1:]),
        "socket_af_mm": af,
    }
    cap = kit.hardware(item, socket_depth_mm=depth, socket_phase_deg=17)
    joint = {"type": "prismatic", "axis": [1, 0, 0], "limits": [0, 10], "value": 0}
    frame = Frame(origin=(2, 3, 4), x=(0, 1, 0), z=axis)
    scene = Assembly(
        {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"cap": cap["design"]},
            "instances": [{"id": "s", "part": "cap", "frame": frame.to_dict(), "joint": joint}],
        }
    )
    driver = dict(bit_af_mm=bit, reach_mm=12, holder_mm=10, holder_height_mm=20)
    result = kit.driver_access(
        scene,
        "s",
        item,
        depth,
        driver,
        insertion,
        2,
        insertion,
        maximum_af_gap_mm=0.08,
        socket_phase_deg=17,
        angle_deg=60,
        positions={"s": 5},
    )
    assert result["status"] == "pass"
    assert result["profile"]["af_gap_mm"] == pytest.approx(af - bit)
    assert result["pose_id"] != scene.report()["pose_id"]
    assert result["pose_id"] == scene.report(positions={"s": 5})["pose_id"]
    assert result["target_frame"]["origin"] == [7, 3, 4]
    assert result["request"]["approach"] == [2 * n for n in axis]
    assert result["match"]["subject_id"] == scene.parts["cap"].design_id
    assert result["engagement"]["tip_probe"]["design_id"] == result["access"]["tool_id"]
    assert result["engagement"]["engaged_length_mm"] == pytest.approx(insertion)
    assert result["engagement"]["floor_gap_mm"] == pytest.approx(depth - insertion)
    assert result["endpoint"]["gap_mm"] == pytest.approx((af - bit) / 2)
    assert result["access"]["pairs"][0]["coverage"] == "complete"


def test_submicron_free_rotation_cannot_hide_in_coincident_boolean_faces():
    args = kit.example("driver_access")["args"]
    delta = 5e-7
    actual = {**args["item"], "socket_af_mm": 2.5 + delta}
    args["assembly"]["parts"]["screw"] = kit.hardware(actual, socket_depth_mm=1.5)["design"]
    args["driver"]["bit_af_mm"] = 2.5 * math.sqrt(3) / 2 + delta / 4
    args.update(minimum_mm=0, minimum_engagement_mm=1, maximum_af_gap_mm=0.4)
    result = kit.driver_access(**args)
    assert result["profile"]["bit_across_corners_mm"] < actual["socket_af_mm"]
    assert result["status"] == result["match"]["status"] in ("fail", "unknown")
    if result["match"]["flats"]:
        assert result["match"]["flats"]["reason"] == "inconsistent_flats"


def test_displaced_flats_with_coincident_boolean_faces_do_not_pass():
    args = kit.example("driver_access")["args"]
    for point in args["assembly"]["parts"]["screw"]["features"][1]["profile"]:
        point[0] += 2e-7
    assert kit.driver_access(**args)["status"] in ("fail", "unknown")


def test_mid_depth_width_alone_does_not_confirm_a_tapered_socket():
    args = kit.example("driver_access")["args"]
    pocket = args["assembly"]["parts"]["screw"]["features"][1]
    sections = []
    for z in (1.5, 3.5):
        ratio = (2.5 + (z - 2.25) * 8e-7) / 2.5
        profile = [[ratio * x, ratio * y] for x, y in pocket["profile"]]
        sections.append({"profile": profile, "z": z})
    name = pocket["id"]
    pocket.clear()
    pocket.update(id=name, op="loft", ruled=True, sections=sections)
    args.update(insertion_mm=0.3, minimum_engagement_mm=0.25, maximum_af_gap_mm=0.4)
    args["driver"]["bit_af_mm"] = 2.50000024 * math.sqrt(3) / 2
    result = kit.driver_access(**args)
    assert result["status"] == result["match"]["status"] in ("fail", "unknown")


def test_width_exceeding_limit_below_boolean_resolution_is_not_accepted():
    args = kit.example("driver_access")["args"]
    actual = {**args["item"], "socket_af_mm": 2.500000019}
    args["assembly"]["parts"]["screw"] = kit.hardware(actual, socket_depth_mm=1.5)["design"]
    assert kit.driver_access(**args)["status"] in ("fail", "unknown")


def test_rotation_margin_below_flat_measurement_resolution_is_unknown():
    args = kit.example("driver_access")["args"]
    args["driver"]["bit_af_mm"] = 2.5 * math.sqrt(3) / 2 + 1e-9
    args.update(maximum_af_gap_mm=0.4)
    result = kit.driver_access(**args)
    assert result["profile"]["reasons"] == ["unresolved_rotation"]
    assert result["status"] == "unknown"


def test_unmatched_real_socket_cannot_pass_with_equal_volume():
    args = kit.example("driver_access")["args"]
    # The original tool still fits. A different expected socket phase has the
    # same volume but material differences in both directions.
    args.update(socket_phase_deg=1, angle_deg=-1)
    result = kit.driver_access(**args)
    assert all(result[k]["status"] == "pass" for k in ("profile", "endpoint", "access"))
    assert result["match"]["status"] == result["status"] == "fail"
    assert all(c["instances"][0]["outside_mm3"] > 0 for c in result["match"]["checks"])
    assert result["engagement"]["reason"] == "unverified_socket"


def test_a_solid_head_is_never_silently_replaced():
    args = kit.example("driver_access")["args"]
    args["assembly"]["parts"]["screw"] = kit.hardware(args["item"])["design"]
    r = kit.driver_access(**args)
    assert r["match"]["status"] == r["endpoint"]["status"] == r["status"] == "fail"
    expected = 1.3 * math.sqrt(3) / 2 * 2.42**2
    assert r["endpoint"]["interference_mm3"] == pytest.approx(expected)


@pytest.mark.parametrize(("depth", "world_z"), [(1e-18, 0), (1e-9, 1e8)])
def test_positive_request_cannot_override_zero_measured_engagement(depth, world_z):
    args = kit.example("driver_access")["args"]
    args.update(insertion_mm=depth, minimum_engagement_mm=depth)
    args["assembly"]["instances"][0]["frame"] = Frame([0, 0, world_z]).to_dict()
    result = kit.driver_access(**args)
    assert result["status"] == "unknown"
    assert result["engagement"]["engaged_length_mm"] == 0
    assert result["engagement"]["reason"] == "unresolved_engagement"


def test_remote_rotated_tip_cannot_gain_depth_from_a_cancelled_transform():
    args = kit.example("driver_access")["args"]
    args.update(insertion_mm=1e-10, minimum_engagement_mm=1e-10)
    frame = Frame.axis_angle((0, 1, 0), 3, (1e7, 0, 1e7))
    args["assembly"]["instances"][0]["frame"] = frame.to_dict()
    assert kit.driver_access(**args)["status"] == "unknown"


def test_exact_bottoming_fails_even_without_positive_overlap():
    args = kit.example("driver_access")["args"]
    args.update(insertion_mm=1.5, minimum_mm=0, refine=0)
    r = kit.driver_access(**args)
    assert r["endpoint"]["interference_mm3"] == 0
    assert r["engagement"]["reasons"] == ["bottomed"] and r["status"] == "fail"


@pytest.mark.parametrize(
    ("options", "tool", "check", "reason"),
    [
        ({"insertion_mm": 0.3}, {}, "engagement", "insufficient_engagement"),
        ({}, {"tip_length_mm": 0.8, "extension_mm": 2}, "engagement", "insufficient_engagement"),
        ({}, {"bit_af_mm": 2.3}, "profile", "undersized_bit"),
        ({"maximum_af_gap_mm": 1.5}, {"bit_af_mm": 1.2}, "profile", "free_rotation"),
        ({"offset_mm": [0.002, 0]}, {}, "profile", "noncoaxial"),
    ],
)
def test_clear_route_is_insufficient(options, tool, check, reason):
    args = kit.example("driver_access")["args"]
    args.update(options)
    args["driver"].update(tool)
    r = kit.driver_access(**args)
    assert r["access"]["status"] == r["endpoint"]["status"] == "pass"
    assert r["status"] == r[check]["status"] == "fail" and reason in r[check]["reasons"]


@pytest.mark.parametrize(
    ("options", "bit", "check", "reason"),
    [
        ({"angle_deg": 30}, 2.42, "profile", "phase_interference"),
        ({}, 2.65, "profile", "oversized_bit"),
        ({"insertion_mm": 1.6}, 2.42, "engagement", "bottomed"),
    ],
)
def test_seated_collision_with_the_actual_target(options, bit, check, reason):
    request = kit.example("driver_access")
    request["args"].update(options)
    request["args"]["driver"]["bit_af_mm"] = bit
    r = kit.run(request)
    assert r["status"] == r["endpoint"]["status"] == r["access"]["status"] == "fail"
    assert reason in r[check]["reasons"]
    hit = next(p for p in r["access"]["pairs"] if p["instance"] == r["target"])
    assert hit["witness"]["interference_mm3"] == pytest.approx(r["endpoint"]["interference_mm3"])
    if bit == 2.65:
        assert r["endpoint"]["interference_mm3"] == pytest.approx(0.869706012)
    elif reason == "bottomed":
        assert r["engagement"]["floor_gap_mm"] == pytest.approx(-0.1)


def test_a_handle_can_hit_a_neighbor_only_midway(box):
    args = kit.example("driver_access")["args"]
    args["driver"]["holder_height_mm"] = 2
    args["travel_mm"] = 8
    # The handle spans Z=21.1..23.1 at the start, 13.1..15.1 at the end.
    args["assembly"]["parts"]["guard"] = box([2, 2, 1], [2, -1, 17.5])
    before = deepcopy(args)
    r = kit.driver_access(**args)
    assert args == before
    assert r["status"] == "fail" and r["endpoint"]["status"] == "pass"
    pairs = {p["instance"]: p for p in r["access"]["pairs"]}
    assert pairs["bolt"]["coverage"] == "complete"
    assert pairs["guard"]["witness"]["t"] == 0.5
    assert pairs["guard"]["witness"]["interference_mm3"] == pytest.approx(4)


def test_installed_request_replays_and_preserves_unknown(monkeypatch, capsys):
    request = kit.example("driver_access")
    request["args"]["refine"] = 0
    monkeypatch.setattr(sys, "stdin", io.StringIO(json.dumps(request)))
    assert main(["run", "-"]) == 3
    r = loads(capsys.readouterr().out)
    assert r["status"] == r["access"]["status"] == "unknown"
    assert r["engagement"]["status"] == r["endpoint"]["status"] == "pass"
    assert r["access"] == check_tool(request["args"]["assembly"], r["request"])
    assert r["access"]["pairs"][0]["unresolved"]
    assert r["request_id"] == kit.run(request)["request_id"]
    assert (
        "frame"
        not in kit.capabilities()["operations"]["driver_access"]["driver_fields"]["defaults"]
    )


@pytest.mark.parametrize(
    ("item", "options"),
    [
        ("M6-flat", {"socket_depth_mm": 1}),
        ("M6-cap", {"socket_depth_mm": 6}),
        ("M6-cap", {"socket_depth_mm": True}),
        ("M6-cap", {"socket_depth_mm": -1}),
        ("M6-cap", {"socket_phase_deg": 1}),
        ("M6-cap", {"socket_depth_mm": 3, "socket_phase_deg": math.nan}),
    ],
)
def test_invalid_socket(item, options):
    with pytest.raises(ModelError):
        kit.hardware(item, **options)


@pytest.mark.parametrize(
    ("options", "tool"),
    [
        ({"target": "screw"}, {}),
        ({"travel_mm": 1.3}, {}),
        ({"socket_depth_mm": None}, {}),
        ({"minimum_engagement_mm": 0}, {}),
        ({"maximum_af_gap_mm": -1}, {}),
        ({"insertion_mm": math.inf}, {}),
        ({"offset_mm": [0, 0, 0]}, {}),
        ({"angle_deg": True}, {}),
        ({"refine": False}, {}),
        ({}, {"frame": Frame().to_dict()}),
        ({}, {"bit_af_mm": 0}),
        ({}, {"extension_mm": None}),
        ({}, {"tip_length_mm": None}),
        ({}, {"tip_length_mm": 11.4}),
        ({}, {"holder_mm": 2}),
        ({}, {"extra": 2}),
    ],
)
def test_invalid_driver_requests(options, tool):
    args = kit.example("driver_access")["args"]
    args.update(options)
    args["driver"].update(tool)
    with pytest.raises(ModelError):
        kit.driver_access(**args)
