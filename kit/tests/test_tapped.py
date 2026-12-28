"""Acceptance checks on installed smooth envelopes with separately declared thread intent."""

import io
import json
import math
import sys
from copy import deepcopy
from decimal import Decimal

import pytest
from os_mech import Assembly, Frame, ModelError, check_tool, loads

import os_mech_kit as kit
from os_mech_kit.cli import main


@pytest.fixture
def args():
    return kit.example("tapped_joint")["args"]


def _pose(z=0, x=0):
    return Frame(origin=(x, 0, z)).to_dict()


def _part(args, key):
    return args["assembly"]["parts"][key]


def _stock(args):
    return _part(args, "boss")["features"][0]


def _cap(args):
    return _part(args, "M4x12")["features"][0]["profile"]


def _rebase(args, part, offset):
    """Change a turned part's coordinates while retaining its installed stations."""
    for point in _part(args, part)["features"][0]["profile"]:
        point[1] = float(Decimal(str(point[1])) + Decimal(str(offset)))
    instance = next(i for i in args["assembly"]["instances"] if i["part"] == part)
    instance["frame"] = _pose(-offset)
    if part == "M4x12":
        args["frame"] = _pose(offset)


def _through(args):
    _stock(args)["profile"] = [[2.02, -10], [8, -10], [8, -4], [2.02, -4]]
    args.update(
        end="through", thread_depth_mm=6, minimum_engagement_mm=5, minimum_bottom_clearance_mm=0
    )


def _control():
    return dict(
        item=dict(
            kind="cap_screw",
            name="M4 pass/fail fixture",
            source="test dimensions",
            designation="M4",
            head_mm=7,
            head_height_mm=4,
            socket_af_mm=3,
            length_mm=12,
        )
    )


def test_measured_stations_and_geometry_replay(args):
    before = deepcopy(args)
    r = kit.tapped_joint(**args)
    assert args == before
    assert r["status"] == r["stack_status"] == "pass"
    assert [s["station_mm"] for s in r["seats"]] == pytest.approx([0, 1, 4])
    assert [s["thickness_mm"] for s in r["layers"]] == pytest.approx([1, 3])
    assert r["shank"]["tip_mm"] == 12 and r["shank"]["end_mm"] == pytest.approx(11.8)
    assert r["engagement"]["effective_mm"] == pytest.approx(7.8)
    assert r["bottom"]["clearance_mm"] == pytest.approx(1)
    assert r["driver"]["status"] == r["reference"]["status"] == "not_run"
    assert r["intervals"]["complete"] and r["pose_id"] == r["shaft_clearance"]["pose_id"]
    assert r["shaft_clearance"]["pair_count"] == 3
    assert all(len(s["samples"]) == 4 and s["contact"]["status"] == "pass" for s in r["seats"])
    assert r["material"]["status"] == "pass"
    assert all(q["status"] == "pass" for part in r["material"]["parts"] for q in part["checks"])
    scene = Assembly(args.pop("assembly"))
    assert r == kit.tapped_joint(scene, **args)


def test_stepped_receiver_entry_precedes_load_shoulder(args):
    # The boss projects 2.8 above the clamp shoulder, within the cover's larger hole.
    _part(args, "plate")["features"][1]["radius"] = 3.1
    args["seat_radii_mm"] = [2.7, 3.3, 4.25]
    _stock(args)["profile"] = [
        [0, -16],
        [8, -16],
        [8, -4],
        [3, -4],
        [3, -1.2],
        [2.02, -1.2],
        [2.02, -13],
        [0, -13],
    ]
    args.update(thread_depth_mm=11, minimum_engagement_mm=10)
    r = kit.tapped_joint(**args)
    assert r["status"] == "pass"
    assert r["seats"][-1]["station_mm"] == pytest.approx(4)
    assert r["bore"]["start_mm"] == pytest.approx(1.2)
    assert r["engagement"]["effective_mm"] == pytest.approx(10.6)


def test_thread_windows_use_full_diameter_end_and_limit_by_first_land(args):
    args.update(thread_start_mm=1, thread_depth_mm=6, external_length_mm=4, minimum_engagement_mm=3)
    r = kit.tapped_joint(**args)
    assert r["status"] == "pass"
    assert r["engagement"]["internal_mm"] == pytest.approx([5, 11])
    assert r["engagement"]["external_mm"] == pytest.approx([7.8, 11.8])
    assert r["engagement"]["effective_mm"] == pytest.approx(3.2)
    for changes, reason in [
        ({"minimum_engagement_mm": 3.3}, "insufficient_engagement"),
        ({"thread_depth_mm": 8.1}, "thread_depth_exceeds_bore"),
        ({"external_length_mm": 11.9}, "external_length_exceeds_shank"),
    ]:
        q = kit.tapped_joint(**{**args, **changes})
        assert q["status"] == "fail" and reason in q["engagement"]["reasons"]
        assert q["criteria_id"] != r["criteria_id"] and q["assembly_id"] == r["assembly_id"]


@pytest.mark.parametrize(
    ("options", "minimum", "effective", "verdict"),
    [
        (
            {"thread_start_mm": 1.1, "thread_depth_mm": 4.2},
            math.nextafter(4.2, math.inf),
            4.2,
            "fail",
        ),
        ({"thread_start_mm": 1.1, "thread_depth_mm": 4.2}, 4.2, 4.2, "pass"),
        ({"external_length_mm": 1e-15}, 1.7e-15, 1e-15, "fail"),
        ({"external_length_mm": 1e-15}, 1e-15, 1e-15, "unknown"),
        ({"external_length_mm": 1e-5}, 1e-5, 1e-5, "pass"),
        ({"external_length_mm": 4.19}, 4.19, 4.19, "pass"),
        ({"external_length_mm": math.nextafter(4.19, 0)}, 4.19, math.nextafter(4.19, 0), "fail"),
        ({"thread_start_mm": 1.2, "thread_depth_mm": 7.8}, 6.6, 6.6, "pass"),
    ],
)
def test_exact_declared_thread_windows(args, options, minimum, effective, verdict):
    args.update(**options, minimum_engagement_mm=minimum)
    r = kit.tapped_joint(**args)
    assert r["status"] == r["engagement"]["status"] == verdict
    assert r["engagement"]["effective_mm"] == effective
    if verdict == "fail":
        assert r["engagement"]["margin_mm"] < 0
        assert "insufficient_engagement" in r["engagement"]["reasons"]
    if verdict == "unknown":
        assert r["engagement"]["unresolved"] == ["overlap_resolution"]


@pytest.mark.parametrize("angle", [0, 28, 42])
def test_equal_clearance_and_engagement_survive_rigid_rotation(args, angle):
    profile = _stock(args)["profile"]
    profile[-2][1] = profile[-1][1] = -12.2
    args.update(minimum_bottom_clearance_mm=0.2, minimum_engagement_mm=7.8)
    for instance in args["assembly"]["instances"]:
        instance["frame"] = Frame.axis_angle((1, 2, 3), angle, origin=(21, 51, 2)).to_dict()
    result = kit.tapped_joint(**args)
    assert result["status"] == "pass"
    assert result["bottom"]["clearance_mm"] == 0.2
    assert result["engagement"]["effective_mm"] == 7.8
    args["minimum_bottom_clearance_mm"] = math.nextafter(0.2, math.inf)
    assert kit.tapped_joint(**args)["bottom"]["status"] == "fail"


@pytest.mark.parametrize(
    ("z", "angle", "offset"),
    [
        (0, 0, 1e-10),
        (17_000, 0, 1e-10),
        (17_000, 0, -1e-10),
        (17_000, 28, 0),
        (17_000, 28, 1e-10),
        (100_000, 0, 0),
        (100_000, 0, 1e-9),
        (100_000, 0, 1e-12),  # Less than half an ulp of the world origin.
    ],
)
def test_world_translation_cannot_hide_a_wrong_head_station(args, z, angle, offset):
    for instance in args["assembly"]["instances"]:
        instance["frame"] = Frame.axis_angle((1, 2, 3), angle, origin=(0, 0, z)).to_dict()
    args.update(frame=_pose(offset), minimum_bottom_clearance_mm=1, minimum_engagement_mm=7.8)
    result = kit.tapped_joint(**args)
    seat = result["seats"][0]
    assert seat["contact"]["status"] == "pass"
    assert result["bottom"]["status"] == result["engagement"]["status"] == "pass"
    assert result["status"] == seat["status"] == ("unknown" if offset else "pass")
    for sample in seat["samples"]:
        assert sample["exit_mm"] == pytest.approx(offset, abs=1e-14)
        assert sample["reason"] == ("wrong_station" if offset else "bearing")


@pytest.mark.parametrize(
    ("shift", "floor", "depth", "gap"), [(100, 12.3, 8.3, 0.3), (150, 12.2, 8.2, 0.2)]
)
def test_rebased_cylinders_preserve_exact_and_next_limits(args, shift, floor, depth, gap):
    profile = _stock(args)["profile"]
    profile[-2][1] = profile[-1][1] = -floor
    _rebase(args, "boss", 100)
    _rebase(args, "M4x12", shift)
    limits = dict(
        minimum_bottom_clearance_mm=gap,
        minimum_engagement_mm=7.8,
        thread_depth_mm=depth,
        external_length_mm=11.8,
    )
    exact = kit.tapped_joint(**{**args, **limits})
    assert exact["status"] == "pass"
    assert exact["bottom"]["clearance_mm"] == gap
    assert exact["engagement"]["effective_mm"] == 7.8
    assert exact["bottom"]["projection_error_mm"] == exact["engagement"]["projection_error_mm"] == 0
    larger = {k: math.nextafter(v, math.inf) for k, v in limits.items()}
    result = kit.tapped_joint(**{**args, **larger})
    assert (
        result["status"] == result["bottom"]["status"] == result["engagement"]["status"] == "fail"
    )
    assert result["bottom"]["reason"] == "bottom_clearance"
    assert set(result["engagement"]["reasons"]) == {
        "external_length_exceeds_shank",
        "thread_depth_exceeds_bore",
        "insufficient_engagement",
    }


def test_rebased_tip_and_floor_share_a_rotated_parent(args):
    _cap(args)[0][1] = _cap(args)[1][1] = -12.1
    _stock(args)["profile"][-2][1] = _stock(args)["profile"][-1][1] = -12.3
    _rebase(args, "boss", 150)
    _rebase(args, "M4x12", 100)
    for instance in args["assembly"]["instances"]:
        if instance["id"] == "ring":
            instance["frame"] = Frame.axis_angle((1, 2, 3), 28, origin=(21, 51, 2)).to_dict()
        else:
            instance["parent"] = "ring"
    args.update(minimum_bottom_clearance_mm=0.2, minimum_engagement_mm=7.8)
    result = kit.tapped_joint(**args)
    assert result["status"] == "pass"
    assert result["shank"]["tip_mm"] == 12.1
    assert result["bottom"]["clearance_mm"] == 0.2
    args["minimum_bottom_clearance_mm"] = math.nextafter(0.2, math.inf)
    assert kit.tapped_joint(**args)["bottom"]["status"] == "fail"


def test_distant_origin_keeps_the_native_centerline_cross_check(args):
    _cap(args)[0][1] = _cap(args)[1][1] = -12.1
    _stock(args)["profile"][-2][1] = _stock(args)["profile"][-1][1] = -12.3
    _rebase(args, "M4x12", 100_000)
    _rebase(args, "boss", -10_000)
    args["minimum_bottom_clearance_mm"] = 0.2
    result = kit.tapped_joint(**args)
    assert result["status"] == "pass"
    assert result["shank"]["tip_mm"] == 12.1
    assert result["bottom"]["floor_mm"] == 12.3
    assert result["bottom"]["clearance_mm"] == 0.2
    args["minimum_bottom_clearance_mm"] = math.nextafter(0.2, math.inf)
    assert kit.tapped_joint(**args)["bottom"]["status"] == "fail"


def test_decimal_origins_survive_signed_axis_permutation(args):
    _stock(args)["profile"][-2][1] = _stock(args)["profile"][-1][1] = -12.2
    _rebase(args, "boss", -0.1)
    _rebase(args, "M4x12", 0.3)
    # The receiver's under-head coordinate is (99.8 + 0.3) - 100.2 = -0.1.
    turn = Frame.axis_angle((1, 0, 0), 90)
    for instance, z in zip(args["assembly"]["instances"], (99.8, 100.1, 100.1, 100.2), strict=True):
        instance["frame"] = turn.compose(Frame(origin=(0, 0, z))).to_dict()
    args.update(minimum_bottom_clearance_mm=0.2, minimum_engagement_mm=7.8, thread_depth_mm=8.2)
    result = kit.tapped_joint(**args)
    assert result["status"] == "pass"
    assert result["engagement"]["internal_mm"] == [4, 12.2]
    assert result["bottom"]["clearance_mm"] == 0.2


def test_axial_joint_rotation_preserves_direct_limits(args):
    args["assembly"]["instances"][-1]["joint"] = dict(
        type="revolute", axis=[0, 0, 1], pivot=[0, 0, 3], limits=[0, 90], value=28
    )
    args.update(minimum_bottom_clearance_mm=1, minimum_engagement_mm=7.8)
    assert kit.tapped_joint(**args)["status"] == "pass"
    args["minimum_engagement_mm"] = math.nextafter(7.8, math.inf)
    assert kit.tapped_joint(**args)["engagement"]["status"] == "fail"


@pytest.mark.parametrize(("travel", "check"), [(1e-16, "bottom"), (-1e-16, "engagement")])
def test_judgment_precedes_rounding_public_stations(args, travel, check):
    args["assembly"]["instances"][-1]["joint"] = dict(
        type="prismatic", axis=[0, 0, 1], limits=[-1, 1], value=travel
    )
    args.update(minimum_bottom_clearance_mm=1, minimum_engagement_mm=7.8)
    result = kit.tapped_joint(**args)
    assert result["bore"]["start_mm"] == 4 and result["bore"]["end_mm"] == 13
    assert result[check]["margin_mm"] == -1e-16
    assert result["status"] == result[check]["status"] == "fail"


@pytest.mark.parametrize("over", [False, True])
def test_oblique_origins_cannot_gain_precision_from_a_cardinal_product(args, over):
    _stock(args)["profile"][-2][1] = _stock(args)["profile"][-1][1] = -12.2
    _rebase(args, "boss", 100)
    # R^-1 R rounds to an axis-aligned direction. The projected translation
    # still depends on the rounded components of two different placements.
    turn = Frame.axis_angle((1, 0, 0), 28)
    for instance in args["assembly"]["instances"]:
        local = Frame.from_dict(instance["frame"]) if "frame" in instance else Frame.identity()
        instance["frame"] = turn.compose(local).to_dict()
    args.update(
        minimum_bottom_clearance_mm=math.nextafter(0.2, math.inf) if over else 0.2,
        minimum_engagement_mm=math.nextafter(7.8, math.inf) if over else 7.8,
    )
    result = kit.tapped_joint(**args)
    assert result["status"] == "unknown"
    for check in ("bottom", "engagement"):
        assert result[check]["status"] == "unknown"
        assert result[check]["projection_error_mm"] > 0


def _offset_fixture(args, box, target, offset):
    """Mount one occurrence on two nested fixtures with opposite tilts."""
    assembly = args["assembly"]
    assembly["parts"]["fixture"] = box([2, 2, 2], [-1, 49, -1])
    base = Frame(origin=(-0.8 * offset, 0, 0.6 * offset), x=(0.8, 0, -0.6), z=(0.6, 0, 0.8))
    arm = Frame(origin=(offset, 0, 0), x=(0.8, 0, 0.6), z=(-0.6, 0, 0.8))
    nodes = assembly["instances"]
    nodes.extend(
        [
            dict(id="base", part="fixture", frame=base.to_dict()),
            dict(id="arm", part="fixture", parent="base", frame=arm.to_dict()),
        ]
    )
    next(n for n in nodes if n["id"] == target)["parent"] = "arm"
    return nodes


@pytest.mark.parametrize(("target", "offset"), [("post", 27309), ("cap", -27309)])
def test_hidden_ancestor_displacement_exceeds_the_apparent_margin(args, box, target, offset):
    nodes = _offset_fixture(args, box, target, offset)
    # Both world origins round to zero. In decimal the receiver is 2e-12 mm
    # farther from the head, more than the apparent 1e-12 mm of spare length.
    z = Decimal(str(nodes[-2]["frame"]["origin"][2])) - Decimal("0.6") * offset
    assert abs(z) == Decimal("2e-12")
    args["minimum_engagement_mm"] = 7.799999999999
    result = kit.tapped_joint(**args)
    assert result["status"] == result["engagement"]["status"] == "unknown"
    assert result["engagement"]["projection_error_mm"] >= abs(z)


def test_decimal_cancellation_is_not_a_proven_violation(args, box):
    nodes = _offset_fixture(args, box, "post", 20_002)
    # The exact decimal displacement is zero. The composed binary64 origin
    # can retain a small positive Z, which would make the clearance fail.
    nodes[-2]["frame"]["origin"] = [-16_001.6, 0, 12_001.2]
    args.update(minimum_bottom_clearance_mm=1, minimum_engagement_mm=7.8)
    result = kit.tapped_joint(**args)
    assert (
        result["status"]
        == result["bottom"]["status"]
        == result["engagement"]["status"]
        == "unknown"
    )


@pytest.mark.parametrize(("target", "offset"), [("cap", 27309), ("post", -27309)])
def test_hidden_fixture_offsets_under_a_rotated_world(args, box, target, offset):
    nodes = _offset_fixture(args, box, target, offset)
    for node in nodes:
        node.setdefault("parent", "world")
    world = Frame.axis_angle((1, 2, 3), 28, origin=(21, 51, 2))
    nodes.append(dict(id="world", part="fixture", frame=world.to_dict()))
    args["minimum_bottom_clearance_mm"] = 0.999999999999
    result = kit.tapped_joint(**args)
    assert result["status"] == result["bottom"]["status"] == "unknown"
    assert result["bottom"]["projection_error_mm"] >= abs(result["bottom"]["margin_mm"])


def test_only_participating_frames_affect_the_projection(args, box):
    # Scaling the stored direction by a power of two cancels the translation
    # exactly, so the projection test has a seated receiver.
    nodes = _offset_fixture(args, box, "post", 16_384)
    args.update(minimum_bottom_clearance_mm=0.99999, minimum_engagement_mm=7.79999)
    loose = kit.tapped_joint(**args)
    assert loose["status"] == "pass"
    assert loose["engagement"]["projection_error_mm"] > 0
    nodes.append(dict(id="remote", part="fixture", frame=_pose(x=100_000_000)))
    args.update(minimum_bottom_clearance_mm=1.00001, minimum_engagement_mm=7.80001)
    strict = kit.tapped_joint(**args)
    for check in ("bottom", "engagement"):
        assert strict[check]["status"] == "fail"
        assert strict[check]["projection_error_mm"] == loose[check]["projection_error_mm"]
    args.update(minimum_bottom_clearance_mm=1, minimum_engagement_mm=7.8)
    exact = kit.tapped_joint(**args)
    assert exact["bottom"]["status"] == exact["engagement"]["status"] == "unknown"


@pytest.mark.parametrize("offset", [-27_309, 27_309])
def test_distinguish_a_shifted_seat_from_a_shared_fixture(args, box, offset):
    nodes = _offset_fixture(args, box, "post", offset)
    args.update(minimum_bottom_clearance_mm=0.99999, minimum_engagement_mm=7.79999)
    shifted = kit.tapped_joint(**args)
    # Distinct placements leave a real offset even though their rounded
    # world origins coincide. The bore remains cylindrical and flat-ended.
    assert shifted["bottom"]["status"] == shifted["engagement"]["status"] == "pass"
    assert shifted["bottom"]["reason"] == "measured_end"
    assert shifted["status"] == shifted["seats"][-1]["status"] == "unknown"
    rays = {line["id"]: line for line in shifted["intervals"]["segments"]}
    for sample in shifted["seats"][-1]["samples"]:
        assert sample["gap_mm"] * offset > 0
        assert rays[sample["segment"]]["gaps_mm"] == [sample["gap_mm"]]
    assert (shifted["bottom"]["floor_mm"] - 13) * offset > 0

    # With the same fixture for every occurrence the offset is common.
    for node in nodes[:4]:
        node["parent"] = "arm"
    args.update(minimum_bottom_clearance_mm=1, minimum_engagement_mm=7.8)
    common = kit.tapped_joint(**args)
    assert common["status"] == "pass"
    assert [s["station_mm"] for s in common["seats"]] == pytest.approx([0, 1, 4])
    assert all(s["minimum_gap_mm"] == s["maximum_gap_mm"] == 0 for s in common["seats"])
    assert common["bottom"]["clearance_mm"] == 1
    assert common["engagement"]["effective_mm"] == 7.8
    assert common["engagement"]["projection_error_mm"] == 0
    args.update(
        minimum_bottom_clearance_mm=math.nextafter(1, math.inf),
        minimum_engagement_mm=math.nextafter(7.8, math.inf),
    )
    strict = kit.tapped_joint(**args)
    assert strict["bottom"]["status"] == strict["engagement"]["status"] == "fail"


@pytest.mark.parametrize("kind", ["prismatic", "revolute"])
def test_joint_motion_can_hide_a_large_offset_in_the_installed_pose(args, kind):
    post = args["assembly"]["instances"][-1]
    if kind == "prismatic":
        value = 27309
        frame = Frame(origin=(-0.8 * value, 0, 0.6 * value))
        joint = dict(type=kind, axis=[0.8, 0, -0.6], limits=[0, 30_000], value=0)
    else:
        # A tiny turn about a remote pivot cancels a sub-millimetre offset.
        # Neither the installed nor the declared part origin exposes the pivot.
        value, axis, pivot = 1e-6, [0, 1, 0], [0, 0, 100_000]
        undo = Frame.axis_angle(axis, -value)
        origin = tuple(p - q for p, q in zip(pivot, undo.direction(pivot), strict=True))
        frame = Frame(origin, undo.x, undo.z)
        joint = dict(type=kind, axis=axis, pivot=pivot, limits=[0, 90], value=0)
    post.update(frame=frame.to_dict(), joint=joint)
    args.update(positions={"post": value}, minimum_engagement_mm=7.799999999999)
    result = kit.tapped_joint(**args)
    assert result["status"] == result["engagement"]["status"] == "unknown"
    assert result["engagement"]["projection_error_mm"] > 1e-12


def test_blind_length_and_exact_bottoming(args):
    args["minimum_bottom_clearance_mm"] = 0
    for length, gap in ((12, 1), (13, 0), (16, -3)):
        _cap(args)[:3] = [[0, -length], [1.8, -length], [2, -length + 0.2]]
        r = kit.tapped_joint(**args)
        assert r["bottom"]["clearance_mm"] == pytest.approx(gap)
        assert r["status"] == ("pass" if gap > 0 else "fail")
        if gap <= 0:
            assert r["bottom"]["reason"] == "bottomed"
    assert r["shaft_clearance"]["status"] == "fail"


def test_through_needs_open_passage_and_projecting_tip_space(args, box):
    _through(args)
    r = kit.tapped_joint(**args)
    assert r["status"] == "pass" and r["bottom"]["clearance_mm"] is None
    assert r["bottom"]["projection_mm"] == pytest.approx(2)
    assert r["engagement"]["effective_mm"] == 6
    assert kit.tapped_joint(**{**args, "end": "blind"})["bottom"]["reason"] == "no_floor"
    args["assembly"]["parts"]["shield"] = box([10, 10, 0.5], [-5, -5, -11.8])
    args["assembly"]["instances"].append({"id": "guard", "part": "shield"})
    blocked = kit.tapped_joint(**args)
    assert blocked["status"] == "fail"
    rows = blocked["shaft_clearance"]["checks"][0]["instances"]
    assert [q["instance"] for q in rows if q["status"] == "fail"] == ["guard"]


def test_positive_stock_after_tip_is_a_blind_hole(args):
    args.update(end="through", minimum_bottom_clearance_mm=0)
    r = kit.tapped_joint(**args)
    assert r["status"] == "fail" and r["bottom"]["reason"] == "blocked_exit"
    assert r["shaft_clearance"]["status"] == "pass"


@pytest.mark.parametrize(
    ("field", "value", "reason"),
    [
        ("internal", "M3", "major_mm"),
        ("internal", {"designation": "M4", "hand": "left"}, "hand"),
        ("internal", {"designation": "M4", "starts": 2}, "starts"),
        (
            "internal",
            {"name": "M4 fine", "source": "fixture", "major_mm": 4, "pitch_mm": 0.5},
            "pitch_mm",
        ),
    ],
)
def test_mismatched_thread_record(args, field, value, reason):
    args[field] = value
    r = kit.tapped_joint(**args)
    assert r["status"] == "fail" and reason in r["checks"][0]["differences"]


def test_swapping_both_roles_or_both_nominal_diameters_cannot_pass(args):
    args.update(
        external=dict(designation="M4", sex="internal"),
        internal=dict(designation="M4", sex="external"),
    )
    r = kit.tapped_joint(**args)
    assert r["status"] == "fail" and r["checks"][0]["reason"] == "reversed_thread_roles"
    args.update(external="M3", internal="M3")
    r = kit.tapped_joint(**args)
    assert r["status"] == "fail" and r["shank"]["reason"] == "major_diameter_mismatch"


def test_missing_misordered_and_floating_layers(args):
    doc = args["assembly"]
    r = kit.tapped_joint(**{**args, "layers": ["cover", "ring"]})
    assert r["status"] == "fail"
    doc["instances"][1]["frame"] = _pose(x=15)
    r = kit.tapped_joint(**args)
    assert r["status"] == "fail" and r["seats"][0]["samples"][0]["reason"] == "missing_layer"
    del doc["instances"][1]
    with pytest.raises(ModelError) as exc:
        kit.tapped_joint(**args)
    assert exc.value.code == "unknown_instance"


def test_floating_shoulder_has_correct_head_contact(args):
    args["assembly"]["instances"][-1]["frame"] = _pose(-0.05)
    r = kit.tapped_joint(**args)
    assert r["status"] == "fail"
    assert [s["status"] for s in r["seats"]] == ["pass", "pass", "fail"]
    assert r["seats"][-1]["maximum_gap_mm"] == pytest.approx(0.05)


def test_opposite_washer_errors_cannot_cancel_in_mean_thickness(args):
    ring, plate = _part(args, "washer"), _part(args, "plate")
    x, y = 2.7 * math.cos(math.pi / 16), 2.7 * math.sin(math.pi / 16)
    # Remove stock at -X, add it at +X and relieve the plate under the
    # protrusion. Neither interference nor pair contact detects this defect.
    for part, op, sign, half, z in (
        (ring, "cut", -1, 0.10, -1.1),
        (ring, "fuse", 1, 0.08, -1.2),
        (plate, "cut", 1, 0.10, -1.25),
    ):
        part["features"] += [
            dict(
                id=op + "_tool",
                op="box",
                origin=[sign * x - half, sign * y - half, z],
                size=[2 * half, 2 * half, 0.3],
            ),
            dict(id=op, op=op, left=part["result"], right=op + "_tool"),
        ]
        part["result"] = op
    r = kit.tapped_joint(**args)
    assert all(row["contact"]["status"] == "pass" for row in r["seats"])
    assert [s["back_mm"] for s in r["seats"][0]["samples"]] == pytest.approx([1.2, 1, 0.8, 1])
    assert [s["status"] for s in r["seats"][1]["samples"]] == ["fail", "pass", "fail", "pass"]
    layer = r["layers"][0]
    assert r["status"] == r["stack_status"] == layer["status"] == "fail"
    assert layer["reason"] == "uneven_layer"
    assert layer["exit_spread_mm"] == pytest.approx(0.4)
    assert layer["thickness_mm"] is None


def test_washer_faces_must_agree_across_both_radii(args):
    # Each ring separately has a planar back, at different depths.
    _part(args, "washer")["features"][0]["profile"] = [
        [2.2, -0.8],
        [2.85, -0.8],
        [2.85, -1],
        [4, -1],
        [4, 0],
        [2.2, 0],
    ]
    r = kit.tapped_joint(**args)
    assert r["status"] == "fail"
    assert r["layers"][0]["exit_spread_mm"] == pytest.approx(0.2)
    assert r["layers"][0]["thickness_mm"] is None


def test_unresolved_washer_boundary_does_not_supply_a_thickness(args):
    args["seat_radii_mm"][0] = 2.2
    r = kit.tapped_joint(**args)
    assert r["status"] == r["layers"][0]["status"] == "unknown"
    assert r["layers"][0]["thickness_mm"] is None
    assert r["layers"][0]["reason"] == "unresolved_layer"


def test_missing_annular_patch_between_station_samples(args):
    # None of the four rays touches this slot on the washer top.
    ring = _part(args, "washer")
    ring["features"] += [
        dict(id="slot", op="box", origin=[2.5, -0.05, -0.3], size=[0.5, 0.1, 0.4]),
        dict(id="damaged", op="cut", left="ring", right="slot"),
    ]
    ring["result"] = "damaged"
    r = kit.tapped_joint(**args)
    assert all(s["status"] == "pass" for s in r["seats"][0]["samples"])
    assert r["status"] == r["material"]["status"] == "fail"
    assert r["seats"][0]["status"] == "fail"
    washer = next(p for p in r["material"]["parts"] if p["instance"] == "ring")
    assert washer["checks"][0]["instances"][0]["outside_mm3"] > 0


def test_interrupted_and_partial_bore(args):
    boss = _part(args, "boss")
    boss["features"] += [
        dict(id="void", op="cylinder", origin=[0, 0, -8], height=1, radius=2.5),
        dict(id="damaged", op="cut", left="turned", right="void"),
    ]
    boss["result"] = "damaged"
    r = kit.tapped_joint(**args)
    assert r["status"] == "fail" and r["engagement"]["effective_mm"] == pytest.approx(3)
    assert "thread_depth_exceeds_bore" in r["engagement"]["reasons"]
    boss["features"][-2] = dict(id="void", op="box", origin=[1.7, -0.05, -8], size=[0.8, 0.1, 1])
    r = kit.tapped_joint(**args)
    assert r["status"] == "fail" and r["bore"]["reason"] == "incomplete_cylinder"


def test_pilot_and_oversize_bore_are_not_taps(args):
    assert kit.tapped_joint(**{**args, "maximum_radial_gap_mm": 0.02})["status"] == "pass"
    assert kit.tapped_joint(**{**args, "maximum_radial_gap_mm": 0.019999999})["status"] == "fail"
    for radius in (1.65, 2.2):
        _stock(args)["profile"][3][0] = _stock(args)["profile"][4][0] = radius
        r = kit.tapped_joint(**args)
        assert r["status"] == "fail" and r["bore"]["reason"] == "bore_clearance"


def test_bearing_and_wall_material_holes_between_probe_rays(args):
    # The void removes roof material behind the bore wall while leaving the
    # full inner cylinder and all four seats intact.
    boss = _part(args, "boss")
    boss["features"] += [
        dict(id="slot", op="box", origin=[2.08, -0.05, -9], size=[6.2, 0.1, 1]),
        dict(id="damaged", op="cut", left="turned", right="slot"),
    ]
    boss["result"] = "damaged"
    result = kit.tapped_joint(**args)
    assert result["status"] == result["bore"]["status"] == "fail"
    assert result["bore"]["regions"] == {"wall": "fail"}
    assert result["engagement"]["effective_mm"] is None


def test_off_axis_tip_cannot_gain_clearance_from_shorter_centerline(args):
    # Leave a narrow projecting rim around a recessed center.
    _cap(args)[:2] = [[0, -11.9], [1, -11.9], [1, -12], [1.8, -12]]
    r = kit.tapped_joint(**args)
    assert r["status"] == r["shank"]["status"] == "fail"
    assert r["shank"]["regions"]["shaft_limit"] == "fail"


def test_canonical_socket_match_is_optional_and_stricter_than_shank_fit(args):
    args["reference"] = {**_control(), "socket_depth_mm": 2}
    args["assembly"]["parts"]["M4x12"] = kit.hardware(**args["reference"])["design"]
    result = kit.tapped_joint(**args)
    assert result["status"] == result["reference"]["status"] == "pass"
    args["reference"]["socket_phase_deg"] = 1
    result = kit.tapped_joint(**args)
    assert result["status"] == result["reference"]["status"] == "fail"
    assert result["stack_status"] == "pass"


def test_direct_under_head_contact_without_intermediate_layers(args):
    _stock(args)["profile"] = [[0, -16], [8, -16], [8, 0], [2.02, 0], [2.02, -13], [0, -13]]
    doc = args["assembly"]
    doc["instances"] = [doc["instances"][0], doc["instances"][-1]]
    args.update(layers=[], seat_radii_mm=[2.7])
    out = kit.tapped_joint(**args)
    assert out["status"] == "pass" and out["layers"] == []


def test_unresolved_layer_event_on_otherwise_blocked_line_is_preserved(args):
    args["seat_radii_mm"][-1] = 4
    r = kit.tapped_joint(**args)
    assert r["status"] == "unknown"
    assert r["intervals"]["probe"]["status"] == "blocked"
    assert r["intervals"]["coverage"]["unresolved_pairs"] > 0


def test_poses_and_screw_local_frame(args):
    frame = Frame.axis_angle((1, 2, 3), 42, origin=(15, 3, 8))
    doc = args["assembly"]
    for i in doc["instances"]:
        i["frame"] = frame.to_dict()
    doc["instances"][0]["joint"] = dict(
        type="prismatic", axis=list(frame.z), limits=[0, 1], value=0
    )
    r = kit.tapped_joint(**args)
    assert r["status"] == "pass" and r["bottom"]["clearance_mm"] == pytest.approx(1)
    moved = kit.tapped_joint(**args, positions={"cap": 0.05})
    assert moved["status"] == "fail" and moved["pose_id"] != r["pose_id"]
    assert moved["criteria_id"] == r["criteria_id"]
    assert moved["seats"][0]["minimum_gap_mm"] == pytest.approx(0.05)
    local = Frame.axis_angle((1, 0, 0), 90, origin=(2, 3, 0))
    _part(args, "M4x12")["features"][0]["frame"] = local.to_dict()
    doc["instances"][0]["frame"] = frame.compose(local.inverse()).to_dict()
    assert kit.tapped_joint(**args, frame=local)["status"] == "pass"


def test_custom_driver_and_requested_reference_independent(args, box):
    tool = box([1, 1, 4], [-0.5, -0.5, 4.1])
    args["driver"] = dict(design=tool, travel_mm=3)
    args["reference"] = _control()
    r = kit.tapped_joint(**args)
    assert r["driver"]["status"] == r["stack_status"] == "pass"
    assert r["reference"]["status"] == r["status"] == "fail"
    assert r["driver"]["subject_id"] == r["pose_id"]
    assert check_tool(args["assembly"], r["driver"]["request"])["status"] == "pass"
    args["assembly"]["parts"]["M4x12"] = kit.hardware(_control()["item"])["design"]
    args["assembly"]["parts"]["bridge"] = box([5, 5, 0.4], [-2.5, -2.5, 9])
    args["assembly"]["instances"].append({"id": "overhead", "part": "bridge"})
    r = kit.tapped_joint(**args)
    assert r["reference"]["status"] == r["stack_status"] == "pass"
    assert r["driver"]["status"] == r["status"] == "fail"
    assert [s["instance"] for s in r["driver"]["pairs"] if s["status"] == "fail"] == ["overhead"]


def test_closed_inputs(args):
    scene = Assembly(args.pop("assembly"))
    for bad in (
        dict(layers="ring"),
        dict(layers=["cover", "cover"]),
        dict(end="far"),
        dict(seat_radii_mm=[2.7]),
        dict(seat_width_mm=True),
        dict(wall_mm=0),
        dict(thread_depth_mm=-1),
        dict(thread_start_mm=-1),
        dict(external_length_mm=-0.1),
        dict(maximum_radial_gap_mm=float("nan")),
        dict(minimum_engagement_mm=False),
        dict(end="through"),
        dict(reference={"item": "M6-cap", "extra": 1}),
        dict(driver={"design": {}, "travel_mm": 2, "frame": {}}),
    ):
        with pytest.raises(ModelError):
            kit.tapped_joint(scene, **{**args, **bad})


def test_cli_discovery_and_status_codes(capsys, monkeypatch):
    req = kit.example("tapped_joint")
    entry = kit.capabilities()["operations"]["tapped_joint"]
    assert entry["driver_fields"]["required"] == ["design", "travel_mm"]
    assert entry["reference_fields"]["required"] == ["item"]
    for change, code in (
        ({}, 0),
        ({"minimum_engagement_mm": 8}, 1),
        ({"seat_radii_mm": [2.7, 3, 4]}, 3),
        ({"extra": 3}, 2),
    ):
        payload = {**req, "args": {**req["args"], **change}}
        monkeypatch.setattr(sys, "stdin", io.StringIO(json.dumps(payload)))
        assert main(["run", "-"]) == code
        data = loads(capsys.readouterr().out)
        if code != 2:
            assert data["request_id"].startswith("sha256:")


@pytest.mark.parametrize("part", ["washer", "plate"])
def test_translation_preserves_a_seated_rim_even_with_different_bore_sizes(part):
    request = kit.example("tapped_joint")
    args = request["args"]
    if part == "washer":
        profile = _part(args, part)["features"][0]["profile"]
        profile[0][0] = profile[-1][0] = 2.4
    else:
        _part(args, part)["features"][1]["radius"] = 2.4
    for x in (0, 17000):
        for instance in args["assembly"]["instances"]:
            instance["frame"] = _pose(x=x)
        result = kit.run(request)
        assert result["status"] == "pass"
        assert all(s["status"] == "pass" for s in result["seats"])
