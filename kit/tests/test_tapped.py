"""Acceptance checks on installed smooth envelopes with separately declared thread intent."""

import io
import json
import sys
from copy import deepcopy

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
