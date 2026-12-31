"""Check interactions that are invisible when auditing bolts in isolation."""

import json
import math
from copy import deepcopy

import pytest

import os_mech_kit as kit
from os_mech import Frame, ModelError, audit, build, loads
from os_mech_kit.cli import main


def _rows(spacing, world=None):
    if world is None:
        world = Frame.identity()
    return [
        {
            "id": label,
            "thickness_mm": 12,
            "frame": world.compose(Frame(origin=(x, 0, 0))).to_dict(),
        }
        for label, x in [("left", -spacing / 2), ("right", spacing / 2)]
    ]


def _checks(group):
    return {c.get("id", c["kind"]): c for c in [*group["checks"], *group["audit"]["checks"]]}


def _tools(group):
    return {
        c["id"]: {p["instance"]: p for p in c["pairs"]}
        for c in group["audit"]["checks"]
        if c["kind"] == "tool_access"
    }


def test_discover_and_replay_complete_group_via_cli(examples, capsys):
    path = examples / "group.json"
    operation = kit.capabilities()["operations"]["fastener_group"]
    assert operation["required"] == ["stock", "joints"]
    fields = operation["joint_fields"]
    assert fields["required"] == ["id", "thickness_mm"]
    assert fields["defaults"]["screw"] == "M6-cap"
    assert "obstacles" not in fields["defaults"]
    assert main(["run", str(path)]) == 0
    group = loads(capsys.readouterr().out)
    assert group["status"] == "pass" and group["schema"] == "os-mech-kit/fastener-group/1"
    assert group["catalog_id"] == kit.catalog()["catalog_id"]
    assert group["request_id"].startswith("sha256:")
    scene = group["assembly"]
    original = loads(path.read_text(encoding="utf-8"))["args"]["stock"]
    plate = build(scene["parts"]["plate"])
    assert plate.design_id == group["design_id"]
    assert build(original).design_id == group["stock_id"]
    assert plate.volume_mm3 == pytest.approx(48 * 34 * 12 - 2 * math.pi * 3.3**2 * 12)
    left, right = group["joints"]
    assert [left["operation_id"], right["operation_id"]] == ["bolt_hole", "bolt_hole.2"]
    assert left["stock_id"] == group["stock_id"]
    assert left["design_id"] == right["stock_id"]
    assert right["design_id"] == group["design_id"]
    assert right["hardware_sources"]["washer"]["origin"] == "catalog"
    assert left["seat_ids"] == ["left.head_seat", "left.washer_seat"]
    assert _checks(group)["static_pairs"]["pair_count"] == math.comb(8, 2)
    assert _checks(group)["hole_pairs"]["pair_count"] == 1
    tools = _tools(group)
    assert set(tools) == {"left.driver", "right.driver", "left.nut_socket", "right.nut_socket"}
    assert all(set(pairs) == set(scene["parts"]) for pairs in tools.values())
    replay = audit(scene, group["policy"])
    assert replay["status"] == "pass"
    assert replay["subject_id"] == group["audit"]["subject_id"]
    assert replay["requirements_id"] == group["audit"]["requirements_id"]


def test_independent_successes_hide_washer_interference(box):
    rows = _rows(10)
    stock = box()
    original = deepcopy((rows, stock))
    for row in rows:
        assert kit.fastener_joint(stock, 12, frame=row["frame"])["status"] == "pass"
    group = kit.fastener_group(stock, rows)
    assert (rows, stock) == original
    assert group["status"] == "fail"
    assert _checks(group)["installed"]["status"] == "fail"
    assert all(row["local_status"] == "pass" for row in group["joints"])
    assert _checks(group)["hole_pairs"]["status"] == "pass"
    pairs = _checks(group)["static_pairs"]["witnesses"]
    washer = next(p for p in pairs if {p["left"], p["right"]} == {"left.washer", "right.washer"})
    assert washer["status"] == "fail"
    # Lens of two radius-6 disks with 10 mm center spacing, clear of either bore.
    common = (72 * math.acos(5 / 6) - 5 * math.sqrt(44)) * 1.6
    assert washer["interference_mm3"] == pytest.approx(common)
    assert "left.nut_socket" in group["unchecked"]
    assert not any(
        pair["left"].startswith("left.") and pair["right"].startswith("right.")
        for pair in group["policy"]["contacts"]
    )


def test_nut_socket_can_hit_neighbor_without_static_collision(examples):
    args = loads((examples / "group.json").read_text(encoding="utf-8"))["args"]
    for row, x in zip(args["joints"], (-6.5, 6.5), strict=True):
        row["frame"]["origin"][0] = x
    group = kit.fastener_group(**args)
    assert group["status"] == "fail"
    assert _checks(group)["static_pairs"]["status"] == "pass"
    assert _checks(group)["left.driver"]["status"] == "pass"
    pairs = _tools(group)["left.nut_socket"]
    assert pairs["left.nut"]["status"] == pairs["guard"]["status"] == "pass"
    assert pairs["right.nut"]["witness"]["interference_mm3"] > 0


@pytest.mark.parametrize("tall", [False, True])
def test_horizontal_installation_neighbor_blocks_driver_only_with_tall_head(box, tall):
    pose = Frame(origin=(32, -8, 5), x=(0, 1, 0), z=(1, 0, 0))
    plate = box()
    plate["features"].append(
        {"op": "transform", "id": "placed", "source": plate["result"], "frame": pose.to_dict()}
    )
    plate["result"] = "placed"
    rows = _rows(13, pose)
    rows[0]["driver"] = {"reach_mm": 1}
    rows[1]["screw"] = {
        **kit.catalog()["hardware"]["M6-cap"],
        "name": "custom head",
        "source": "fixture",
        "head_height_mm": 10 if tall else 6,
    }
    group = kit.fastener_group(plate, rows)
    assert _checks(group)["static_pairs"]["status"] == "pass"
    assert group["joints"][1]["hardware_sources"]["screw"]["origin"] == "caller"
    assert _checks(group)["left.driver"]["approach"]["offset"] == [15, 0, 0]
    blocked = _tools(group)["left.driver"]["right.screw"]
    assert group["status"] == blocked["status"] == ("fail" if tall else "pass")


def test_later_hole_removes_prior_support_without_overlapping_bores(box):
    group = kit.fastener_group(box(), _rows(9))
    checks = _checks(group)
    assert checks["hole_pairs"]["status"] == "pass"
    for label in ("left", "right"):
        assert checks[label]["status"] == "pass"
        assert checks[label + ".head_seat"]["status"] == "pass"
        seat = checks[label + ".washer_seat"]
        assert seat["status"] == "fail" and seat["instances"][0]["outside_mm3"] > 0


@pytest.mark.parametrize("spacing, outcome", [(6, "fail"), (6.6, "unknown")])
def test_hole_pair_evidence_includes_overlap_and_tangency(box, spacing, outcome):
    group = kit.fastener_group(box(), _rows(spacing))
    pairs = _checks(group)["hole_pairs"]
    assert pairs["status"] == outcome
    witness = pairs["witnesses"][0]
    assert (witness["left"], witness["right"]) == ("left", "right")
    assert (witness["interference_mm3"] > 0) == (outcome == "fail")
    assert group["status"] == "fail"  # Installed hardware definitely interferes.


def test_group_retains_independent_limits_and_distinct_reserved_ids(box):
    stock = box()
    stock["features"][0]["id"] = stock["result"] = "bolt_hole.2.tool"
    rows = _rows(20)
    rows[1].update(operation_id="bolt_hole", minimum_protrusion_mm=2)
    rows[0].update(minimum_clearance_mm=0.25)
    group = kit.fastener_group(stock, rows)
    assert group["audit"]["status"] == "pass"
    assert group["status"] == "fail"
    assert [r["operation_id"] for r in group["joints"]] == ["bolt_hole.3", "bolt_hole"]
    failures = [
        [c["kind"] for c in row["checks"] if c["status"] == "fail"] for row in group["joints"]
    ]
    assert failures == [["radial_clearance"], ["protrusion"]]


def test_three_bolts_including_opposed_center_and_one_bolt_subset(box):
    rows = _rows(30)
    opposite = Frame(origin=(0, 0, -12), z=(0, 0, -1))
    rows.insert(1, {"id": "middle", "thickness_mm": 12, "frame": opposite})
    group = kit.fastener_group(box(), rows)
    checks = _checks(group)
    assert group["status"] == "pass"
    assert checks["middle.driver"]["approach"]["offset"] == [0, 0, -15]
    assert checks["hole_pairs"]["pair_count"] == 3
    assert checks["static_pairs"]["pair_count"] == math.comb(10, 2)
    assert _tools(group)["left.driver"]["right.nut"]["status"] == "pass"
    single = kit.fastener_group(box(), rows[:1])
    assert single["status"] == "pass"
    assert _checks(single)["hole_pairs"]["status"] == "not_run"


def test_common_guard_blocks_only_one_driver_in_transit(box):
    rows = _rows(20)
    rows[1]["driver"] = {"travel_mm": 30}
    guard = box((3, 3, 1), (16, 0, 46))
    group = kit.fastener_group(box(), rows, obstacles={"guard": guard})
    assert _checks(group)["static_pairs"]["status"] == "pass"
    assert _tools(group)["left.driver"]["guard"]["status"] == "pass"
    witness = _tools(group)["right.driver"]["guard"]["witness"]
    assert 0 < witness["t"] < 1 and witness["interference_mm3"] > 0
    assert group["status"] == "fail"


def test_closed_rows_and_unique_names(box, tmp_path, capsys):
    one, two = _rows(20)
    for invalid in [
        [],
        [one, one],
        [one, {**two, "id": "LEFT"}],
        [one, {**two, "operation_id": " "}],
        [dict(one, operation_id="a"), dict(two, operation_id="a")],
        [dict(one, operation_id="a.tool"), dict(two, operation_id="a")],
        [dict(one, obstacles={})],
        [dict(one, stock=box())],
        [{"thickness_mm": 12}],
        [{"id": "upper"}],
        [dict(one, thickness_mm=True)],
    ]:
        with pytest.raises(ModelError):
            kit.fastener_group(box(), invalid)
    for name in ["plate", "right.washer", "LEFT.SCREW"]:
        with pytest.raises(ModelError) as exc:
            kit.fastener_group(box(), [one, two], obstacles={name: box()})
        assert exc.value.code == "duplicate_id"
    req = {
        "schema": "os-mech-kit/request/1",
        "units": "mm",
        "op": "fastener_group",
        "args": {"stock": box(), "joints": [one, one]},
    }
    path = tmp_path / "duplicate.json"
    path.write_text(json.dumps(req), encoding="utf-8")
    assert main(["run", str(path)]) == 2
    assert loads(capsys.readouterr().out)["error"]["code"] == "duplicate_id"


@pytest.mark.parametrize("spacing, code", [(10, 1), (12, 3)])
def test_cli_distinguishes_overlap_and_unlisted_contact(box, tmp_path, capsys, spacing, code):
    req = {
        "schema": "os-mech-kit/request/1",
        "units": "mm",
        "op": "fastener_group",
        "args": {"stock": box(), "joints": _rows(spacing)},
    }
    path = tmp_path / "interference.json"
    path.write_text(json.dumps(req), encoding="utf-8")
    assert main(["run", str(path)]) == code
    group = loads(capsys.readouterr().out)
    assert group["status"] == _checks(group)["static_pairs"]["status"]
    assert group["status"] == ("fail" if code == 1 else "unknown")
