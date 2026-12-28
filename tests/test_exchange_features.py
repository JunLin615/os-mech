"""Analytic recognition, dimension edits and material accounting on history-free solids."""

import json
import math
from copy import deepcopy

import pytest

from os_mech import Assembly, Frame, KernelError, ModelError, build
from os_mech.exchange import compare_cad, edit_bore, import_cad, recognize
from os_mech.references import resolve_reference


def stock():
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": [{"id": "base", "op": "box", "origin": [-20, -15, 0], "size": [40, 30, 8]}],
        "result": "base",
    }


def cut(doc, tool):
    key = str(len(doc["features"]))
    doc["features"].extend(
        [
            {"id": "tool" + key, **tool},
            {"id": "cut" + key, "op": "cut", "left": doc["result"], "right": "tool" + key},
        ]
    )
    doc["result"] = "cut" + key


def drill(doc, x=0, y=0, z=-1, radius=4):
    cut(doc, {"op": "cylinder", "origin": [x, y, z], "radius": radius, "height": 10})


def flange():
    doc = stock()
    doc["features"][0] = {
        "id": "base",
        "op": "cylinder",
        "origin": [0, 0, 0],
        "radius": 20,
        "height": 8,
    }
    drill(doc)
    drill(doc, radius=6, z=5)
    for i in range(6):
        t = i * math.pi / 3
        drill(doc, 13 * math.cos(t), 13 * math.sin(t), radius=1)
    return doc


def rotate(doc, pose):
    doc["features"].append(
        {"id": "oblique", "op": "transform", "source": doc["result"], "frame": pose.to_dict()}
    )
    doc["result"] = "oblique"


def exchange(doc):
    return import_cad(build(doc).step_bytes(), format="step")


def items(doc, kind):
    return [f for f in recognize(doc)["features"] if f["kind"] == kind]


def test_oblique_step_flange_has_shaft_seat_counterbore_and_regular_bolt_circle():
    doc = flange()
    pose = Frame.axis_angle((1, 2, 3), 41, (2, -3, 11))
    rotate(doc, pose)
    imported = exchange(doc)["document"]
    report = json.loads(json.dumps(recognize(imported), allow_nan=False))
    features = {f["id"]: f for f in report["features"]}
    assert all(Frame.from_dict(f["frame"]) for f in features.values())
    assert set(features) == set(report["frames"])
    (ring,) = [f for f in features.values() if f["kind"] == "flange_pattern"]
    assert ring["hole_count"] == 6 and ring["pitch_deg"] == pytest.approx(60)
    assert ring["bolt_circle_diameter_mm"] == pytest.approx(26)
    assert ring["frame"]["origin"] == pytest.approx(pose.origin)
    assert ring["frame"]["z"] == pytest.approx(pose.z)
    for name in ring["members"]:
        hole = features[name]
        assert hole["diameter_mm"] == pytest.approx(2)
        assert hole["access"] == "through"
        assert hole["reference"]["kind"] == "hole"
    (step,) = [f for f in features.values() if f["kind"] == "stepped_bore"]
    assert step["diameters_mm"] == pytest.approx([8, 12])
    assert [features[name]["depth_mm"] for name in step["members"]] == pytest.approx([5, 3])
    (seat,) = step["shoulders"]
    assert features[seat]["area_mm2"] == pytest.approx(math.pi * (36 - 16))
    assert features[seat]["frame"]["origin"] == pytest.approx(pose.point((0, 0, 5)))
    (shaft,) = [f for f in features.values() if f["kind"] == "shaft"]
    assert shaft["diameter_mm"] == pytest.approx(40)
    assert shaft["length_mm"] == pytest.approx(8)
    # Generated frames and datums are valid inputs to the independent design protocol.
    part = build({**imported, "frames": report["frames"], "datums": report["datums"]})
    assert all(row["status"] == "resolved" for row in part.inspect()["datums"].values())


def test_slot_requires_two_round_caps_and_two_physical_flanks():
    doc = stock()
    profile = {
        "start": [-4, -2],
        "segments": [
            {"line": [4, -2]},
            {"arc": {"through": [6, 0], "to": [4, 2]}},
            {"line": [-4, 2]},
            {"arc": {"through": [-6, 0], "to": [-4, -2]}},
        ],
    }
    cut(doc, {"op": "extrude", "profile": profile, "z": -1, "height": 10})
    pose = Frame.axis_angle((1, 2, 3), 41, (2, -3, 11))
    rotate(doc, pose)
    imported = exchange(doc)["document"]
    (slot,) = items(imported, "slot")
    assert slot["frame"]["origin"] == pytest.approx(pose.origin)
    assert slot["frame"]["x"] == pytest.approx(pose.x)
    assert [slot["length_mm"], slot["width_mm"], slot["depth_mm"]] == pytest.approx([12, 4, 8])
    assert len(slot["face_references"]) == 4
    assert not items(imported, "hole")
    # Two semicircular notches open on opposite stock sides are not a slot.
    notches = stock()
    drill(notches, x=-20)
    drill(notches, x=20)
    assert not items(notches, "slot") and not items(notches, "hole")


def test_interrupted_walls_wrong_pitch_and_coaxial_blind_holes_do_not_invent_features():
    open_side = stock()
    drill(open_side, x=18)
    assert not items(open_side, "hole")
    irregular = stock()
    for x, y in [(9, 0), (-9, 0), (0, 9), (0, -8)]:
        drill(irregular, x, y, radius=1)
    assert not items(irregular, "flange_pattern")
    opposite = stock()
    drill(opposite, z=-7)
    drill(opposite, z=5, radius=6)
    assert [f["access"] for f in items(opposite, "hole")] == ["blind", "blind"]
    assert not items(opposite, "stepped_bore")


def test_resize_shrink_and_plug_a_tilted_blind_import_without_altering_the_base():
    doc = stock()
    drill(doc, z=3)
    rotate(doc, Frame.axis_angle((0, 1, 0), 90, (4, 2, 1)))
    packet = exchange(doc)
    original = deepcopy(packet)
    source = packet["document"]
    (hole,) = items(source, "hole")
    ref = hole["reference"]
    assert (hole["access"], hole["start_open"], hole["end_open"]) == ("blind", False, True)
    larger = edit_bore(source, ref, diameter_mm=10)
    assert larger["features"][0] == source["features"][0]
    assert larger["features"][-1]["op"] == "cut"
    assert build(larger).volume_mm3 == pytest.approx(9600 - 125 * math.pi)
    assert build(larger, overrides={"bore-radius": 5.5}).volume_mm3 == pytest.approx(
        9600 - 5 * (5.5**2) * math.pi
    )
    smaller = edit_bore(larger, ref, diameter_mm=6)
    assert build(smaller).volume_mm3 == pytest.approx(9600 - 45 * math.pi)
    assert len(smaller["parameters"]) == 2
    filled = edit_bore(smaller, ref, diameter_mm=0)
    assert build(filled).volume_mm3 == pytest.approx(9600)
    assert resolve_reference(filled, ref)["status"] == "deleted"
    assert not items(filled, "hole")
    assert packet == original


def test_edit_rejects_breakout_overlapping_bores_and_invalid_dimensions():
    doc = stock()
    drill(doc)
    drill(doc, x=9, radius=2)
    (hole,) = [item for item in items(doc, "hole") if item["diameter_mm"] == 8]
    for size, reason in ((16, "bore_intersection"), (34, "solid_count")):
        with pytest.raises(KernelError) as failed:
            edit_bore(doc, hole["reference"], diameter_mm=size)
        assert failed.value.code == reason
    side = stock()
    drill(side, x=14)
    (side_hole,) = items(side, "hole")
    with pytest.raises(KernelError) as breakout:
        edit_bore(side, side_hole["reference"], diameter_mm=16)
    assert breakout.value.code == "bore_intersection"
    with pytest.raises(ModelError) as wrong_kind:
        edit_bore(doc, hole["axis_reference"], diameter_mm=10)
    assert wrong_kind.value.code == "invalid_reference"
    for size in (False, -3, float("nan")):
        with pytest.raises(ModelError) as invalid:
            edit_bore(doc, hole["reference"], diameter_mm=size)
        assert invalid.value.path == "diameter_mm"


def test_compare_external_revisions_accounts_for_equal_volume_material_changes():
    left, right = stock(), stock()
    drill(left, x=-9)
    drill(right, x=9)
    before, after = exchange(left), exchange(right)
    before["diagnostics"].clear()
    diff = compare_cad(before, after)
    assert diff["status"] == "changed"
    assert diff["volume_mm3"]["delta"] == pytest.approx(0, abs=1e-8)
    for side in ("added", "removed"):
        assert diff["volume_mm3"][side] == pytest.approx(8 * 16 * math.pi)
    assert diff["material"]["added"][0]["bounds_mm"]["max"][0] == pytest.approx(-5)
    assert diff["material"]["removed"][0]["bounds_mm"]["min"][0] == pytest.approx(5)
    affected = [item["status"] for item in diff["references"]["changes"] if item["kind"] == "hole"]
    assert sorted(affected) == ["added", "deleted"]
    assert compare_cad(left, before)["status"] == "unchanged"


def test_compare_external_assemblies_separates_definition_changes_from_placements():
    left = {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {"plate": stock()},
        "instances": [{"id": "first", "part": "plate"}, {"id": "copy", "part": "plate"}],
    }
    right = deepcopy(left)
    drill(right["parts"]["plate"])
    right["instances"][0]["frame"] = Frame.axis_angle((0, 1, 0), 37, (3, 4, 0)).to_dict()
    right["instances"][1]["id"] = "renamed"
    packets = [import_cad(Assembly(doc).step_bytes(), format="step") for doc in (left, right)]
    diff = compare_cad(*packets)
    assert diff["status"] == "changed"
    assert diff["parts"]["retained"]["plate"]["volume_mm3"]["removed"] == pytest.approx(
        128 * math.pi
    )
    assert diff["instances"]["added"] == ["renamed"]
    assert diff["instances"]["removed"] == ["copy"]
    (change,) = diff["instances"]["changed"]
    assert change["id"] == "first"
    assert change["translation_mm"] == pytest.approx(5)
    assert change["rotation_deg"] == pytest.approx(37)
    with pytest.raises(ModelError) as mismatch:
        compare_cad(stock(), left)
    assert mismatch.value.code == "subject_mismatch"
