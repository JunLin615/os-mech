"""Rebind serialized geometry after real topology and placement changes."""

import json
from copy import deepcopy

import pytest

from os_mech import Assembly, Frame, ModelError, build
from os_mech.exchange import compare_cad, edit_bore, import_cad
from os_mech.references import catalog, resolve_reference


def plate(*centers):
    doc = {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": [{"id": "stock", "op": "box", "origin": [-20, -15, 0], "size": [40, 30, 8]}],
        "result": "stock",
    }
    for x in centers:
        cut(doc, {"op": "cylinder", "radius": 2, "origin": [x, 0, -2], "height": 12})
    return doc


def cut(doc, tool):
    index = len(doc["features"])
    node, result = f"tool-{index}", f"cut-{index}"
    doc["features"].extend(
        [
            {"id": node, **tool},
            {"id": result, "op": "cut", "left": doc["result"], "right": node},
        ]
    )
    doc["result"] = result


def capture(doc, kind, predicate=lambda s: True, **kwargs):
    entries = catalog(doc, **kwargs)["references"]
    (ref,) = [r for r in entries if r["kind"] == kind and predicate(r["signature"])]
    return json.loads(json.dumps(ref, allow_nan=False))


def test_unrelated_drilling_before_the_original_and_new_step_roundtrip():
    original = plate(0)
    new = import_cad(build(plate(-10, 0, 10)).step_bytes(), format="step")["document"]
    hole = capture(original, "hole")
    face = capture(original, "face", lambda sig: sig["type"] == "cylinder")
    edge = capture(original, "edge", lambda s: s["type"] == "circle" and s["center_mm"][2] == 8)
    axis = capture(original, "axis")
    iterations = [build(new)]
    edited = edit_bore(new, hole, diameter_mm=6)
    iterations.append(build(edited))
    for part, radius in zip(iterations, [2, 3], strict=True):
        for ref in [axis, hole, edge, face]:
            result = resolve_reference(part, ref)
            assert result["status"] == "matched"
            assert result["candidates"] == [result["match"]]
            sig = result["match"]["signature"]
            assert sig["frame"]["origin"][:2] == pytest.approx([0, 0])
            if ref["kind"] != "axis":
                assert sig["radius_mm"] == pytest.approx(radius)


def test_plane_split_edge_split_and_lost_hole_are_never_arbitrarily_selected():
    original = plate(0)
    top = capture(original, "face", lambda s: s.get("normal") == [0, 0, 1])
    front = capture(
        original, "edge", lambda s: s["type"] == "line" and s["witness_mm"] == [0, -15, 8]
    )
    hole = capture(original, "hole")
    modified = deepcopy(original)
    cut(modified, {"op": "box", "origin": [9, -18, 5], "size": [2, 36, 10]})
    for ref in (top, front):
        result = resolve_reference(modified, ref)
        assert result["status"] == "split"
        assert len(result["candidates"]) == 2
        assert result["match"] is None
    assert resolve_reference(modified, hole)["status"] == "matched"
    deleted = resolve_reference(plate(8), hole)
    assert deleted["status"] == "deleted" and deleted["match"] is None
    assert not deleted["candidates"]
    with pytest.raises(ModelError) as stale:
        edit_bore(plate(8), hole, diameter_mm=6)
    assert stale.value.code == "unresolved_reference"


def test_angular_split_of_cylinder_and_ring_including_individual_half_rebinding():
    original = plate(0)
    modified = plate()
    cut(
        modified,
        {
            "op": "extrude",
            "z": -1,
            "height": 10,
            "profile": {
                "start": [2, 0],
                "segments": [
                    {"arc": {"through": [0, 2], "to": [-2, 0]}},
                    {"arc": {"through": [0, -2], "to": [2, 0]}},
                ],
            },
        },
    )
    face = capture(original, "face", lambda s: s["type"] == "cylinder")
    rim = capture(original, "edge", lambda s: s["type"] == "circle" and s["center_mm"][2] == 8)
    for ref in (face, rim):
        binding = resolve_reference(modified, ref)
        assert binding["status"] == "split" and binding["match"] is None
        for half in binding["candidates"]:
            assert resolve_reference(modified, half)["match"] == half
    assert resolve_reference(modified, capture(original, "hole"))["status"] == "matched"
    assert compare_cad(original, modified)["status"] == "unchanged"
    assert compare_cad(modified, original)["references"]["counts"]["possible_merge"] >= 2


def test_two_holes_tie_and_a_new_axial_step_have_different_diagnostics():
    hole = capture(plate(0), "hole")
    tie = resolve_reference(plate(-6, 6), hole, tolerance_mm=6.5)
    assert tie["status"] == "ambiguous" and tie["match"] is None
    assert {r["signature"]["start_mm"][0] for r in tie["candidates"]} == {-6, 6}
    revised = plate(0)
    cut(revised, {"op": "cylinder", "radius": 3, "origin": [0, 0, 5], "height": 5})
    split = resolve_reference(revised, hole)
    assert split["status"] == "split" and split["match"] is None
    assert {r["signature"]["radius_mm"] for r in split["candidates"]} == {2, 3}
    # The two circular rims on the shoulder differ by adjacent wall direction.
    same = compare_cad(revised, revised)
    assert set(same["references"]["counts"]) == {"matched"}


def test_instances_are_bound_by_identity_in_local_coordinates_even_after_motion():
    doc = {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {"plate": plate(0)},
        "instances": [{"id": "left", "part": "plate"}, {"id": "right", "part": "plate"}],
    }
    ref = capture(Assembly(doc), "hole", instance="right")
    assert ref["scope"] == {"part": "plate", "path": ["right"]}
    with pytest.raises(ModelError) as missing:
        catalog(doc)
    assert missing.value.code == "missing_instance"
    doc["instances"][1]["frame"] = Frame.axis_angle((0, 1, 0), 90, (1, 2, 3)).to_dict()
    assert resolve_reference(doc, ref)["match"] == ref
    doc["instances"][1]["parent"] = "left"
    assert resolve_reference(doc, ref)["status"] == "deleted"
    doc["instances"].pop()
    assert resolve_reference(doc, ref)["status"] == "deleted"


def test_mutated_packets_and_invalid_tolerances_are_rejected():
    part = build(plate(0))
    ref = capture(part, "hole")
    for value in (-1, True, float("inf")):
        with pytest.raises(ModelError) as invalid:
            resolve_reference(part, ref, tolerance_mm=value)
        assert invalid.value.path == "tolerance_mm"
    ref["signature"]["radius_mm"] = 10
    with pytest.raises(ModelError) as invalid:
        resolve_reference(part, ref)
    assert invalid.value.code == "invalid_reference"


def test_overlapping_boxes_do_not_bind_disjoint_trimmed_faces():
    doc = plate()
    cut(doc, {"op": "box", "origin": [-15, -10, -1], "size": [40, 30, 10]})
    top = capture(doc, "face", lambda s: s.get("normal") == [0, 0, 1])
    # The smaller block lies strictly in the missing corner of the L.
    other = plate()
    other["features"][0].update(origin=[0, 0, 0], size=[4, 4, 8])
    result = resolve_reference(other, top)
    assert len(result["candidates"]) == 1
    assert result["status"] == "ambiguous" and result["match"] is None


def test_catalog_and_bindings_are_plain_detached_data():
    part = build(plate(0))
    packet = catalog(part)
    expected = json.loads(json.dumps(packet, allow_nan=False))
    assert packet == expected
    hole = next(row for row in packet["references"] if row["kind"] == "hole")
    binding = resolve_reference(part, hole)
    binding["match"]["signature"]["frame"]["origin"][0] = 999
    assert binding["candidates"] == [hole]
    assert packet == expected
    hole["signature"]["frame"]["origin"][0] = 999
    assert catalog(part) == expected
    for row in packet["references"]:
        if row["kind"] != "hole":
            assert row in expected["references"]
