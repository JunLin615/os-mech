"""Rebinding must respect physical trims and competing unfinished bore stages."""

import json
import math
from copy import deepcopy

import pytest

from os_mech import Frame, ModelError, build
from os_mech.engine import _identity
from os_mech.exchange import compare_cad, edit_bore, import_cad, recognize
from os_mech.references import catalog, resolve_reference


def plate():
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "result": "base",
        "features": [{"op": "box", "id": "base", "origin": [-12, -12, 0], "size": [24, 24, 8]}],
    }


def cylinder(doc, radius, z, height, *, frame=None, operation="cut"):
    name = f"cylinder-{len(doc['features'])}"
    doc["features"].extend(
        [
            {
                "op": "cylinder",
                "id": name,
                "radius": radius,
                "origin": [0, 0, z],
                "height": height,
                "frame": (frame or Frame()).to_dict(),
            },
            {"op": operation, "id": operation + name, "left": doc["result"], "right": name},
        ]
    )
    doc["result"] = operation + name


def reference(subject, kind, surface=None):
    matches = [
        r
        for r in catalog(subject)["references"]
        if r["kind"] == kind and (not surface or r["signature"]["type"] == surface)
    ]
    (entry,) = matches
    return json.loads(json.dumps(entry, allow_nan=False))


def imported(doc):
    return import_cad(build(doc).step_bytes(), format="step")["document"]


def sliced(upper, level, orientation):
    # The unrotated bounds are z >= x + level or z <= x + level.
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "result": "placed",
        "features": [
            {"op": "cylinder", "id": "rod", "origin": [0, 0, -8], "radius": 4, "height": 16},
            {
                "op": "box",
                "id": "mask",
                "size": [40, 40, 20],
                "origin": [-20, -20, 0 if upper else -20],
                "frame": Frame.axis_angle((0, 1, 0), -45, (0, 0, level)).to_dict(),
            },
            {"op": "common", "id": "slice", "left": "rod", "right": "mask"},
            {"op": "transform", "id": "placed", "source": "slice", "frame": orientation.to_dict()},
        ],
    }


@pytest.mark.parametrize("pose", [Frame(), Frame.axis_angle((1, 2, 3), 32.5, (4, 15, -3))])
def test_disjoint_cylinder_trims_with_overlapping_axial_and_angular_bounds(pose):
    low = sliced(False, -1, pose)
    high = sliced(True, 1, pose)
    # Their separating planes are sqrt(2) mm apart. Both walls nevertheless
    # sweep 360 degrees and their projected axial ranges overlap by 6 mm.
    for before, after in ((low, high), (high, low)):
        old = reference(before, "face", "cylinder")
        target = reference(after, "face", "cylinder")
        assert old["signature"]["interior_mm"]
        result = resolve_reference(after, old)
        assert result["candidates"] == [target]
        assert result["status"] == "ambiguous" and result["match"] is None
        assert resolve_reference(before, old)["match"] == old
        diff = compare_cad(before, after)
        (change,) = [
            row for row in diff["references"]["changes"] if row["before"] == old["reference_id"]
        ]
        assert change["status"] == "ambiguous"
    # A different oblique trim with actual shared interior remains usable.
    changed = sliced(False, 1, pose)
    assert resolve_reference(changed, reference(low, "face", "cylinder"))["status"] == "matched"


def test_legacy_cylinder_without_witnesses_cannot_select_a_different_trim():
    low = sliced(False, -1, Frame())
    high = sliced(True, 1, Frame())
    old = reference(low, "face", "cylinder")
    old["signature"].pop("interior_mm")
    del old["reference_id"]
    old["reference_id"] = _identity(old)
    assert resolve_reference(low, old)["status"] == "matched"
    assert resolve_reference(high, old)["status"] == "ambiguous"


@pytest.mark.parametrize("via_step", [False, True])
def test_cross_drilling_does_not_rebind_a_pilot_hole_to_its_counterbore(via_step):
    original = plate()
    cylinder(original, 2, -1, 10)
    previous = reference(original, "hole")
    revised = deepcopy(original)
    cylinder(revised, 6, 5, 5)
    assert resolve_reference(revised, previous)["status"] == "split"
    cylinder(revised, 1, 0, 15, frame=Frame.axis_angle((0, 1, 0), 90, (0, 0, 2.5)))
    if via_step:
        revised = imported(revised)
    counterbore = reference(revised, "hole")
    assert counterbore["signature"]["radius_mm"] == pytest.approx(6)
    result = resolve_reference(revised, previous)
    assert result["status"] == "ambiguous" and result["match"] is None
    assert result["candidates"] == [counterbore]
    with pytest.raises(ModelError) as unsafe:
        edit_bore(revised, previous, diameter_mm=6)
    assert unsafe.value.code == "unresolved_reference"
    # Explicitly selecting the intact upper stage remains a valid local edit.
    candidate = edit_bore(revised, counterbore, diameter_mm=10)
    assert build(candidate).volume_mm3 - build(revised).volume_mm3 == pytest.approx(33 * math.pi)


def test_tiny_transverse_drilling_cannot_hide_inside_an_area_tolerance():
    doc = plate()
    cylinder(doc, 2, -1, 10)
    hole = reference(doc, "hole")
    cylinder(doc, 0.0003, 0, 15, frame=Frame.axis_angle((0, 1, 0), 90, (0, 0, 2.5)))
    assert not [f for f in recognize(doc)["features"] if f["kind"] == "hole"]
    result = resolve_reference(doc, hole)
    assert result["status"] == "ambiguous" and result["match"] is None


def test_eccentric_post_is_not_empty_bore_volume():
    pocket = plate()
    cylinder(pocket, 5, 2, 8)
    before = reference(pocket, "hole")
    cylinder(pocket, 1, 0, 6, frame=Frame(origin=(2.5, 0, 0)), operation="fuse")
    assert not [f for f in recognize(pocket)["features"] if f["kind"] == "hole"]
    assert resolve_reference(pocket, before)["status"] == "ambiguous"
    with pytest.raises(ModelError) as unsafe:
        edit_bore(pocket, before, diameter_mm=12)
    assert unsafe.value.code == "unresolved_reference"


def test_axial_gap_opposite_blind_entries_and_radius_plus_station_changes():
    outside = plate()
    cylinder(outside, 2, -1, 2)
    cylinder(outside, 2, 7, 2)
    axis = reference(outside, "axis")
    assert axis["signature"]["intervals_mm"] == [[0, 1], [7, 8]]
    inside = plate()
    cylinder(inside, 2, 3, 2)
    assert resolve_reference(inside, axis)["status"] == "deleted"
    lower, upper = plate(), plate()
    cylinder(lower, 2, -1, 6)
    cylinder(upper, 2, 3, 6)
    assert resolve_reference(upper, reference(lower, "hole"))["status"] == "ambiguous"
    larger = plate()
    cylinder(larger, 6, 5, 5)
    for ref in (reference(upper, "hole"), reference(upper, "face", "cylinder")):
        assert resolve_reference(larger, ref)["status"] == "ambiguous"


def test_oblique_plane_witnesses_survive_step_but_exclude_an_island_inside_the_trim():
    pose = Frame.axis_angle((1, 2, 3), 32.5, (4, 15, -3))
    annulus = plate()
    cylinder(annulus, 9, -1, 10)
    island = plate()
    island["features"][0].update(origin=[-2, -2, 0], size=[4, 4, 8])
    for doc in (annulus, island):
        doc["features"].append(
            {
                "id": "placed",
                "op": "transform",
                "source": doc["result"],
                "frame": pose.to_dict(),
            }
        )
        doc["result"] = "placed"
    (old,) = [
        entry
        for entry in catalog(annulus)["references"]
        if entry["kind"] == "face" and entry["signature"].get("normal") == pytest.approx(pose.z)
    ]
    assert old["signature"]["interior_mm"]
    assert resolve_reference(imported(annulus), old)["status"] == "matched"
    target = resolve_reference(imported(island), old)
    assert target["status"] == "ambiguous" and target["match"] is None
    assert len(target["candidates"]) == 1
