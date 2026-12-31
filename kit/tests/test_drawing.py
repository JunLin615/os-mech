import json
from copy import deepcopy

import pytest

import os_mech_kit as kit
from os_mech import Frame, ModelError, catalog


def _annotation(target, **options):
    return {"id": "D", "kind": "dimension", "target": target, **options}


def _measure(part, rows):
    return kit.annotate(part, rows, source="test drawing", revision="1")


def _plane(refs, normal):
    (ref,) = [r for r in refs if r["kind"] == "face" and r["signature"].get("normal") == normal]
    return ref


def _hole(design, x=0, diameter=6.6):
    return kit.cut_hole(
        design,
        "bore" + str(x),
        {
            "kind": "drill",
            "diameter_mm": diameter,
            "depth_mm": 12,
            "frame": Frame(origin=(x, 0, 0)).to_dict(),
        },
    )["design"]


def test_rebind_a_changed_diameter_against_frozen_limits(box):
    drilled = _hole(box())
    refs = catalog(drilled)["references"]
    top = _plane(refs, [0, 0, 1])
    (hole,) = [r for r in refs if r["kind"] == "hole"]
    rows = [
        _annotation(
            hole, measurement="diameter", nominal=6.6, deviations=[-0.05, 0.1], datums=["A"]
        ),
        {"id": "top", "kind": "datum", "target": top, "label": "A"},
        {
            "id": "M",
            "kind": "machining",
            "operation": "ream",
            "target": hole,
            "datums": ["A"],
            "roughness_ra_um": 1.6,
            "note": "Finish after deburring",
        },
    ]
    original = deepcopy(rows)
    result = _measure(drilled, rows)
    assert result["status"] == "pass"
    changed = _measure(_hole(box(), diameter=7), json.loads(json.dumps(rows)))
    assert changed["drawing_id"] == result["drawing_id"]
    assert changed["design_id"] != result["design_id"]
    assert changed["status"] == "fail"
    d = changed["annotations"][0]
    assert d["bindings"][0]["status"] == "matched"
    assert d["value"] == pytest.approx(7)
    assert d["reason"] == "outside_limits"
    deleted = _measure(box(), rows)
    assert deleted["status"] == "unknown"
    assert deleted["annotations"][0]["value"] is None
    assert deleted["annotations"][0]["bindings"][0]["status"] == "deleted"
    assert original == rows


def test_split_datum_never_falls_back_to_first_face(box):
    part = box()
    refs = catalog(part)["references"]
    top = _plane(refs, [0, 0, 1])
    bottom = _plane(refs, [0, 0, -1])
    rows = [
        {"id": "A", "kind": "datum", "label": "A", "target": top},
        {
            "id": "M",
            "kind": "machining",
            "operation": "mill",
            "target": bottom,
            "datums": ["A"],
            "note": "Finish face",
        },
    ]
    part["features"].extend(
        [
            {"id": "slot", "op": "box", "origin": [-1, -20, -2], "size": [2, 40, 4]},
            {"id": "split", "op": "cut", "left": "stock", "right": "slot"},
        ]
    )
    part["result"] = "split"
    result = _measure(part, rows)
    assert result["status"] == "unknown"
    datum, operation = result["annotations"]
    assert datum["bindings"][0]["status"] == "split"
    assert datum["bindings"][0]["match"] is None
    assert operation["reason"] == "unresolved_datums"


def test_plane_and_axis_dimensions(box):
    part = _hole(_hole(box(), x=-10), x=10)
    refs = catalog(part)["references"]
    top, bottom = (_plane(refs, [0, 0, z]) for z in (1, -1))
    side = _plane(refs, [1, 0, 0])
    a, b = [ref for ref in refs if ref["kind"] == "hole"]
    for target, key, other, value in [
        (top, "plane_distance", bottom, 12),
        (top, "normal_angle", side, 90),
        (a, "axis_distance", b, 20),
        (a, "length", None, 12),
        (a, "radius", None, 3.3),
    ]:
        item = _annotation(target, measurement=key)
        if other is not None:
            item.update(other=other)
        result = _measure(part, [item])
        assert result["status"] == "pass"
        assert result["annotations"][0]["value"] == pytest.approx(value)
    unsupported = _measure(part, [_annotation(top, measurement="plane_distance", other=side)])
    assert unsupported["status"] == "unknown"


def test_duplicate_tampered_and_missing_references(box):
    part = box()
    top = _plane(catalog(part)["references"], [0, 0, 1])
    baseline = {"id": "A", "kind": "datum", "label": "A", "target": top}
    altered = deepcopy(baseline)
    altered.update(id="B", label="B")
    altered["target"]["signature"]["area_mm2"] = 1
    for rows in [
        [baseline, {**baseline, "id": "other"}],
        [baseline, altered],
        [_annotation(top, measurement="diameter")],
        [_annotation(top, measurement="plane_distance")],
        [_annotation(top, measurement="normal_angle", other=top, nominal=0)],
        [_annotation(top, measurement="plane_distance", other=top, nominal=3, deviations=[1, -1])],
        [
            {
                "id": "M",
                "kind": "machining",
                "operation": "mill",
                "target": top,
                "note": "Finish",
                "datums": ["A"],
            }
        ],
    ]:
        with pytest.raises(ModelError):
            _measure(part, rows)
