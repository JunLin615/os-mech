"""Acceptance of the eccentric motor bracket and revision protocol."""

import json
import math
import subprocess
import sys
from copy import deepcopy
from pathlib import Path

import pytest

from os_mech import Frame, ModelError, build, compare, loads, revision
from os_mech.model import resolve

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
BRACKET = EXAMPLES / "bracket.json"
MOUNT = EXAMPLES / "mount.json"


def example(path):
    return loads(path.read_text(encoding="utf-8"))


def add_cut(source, tool):
    source = deepcopy(source)
    source["features"].extend(
        [tool, {"id": "relieved", "op": "cut", "left": source["result"], "right": tool["id"]}]
    )
    source["result"] = "relieved"
    return source


def split_seat(source):
    return add_cut(
        source,
        {"id": "groove", "op": "box", "origin": [-7, -28, -1], "size": [2, 60, 2]},
    )


def test_motor_edit_preserves_interfaces_and_reports_local_material_changes():
    design, req = example(BRACKET), example(MOUNT)
    original = build(design)
    updated = build(design, overrides={"thickness": 8, "bolt_radius": 3})
    diff = compare(original, updated, req)
    assert diff["before_status"] == diff["status"] == "pass"
    assert set(diff["features"]["changed"]) == {"blank", "drill"}
    assert "mounted" in diff["affected_features"]
    assert diff["volume_mm3"]["removed"] == pytest.approx(6 * math.pi * (3**2 - 2**2))
    assert diff["volume_mm3"]["added"] == pytest.approx(updated.volume_mm3 / 4)
    assert original.report(req)["requirements_id"] == updated.report(req)["requirements_id"]
    assert original.design_id != updated.design_id
    assert updated.inspect()["bounds_mm"]["max"] == pytest.approx([39, 29, 8], abs=1e-6)


def test_displacing_both_solid_and_its_own_selectors_cannot_fool_evaluator():
    design, req = example(BRACKET), example(MOUNT)
    part = build(design, overrides={"shift": 50})
    assert part.report(req)["status"] == "fail"
    for datum in design["datums"].values():
        datum["point"][0] += 50
    moved = build(design, overrides={"shift": 50})
    report = moved.report(req)
    assert all(d["status"] == "resolved" for d in report["datums"].values())
    assert report["status"] == "fail"
    assert report["checks"][1]["reason"] == "support_mismatch"


@pytest.mark.parametrize("shift", [-0.001, 0.001, 0.00099, 0.00101])
def test_same_positive_limit_at_both_eccentric_bores(shift):
    design, req = example(BRACKET), example(MOUNT)
    for datum in design["datums"].values():
        datum["point"][0] += shift
    part = build(design, overrides={"shift": shift})
    report = part.report(req)
    expected = "pass" if abs(shift) <= 0.001 else "fail"
    assert [c["status"] for c in report["checks"][1:]] == [expected, expected]
    pin = example(MOUNT)
    pin["checks"][-1]["surface_points"][0][0] += shift
    assert build(example(BRACKET)).report(pin)["checks"][-1]["status"] == expected
    for c in req["checks"]:
        c["tolerance_mm"] = 0
    assert part.report(req)["status"] == "fail"


def test_face_split_deletion_and_unrelated_hole():
    design, req = example(BRACKET), example(MOUNT)
    drilled = add_cut(
        design, {"op": "cylinder", "id": "extra", "origin": [30, 0, -1], "radius": 2, "height": 12}
    )
    assert build(drilled).report(req)["status"] == "pass"
    split = split_seat(design)
    report = build(split).report(req)
    assert report["status"] == "unknown"
    assert len(report["datums"]["seat"]["candidates"]) == 2
    assert report["checks"][0]["reason"] == "datum_ambiguous"
    start = revision(design, req)
    bad = start.edit(split)
    assert not bad.accepted and bad.part.design_id == start.part.design_id
    assert bad.edit(overrides={"bolt_radius": 3}).accepted
    del design["datums"]["seat"]
    assert build(design).report(req)["status"] == "fail"


def test_work_plane_and_explicit_transformed_copy_do_not_mutate_source():
    frame = Frame.axis_angle([0, 1, 0], 90, origin=[2, 3, 4])
    blank = {
        "id": "blank",
        "op": "extrude",
        "z": 0,
        "height": 5,
        "profile": [[0, 0], [1, 0], [1, 2], [0, 2]],
    }
    design = {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": [blank],
        "frames": {"side": frame.to_dict()},
        "result": "blank",
    }
    local = build(design)
    placed = build({**design, "features": [{**blank, "frame": "side"}]})
    moved = {"id": "moved", "op": "transform", "source": "blank", "frame": "side"}
    design["features"].append(moved)
    assert build(design).inspect()["bounds_mm"] == local.inspect()["bounds_mm"]
    design["result"] = "moved"
    assert resolve(resolve(design)) == resolve(design)
    for shape in (placed, build(design)):
        bounds = shape.inspect()["bounds_mm"]
        assert bounds["min"] == pytest.approx([2, 3, 3], abs=1e-6)
        assert bounds["max"] == pytest.approx([7, 5, 4], abs=1e-6)
    moved["frame"] = "missing"
    with pytest.raises(ModelError) as error:
        resolve(design)
    assert error.value.code == "unknown_frame"
    del moved["frame"]
    with pytest.raises(ModelError) as error:
        resolve(design)
    assert error.value.code == "missing_field"


@pytest.mark.parametrize(
    ("args", "code", "status"),
    [
        (["inspect", BRACKET], 0, "not_run"),
        (["diff", BRACKET, "--set", "shift=30", "--requirements", MOUNT], 1, "fail"),
        (["diff", BRACKET, BRACKET, "--set", "thickness=8", "--requirements", MOUNT], 0, "pass"),
        (["diff", "-", "-"], 2, "error"),
    ],
)
def test_bracket_commands(args, code, status):
    result = subprocess.run(
        [sys.executable, "-m", "os_mech", *args], capture_output=True, input=b"", check=False
    )
    assert result.returncode == code, (result.stdout, result.stderr)
    assert json.loads(result.stdout)["status"] == status
