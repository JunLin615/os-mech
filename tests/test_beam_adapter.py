"""Independent checks for the optional external straight-segment example only."""

import hashlib
import json
import math
import runpy
import subprocess
import sys
from copy import deepcopy
from pathlib import Path

import pytest

from os_mech import Frame, ModelError, build, loads

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
SCRIPT = EXAMPLES / "beam_adapter.py"
INPUT = EXAMPLES / "beam.json"
evaluate = runpy.run_path(str(SCRIPT))["evaluate"]


def _input():
    return loads(INPUT.read_text(encoding="utf-8"))


def _local(point, tilted):
    if not tilted:
        return point
    # Independent dot products with the three known world axes.
    x, y, z = point[0] - 40, point[1] + 12, point[2] - 8
    return [0.8 * x - 0.6 * y, 0.48 * x + 0.64 * y - 0.6 * z, 0.36 * x + 0.48 * y + 0.8 * z]


@pytest.mark.parametrize("tilted", [False, True])
@pytest.mark.parametrize(
    ("bore", "gap", "overlap", "reason"),
    [
        (9, 0.8, 0, "clear"),
        (8.625, 0.5, 0, "clear"),
        (8.6, 0.48, 0, "insufficient_gap"),
        (7.75, 0, 47 * math.pi / 72, "interference"),
        (6.5, 0, 21 * math.pi, "interference"),
    ],
)
def test_both_solids_share_the_frame_and_match_independent_geometry(
    tilted, bore, gap, overlap, reason
):
    data = _input()
    if not tilted:
        data["frame"] = Frame.identity().to_dict()
    result = evaluate(data, bore=bore)
    assert result["frame"] == data["frame"]
    envelope = result["envelope"]
    assert envelope["stations"] == [
        {"z_mm": 0, "radius_mm": 5, "sample_ids": ["A"]},
        {"z_mm": 8, "radius_mm": 11, "sample_ids": ["B"]},
    ]
    assert envelope["profile_rz_mm"] == [[0, 0], [5, 0], [11, 8], [0, 8]]
    assert envelope["volume_mm3"] == pytest.approx(536 * math.pi, abs=1e-8)
    report = result["report"]
    assert report["volume_mm3"] == pytest.approx((1405 - 5 * bore**2) * math.pi, abs=1e-8)
    (check,) = report["checks"]
    assert check["minimum_mm"] == 0.5
    assert result["status"] == report["status"] == ("pass" if reason == "clear" else "fail")
    assert check["reason"] == reason
    assert check["gap_mm"] == pytest.approx(gap, abs=1e-8)
    assert check["interference_mm3"] == pytest.approx(overlap, abs=1e-8)
    if overlap:
        assert check["nearest_mm"] is result["nearest_local_mm"] is None
        return

    assert math.dist(*check["nearest_mm"]) == pytest.approx(gap, abs=1e-8)
    points = [_local(p, tilted) for p in check["nearest_mm"]]
    for expected, recorded in zip(points, result["nearest_local_mm"], strict=True):
        assert recorded == pytest.approx(expected, abs=1e-8)
    (x, y, z), (u, v, w) = points
    assert math.hypot(x, y) == pytest.approx(bore, abs=1e-8)
    assert z == pytest.approx(4, abs=1e-8)
    assert math.hypot(u, v) == pytest.approx(8 + 0.36 * (bore - 8), abs=1e-8)
    assert w == pytest.approx(4 + 0.48 * (bore - 8), abs=1e-8)
    assert x * v - y * u == pytest.approx(0, abs=1e-8)
    assert x * u + y * v > 0


def test_envelope_interference_with_all_three_segments_clear():
    result = evaluate(_input(), bore=7.75)
    for segment in result["segments"]:
        p, q = segment["start"][:2], segment["end"][:2]
        shoulder = [(a + b) / 2 for a, b in zip(p, q, strict=True)]
        # Endpoint maxima bound each affine half of the segment by convexity.
        assert max(math.hypot(*p), math.hypot(*shoulder)) < 7.75
        assert max(math.hypot(*shoulder), math.hypot(*q)) < 13
    assert result["report"]["checks"][0]["reason"] == "interference"
    assert "Optical occlusion is unevaluated" in result["scope_note"]


def test_omitting_the_envelope_frame_would_hide_interference():
    result = evaluate(_input(), bore=6.5)
    assert result["report"]["checks"][0]["reason"] == "interference"
    feature = {"id": "test", "op": "revolve"}
    base = {"schema": "os-mech/design/1", "units": "mm", "result": "test"}
    profile = [[6.5, -1], [15, -1], [15, 9], [13, 9], [13, 4], [6.5, 4]]
    barrel = build(
        {**base, "features": [{**feature, "profile": profile, "frame": result["frame"]}]}
    )
    misplaced = {**base, "features": [{**feature, "profile": result["envelope"]["profile_rz_mm"]}]}
    check = {"id": "test", "kind": "clearance", "minimum_mm": 0.5, "against": misplaced}
    wrong = barrel.report({"schema": "os-mech/requirements/1", "units": "mm", "checks": [check]})
    assert wrong["status"] == "pass"
    assert wrong["checks"][0]["gap_mm"] == pytest.approx(15.998313, abs=1e-6)


def test_sample_provenance_is_independent_of_geometry_and_pose():
    data = _input()
    original = deepcopy(data)
    reference = evaluate(data)
    assert data == original
    data["segments"].reverse()
    data["scope"]["sample_ids"].reverse()
    assert evaluate(data)["sample_set_id"] == reference["sample_set_id"]
    data["segments"][0]["start"][0] = 0  # Change C without moving either envelope radius.
    changed = evaluate(data)
    assert changed["sample_set_id"] != reference["sample_set_id"]
    assert changed["envelope"]["design_id"] == reference["envelope"]["design_id"]
    assert changed["report"]["requirements_id"] == reference["report"]["requirements_id"]
    assert changed["evidence_id"] != reference["evidence_id"]
    data["source"]["revision"] = "r2"
    assert evaluate(data)["sample_set_id"] != changed["sample_set_id"]
    assert changed["source"]["revision"] == "r1"
    moved = evaluate({**original, "frame": Frame.identity().to_dict()})
    assert moved["sample_set_id"] == reference["sample_set_id"]
    assert moved["pose_id"] != reference["pose_id"]
    assert moved["report"]["design_id"] != reference["report"]["design_id"]
    assert moved["envelope"]["design_id"] != reference["envelope"]["design_id"]
    narrowed = evaluate(original, bore=8.6)
    assert narrowed["report"]["design_id"] != reference["report"]["design_id"]
    assert narrowed["report"]["requirements_id"] == reference["report"]["requirements_id"]


def test_actual_endpoints_determine_the_envelope_including_a_conical_tip():
    data = _input()
    for segment in data["segments"]:
        segment["start"] = [0, 0, 0]
    data["segments"][0]["end"] = [0, 12, 8]
    result = evaluate(data)
    assert result["envelope"]["profile_rz_mm"] == [[0, 0], [12, 8], [0, 8]]
    assert result["envelope"]["volume_mm3"] == pytest.approx(384 * math.pi, abs=1e-8)
    for segment in data["segments"]:
        segment["end"] = [0, 0, 8]
    with pytest.raises(ModelError) as caught:
        evaluate(data)
    assert caught.value.code == "empty_envelope"


@pytest.mark.parametrize(
    ("path", "value", "code"),
    [
        (("schema",), "arbitrary/1", "unsupported_schema"),
        (("units",), "cm", "unsupported_units"),
        (("source",), {}, "missing_field"),
        (("source", "revision"), " ", "invalid_id"),
        (("scope", "kind"), "all_fields", "unsupported_scope"),
        (("scope", "stations_mm"), [0, 4], "invalid_stations"),
        (("scope", "stations_mm"), [False, 8], "invalid_number"),
        (("scope", "sample_ids"), ["A", "A", "B"], "duplicate_id"),
        (("scope", "sample_ids"), ["A", "B", "C", "D"], "sample_mismatch"),
        (("segments",), [], "invalid_type"),
        (("segments", 1, "id"), "A", "duplicate_id"),
        (("segments", 1, "id"), None, "invalid_id"),
        (("segments", 0, "start"), [3, 4, 1], "invalid_station"),
        (("segments", 0, "end"), [3, 4, 7], "invalid_station"),
        (("segments", 0, "end"), [3, 4], "invalid_type"),
        (("segments", 0, "start"), [False, 4, 0], "invalid_number"),
        (("segments", 0, "start"), [math.inf, 4, 0], "invalid_number"),
        (("segments", 0, "start"), [10**400, 4, 0], "invalid_number"),
        (("segments", 0, "through"), [1, 1, 4], "unknown_field"),
        (("frame", "x"), [2, 0, 0], "invalid_frame"),
        (("frame", "z"), [0.8, -0.6, 0], "invalid_frame"),
        (("frame", "origin"), [0, 0, math.nan], "invalid_number"),
    ],
)
def test_malformed_source_cannot_shrink_the_protected_region(path, value, code):
    data = _input()
    item = data
    for key in path[:-1]:
        item = item[key]
    item[path[-1]] = value
    with pytest.raises(ModelError) as caught:
        evaluate(data)
    assert caught.value.code == code


def test_missing_segment_or_endpoint_is_rejected():
    data = _input()
    data["segments"].pop(1)
    with pytest.raises(ModelError) as caught:
        evaluate(data)
    assert caught.value.code == "sample_mismatch"
    del data["segments"][0]["end"]
    with pytest.raises(ModelError) as caught:
        evaluate(data)
    assert caught.value.path == "$.segments[0].end"


@pytest.mark.parametrize("value", [True, 0, -1, 13, 14, "8.6", math.nan])
def test_invalid_barrel_radius(value):
    with pytest.raises(ModelError):
        evaluate(_input(), bore=value)


def _run(*args, code=0, stdin=b""):
    process = subprocess.run(
        [sys.executable, SCRIPT, *args], input=stdin, capture_output=True, check=False
    )
    assert process.returncode == code, (process.stdout, process.stderr)
    assert b"Traceback" not in process.stderr
    return json.loads(process.stdout)


def test_cli_round_trip_and_exclusive_step_export(tmp_path):
    output = tmp_path / "barrel.step"
    result = _run(INPUT, "--bore", "8.6", "--step", output, code=1)
    assert result["report"]["checks"][0]["gap_mm"] == pytest.approx(0.48)
    data = output.read_bytes()
    assert data.startswith(b"ISO-10303-21")
    assert result["step"]["sha256"] == hashlib.sha256(data).hexdigest()
    assert result["step"]["design_id"] == result["report"]["design_id"]
    assert result["step"]["pose_id"] == result["pose_id"]
    evidence_id = result.pop("evidence_id")
    encoded = json.dumps(result, sort_keys=True, separators=(",", ":")).encode("ascii")
    assert evidence_id == "sha256:" + hashlib.sha256(encoded).hexdigest()
    assert _run(INPUT, "--step", output, code=2)["status"] == "error"
    assert output.read_bytes() == data
    positive = tmp_path / "positive.step"
    passed = _run("-", "--bore", "9", "--step", positive, stdin=INPUT.read_bytes())
    assert passed["status"] == "pass"
    assert passed["step"]["sha256"] == hashlib.sha256(positive.read_bytes()).hexdigest()


def test_cli_rejects_ambiguous_overrides_and_duplicate_keys(tmp_path):
    output = tmp_path / "unused.step"
    assert _run(INPUT, "--step", output, "--bore", "8", "--bore", "9", code=2)["status"] == "error"
    assert not output.exists()
    bad = _run("-", stdin=b'{"units":"mm","units":"m"}', code=2)
    assert bad["error"]["code"] == "duplicate_key"
