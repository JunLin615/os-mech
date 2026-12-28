"""Independent annulus checks for the optional OS Optics ray handoff."""

import hashlib
import json
import math
import runpy
import subprocess
import sys
from pathlib import Path

import pytest

from os_mech import KernelError, ModelError, build, loads

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "double_gauss"
SCRIPT = EXAMPLE / "baffle.py"
example = runpy.run_path(str(SCRIPT))
BLOCKED = {"minus5_08", "minus5_09", "minus5_10", "plus5_05", "plus5_06", "plus5_12"}


def read(path):
    return loads(path.read_text(encoding="utf-8"))


def cli(out, *args, expected=0):
    proc = subprocess.run(
        [sys.executable, "-I", "-B", SCRIPT, "--out", out, *args],
        capture_output=True,
        check=False,
    )
    assert proc.returncode == expected, (proc.stdout, proc.stderr)
    assert b"Traceback" not in proc.stderr
    return json.loads(proc.stdout)


def check_interval(ray, interval):
    # All six cuts start at the front annular plane and end on the bore.
    # Solve |(x,y) + t*(dx,dy)|^2 = 36 for the first intersection along the ray.
    x, y, z = ray["start_mm"]
    dx, dy, dz = [b - a for a, b in zip(ray["start_mm"], ray["end_mm"], strict=True)]
    a, b, c = dx**2 + dy**2, dx * x + dy * y, x**2 + y**2 - 36
    lo, hi = (45 - z) / dz, (-b - math.sqrt(b**2 - a * c)) / a
    assert 0 < lo < hi < (55 - z) / dz < 1
    distance = math.hypot(dx, dy, dz)
    for t, point, offset in ((lo, "entry_mm", "start_mm"), (hi, "exit_mm", "end_mm")):
        assert interval[point] == pytest.approx([x + t * dx, y + t * dy, z + t * dz], abs=1e-8)
        assert interval[offset] == pytest.approx(t * distance, abs=1e-8)
    assert interval["thickness_mm"] == pytest.approx((hi - lo) * distance, abs=1e-8)


def test_complete_native_and_step_example(tmp_path):
    out = tmp_path / "demo"
    summary = cli(out)
    result = read(out / "report.json")
    assert summary["status"] == result["status"] == "pass"
    manifest = read(out / "sha256.json")
    assert set(manifest) == {item.name for item in out.iterdir()} - {"sha256.json"}
    for name, digest in manifest.items():
        assert digest == hashlib.sha256((out / name).read_bytes()).hexdigest()
    assert result["maximum_sample_radius_mm"] == pytest.approx(6.5908800703, abs=1e-9)
    assert result["sizing"]["previous_radius_mm"] == 6.84
    assert result["sizing"]["previous_radial_margin_mm"] < 0.25
    assert result["sizing"]["required_radial_margin_mm"] == 0.25
    data = read(EXAMPLE / "double_gauss_rays.json")
    rays = {s["ray_id"]: s for s in data["segments"]}
    assert len(rays) == result["segments_checked_per_solid"] == 33
    assert len(result["optical_clips"]) == 6
    assert len(set(result["optical_clips"]) | rays.keys()) == result["launched"] == 39
    assert result["source"] == data["source"]
    for key, radius in (("clear", 7), ("blocked", 6), ("sized", 6.85)):
        case = result["candidates"][key]
        assert case["status"] == ("fail" if key == "blocked" else "pass")
        assert case["bore_radius_mm"] == radius
        assert case["minimum_radial_margin_mm"] == pytest.approx(radius - 6.5908800703, abs=1e-9)
        assert (out / f"{key}.step").read_bytes().startswith(b"ISO-10303-21;")
        part = build(read(out / f"{key}.design.json"))
        assert part.design_id == case["native"]["design_id"]
        assert case["native"]["design_id"] != case["step"]["design_id"]
        expected = BLOCKED if key == "blocked" else set()
        assert case["counts"] == {
            "clear": 33 - len(expected),
            "blocked": len(expected),
            "unknown": 0,
        }
        assert len(case["rays"]) == len(rays)
        assert {r["ray_id"] for r in case["rays"]} == rays.keys()
        for source in ("native", "step"):
            geometry = case[source]
            assert geometry["radii_mm"] == pytest.approx({"inner": radius, "outer": 8})
            assert geometry["volume_mm3"] == pytest.approx(10 * math.pi * (64 - radius**2))
            for row in case["rays"]:
                ray = rays[row["ray_id"]]
                measured = row[source]
                assert row["decision"] == measured["decision"]
                if row["ray_id"] in expected:
                    assert row["decision"] == "blocked" and abs(row["field_deg"]) == 5
                    (interval,) = measured["intervals"]
                    check_interval(ray, interval)
                    assert measured["in_material_mm"] == interval["thickness_mm"]
                else:
                    assert row["decision"] == "clear"
                    assert measured["in_material_mm"] == 0 and not measured["intervals"]
    assert cli(out, expected=2)["status"] == "error"
    assert read(out / "sha256.json") == manifest


def test_changed_or_missing_rays_do_not_pass(tmp_path):
    data = example["fixture"]()
    data["segments"].pop()
    path = tmp_path / "missing.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ModelError) as caught:
        example["fixture"](path)
    assert caught.value.code == "fixture_mismatch"
    ray = {**data["segments"][0], "start_mm": [0, 0, 46]}
    with pytest.raises(ModelError) as caught:
        example["radial_witness"](ray)
    assert caught.value.code == "short_ray"


def test_boundary_and_outside_probes_are_inconclusive():
    part = build(example["design"](6))
    for x in (6, 9):
        ray = {"ray_id": "probe", "field_deg": 0, "start_mm": [x, 0, 40], "end_mm": [x, 0, 68]}
        row = example["check_ray"](part, part, 6, ray)
        assert row["decision"] == "unknown"
        if x == 6:
            assert row["native"]["in_material_mm"] is None
            assert row["native"]["reason"]
        else:
            assert row["reason"] == "outside_bore_check"


def test_tangent_probe_survives_step_roundtrip_as_unknown(tmp_path):
    ray = {"ray_id": "tangent", "field_deg": 0, "start_mm": [6, -2, 40], "end_mm": [6, 2, 68]}
    case = example["candidate"](tmp_path, "tangent", 6, [ray])
    assert case["status"] == "unknown"
    assert case["counts"] == {"clear": 0, "blocked": 0, "unknown": 1}
    (row,) = case["rays"]
    for probe in (row["native"], row["step"]):
        assert probe["reason"] == "tangent_probe"
        assert probe["in_material_mm"] is None


def test_missing_or_shifted_material_witness_cannot_confirm_a_hit():
    narrow = build(example["design"](6))
    ray = next(s for s in example["fixture"]()["segments"] if s["ray_id"] == "plus5_05")
    for radius, reason in ((7, "radial_disagreement"), (6.1, "interval_changed")):
        other = build(example["design"](radius))
        row = example["check_ray"](narrow, other, 6, ray)
        assert (row["decision"], row["reason"]) == ("unknown", reason)
        with pytest.raises(KernelError) as caught:
            example["measure"](other, 6)
        assert caught.value.code == "unexpected_solid"


@pytest.mark.parametrize(("margin", "radius"), [(0.0, 6.60), (0.25, 6.85), (0.5, 7.10)])
def test_smallest_radius_on_the_requested_grid(margin, radius):
    maximum = 6.590880070321429
    sizing = example["size_bore"](maximum, margin)
    assert sizing["bore_radius_mm"] == radius
    assert sizing["previous_radial_margin_mm"] < margin <= radius - maximum


@pytest.mark.parametrize("margin", [-1, math.nan, math.inf, 1.41])
def test_invalid_or_impossible_margin_does_not_publish_files(tmp_path, margin):
    out = tmp_path / "invalid"
    with pytest.raises(ModelError):
        example["run"](out, margin)
    assert not out.exists()
