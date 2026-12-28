"""Physical acceptance of a clipped enclosure, independent process limits and editing."""

import json
import math
import subprocess
import sys
from copy import deepcopy
from pathlib import Path

import pytest

from os_mech import (
    Frame,
    KernelError,
    ModelError,
    build,
    loads,
    material_intervals,
    revision,
    section,
)
from os_mech.model import resolve_requirements

SAMPLES = Path(__file__).resolve().parents[1] / "examples"


def read(name):
    return loads((SAMPLES / f"{name}.json").read_text(encoding="utf-8"))


def area(t):
    # The 45-degree clipping plane shifts inward by t along its normal.
    leg = 8 - (2 - math.sqrt(2)) * t
    corners = 3 * (4 - t) ** 2 * (1 - math.pi / 4)
    return (40 - 2 * t) * (28 - 2 * t) - leg**2 / 2 - corners


@pytest.mark.parametrize("wall", [1.8, 2, 2.5, 3, 3.5])
def test_enclosure_volume_section_and_wall_witnesses(wall):
    part = build(read("housing"), overrides={"wall": wall})
    assert part.volume_mm3 == pytest.approx(area(0) * 16 - area(wall) * (16 - wall), abs=1e-6)
    cut = section(part, Frame((0, 0, 8)))
    assert cut["area_mm2"] == pytest.approx(area(0) - area(wall), abs=1e-6)
    assert [loop["role"] for loop in cut["regions"][0]["loops"]] == ["outer", "hole"]
    line = material_intervals(part, (45, 12, 8), (-5, 12, 8))
    assert [i["thickness_mm"] for i in line["intervals"]] == pytest.approx([wall, wall])
    assert line["intervals"][0]["entry_mm"] == pytest.approx([40, 12, 8])
    report = part.report(read("rules/prototype"))
    assert report["status"] == "pass"
    assert report["checks"][1]["minimum_observed_mm"] == pytest.approx(wall)
    production = part.report(read("rules/production"))
    assert production["status"] == ("pass" if wall >= 2.5 else "fail")
    assert production["design_id"] == report["design_id"] == cut["design_id"]
    assert production["requirements_id"] != report["requirements_id"]


def test_every_rejected_edit_can_retry_from_last_verified_geometry():
    base = revision(read("housing"), read("rules/prototype"))
    assert base.accepted
    collapse = base.edit(overrides={"wall": 4})
    assert not collapse.accepted and collapse.part is base.part
    assert collapse.error["feature"] == "cavity"
    assert collapse.error["code"] == "shell_thickness"
    too_thin = collapse.edit(overrides={"wall": 1.5})
    assert not too_thin.accepted and too_thin.design == base.design
    assert too_thin.candidate_report["checks"][0]["reason"] == "wall_too_thin"
    retry = too_thin.edit(overrides={"wall": 3})
    assert retry.accepted and retry.part is not base.part
    assert retry.diff["affected_features"] == ["cavity"]
    assert retry.report["requirements_id"] == base.report["requirements_id"]
    assert retry.part.report(read("rules/production"))["status"] == "pass"
    assert retry.edit(overrides={"wall": 2}).report == base.report


def test_lid_can_be_modified_to_recover_a_safe_insertion_path():
    evidence = json.loads(subprocess.check_output([sys.executable, SAMPLES / "enclosure.py"]))
    first, problem, fixed = (evidence[k] for k in ("original_fit", "thick_wall", "smaller_boss"))
    assert first["status"] == fixed["status"] == "pass"
    assert first["checks"][0]["gap_mm"] == pytest.approx(0.25)
    assert first["checks"][1]["coverage"] == fixed["checks"][1]["coverage"] == "complete"
    assert first["requirements_id"] == problem["requirements_id"] == fixed["requirements_id"]
    assert problem["status"] == "fail"
    # A circular segment of the register overlaps the left wall for 1.75 mm.
    r, d = 7.2, 7
    segment = r * r * math.acos(d / r) - d * math.sqrt(r * r - d * d)
    assert problem["checks"][0]["interference_mm3"] == pytest.approx(1.75 * segment, abs=1e-7)
    assert problem["checks"][1]["witness"]["reason"] == "interference"
    assert fixed["checks"][0]["gap_mm"] == pytest.approx(0.25)
    assert evidence["same_part_production"]["status"] == "fail"
    assert evidence["recovered_production"]["status"] == "pass"


def test_wall_criteria_in_plain_requirements_cannot_pass_missing_material():
    part = build(read("housing"))
    side = read("rules/prototype")["checks"][0]
    source = {
        "schema": "os-mech/requirements/1",
        "units": "mm",
        "checks": [
            side,
            {**side, "id": "thin-stock", "maximum_mm": 1.99},
            {**side, "id": "wrong-count", "interval_count": 1},
            {**side, "id": "in-air", "start": [-5, 12, 30], "end": [45, 12, 30]},
            {**side, "id": "in-wall", "start": [1, 12, 8]},
        ],
    }
    report = part.report(source)
    assert report["status"] == "fail"
    a, b, c, d, e = report["checks"]
    assert a["status"] == "pass" and b["reason"] == "wall_too_thick"
    assert c["reason"] == d["reason"] == "material_count_mismatch"
    assert d["measurement"]["status"] == "empty"
    assert e["status"] == "unknown"
    assert part.report({**source, "checks": [source["checks"][-1]]})["status"] == "unknown"


def test_pack_assumptions_and_revisions_are_independent_evidence():
    pack = read("rules/prototype")
    source = deepcopy(pack)
    part = build(read("housing"))
    original = part.report(pack)
    original["rules"]["assumptions"].clear()
    original["checks"][0]["start"].clear()
    assert pack == source
    for changes in ({"revision": "2"}, {"assumptions": ["Other supplier"]}):
        candidate = part.report({**pack, **changes})
        assert candidate["requirements_id"] != original["requirements_id"]
        assert candidate["design_id"] == original["design_id"]


@pytest.mark.parametrize(
    ("changes", "path"),
    [
        ({"id": False}, "id"),
        ({"assumptions": []}, "assumptions"),
        ({"assumptions": [""]}, "assumptions[0]"),
        ({"revision": 1}, "revision"),
        ({"units": "inch"}, "units"),
        ({"checks": []}, "checks"),
        ({"process": "extra"}, "process"),
    ],
)
def test_rule_pack_rejects_invalid_metadata(changes, path):
    with pytest.raises(ModelError) as caught:
        resolve_requirements({**read("rules/prototype"), **changes})
    assert caught.value.path == path


@pytest.mark.parametrize(
    ("changes", "field"),
    [
        ({"start": [1, 2]}, "start"),
        ({"end": [True, 1, 2]}, "end[0]"),
        ({"end": [-5, 12, 8]}, ""),
        ({"interval_count": True}, "interval_count"),
        ({"interval_count": 0}, "interval_count"),
        ({"interval_count": 1.5}, "interval_count"),
        ({"minimum_mm": -0.1}, "minimum_mm"),
        ({"minimum_mm": "$wall"}, "minimum_mm"),
        ({"maximum_mm": 1}, "maximum_mm"),
        ({"tolerance": 1}, "tolerance"),
    ],
)
def test_rule_pack_rejects_invalid_wall(changes, field):
    pack = read("rules/prototype")
    pack["checks"][0].update(changes)
    with pytest.raises(ModelError) as caught:
        resolve_requirements(pack)
    assert caught.value.path == "checks[0]" + ("." + field if field else "")


def test_advanced_features_run_through_regular_build_and_frame_validation():
    bend = build(read("bend"))
    assert bend.volume_mm3 == pytest.approx((16 + 4 * math.pi) * (16 + 6 * math.pi), abs=1e-6)
    assert bend.step_bytes().startswith(b"ISO-10303-21")
    arc = {"start": [0, -2], "segments": [{"arc": {"through": [2, 0], "to": [0, 2]}}]}
    frame = Frame.axis_angle((0, 1, 0), 90, (8, 0, 0))
    features = [
        {
            "id": "transition",
            "op": "loft",
            "ruled": True,
            "sections": [
                {"z": 0, "profile": [[-2, -1], [2, -1], [2, 1], [-2, 1]]},
                {"z": 7.5, "profile": [[-4, -2], [4, -2], [4, 2], [-4, 2]]},
            ],
        },
        {"id": "sphere", "op": "revolve", "profile": arc, "frame": frame.to_dict()},
        {"id": "half", "op": "extrude", "profile": arc, "z": -5, "height": 3},
        {"id": "block", "op": "box", "origin": [0, 0, 0], "size": [5, 5, 5]},
        {"id": "bevel", "op": "chamfer", "source": "block", "edges": [[0, 0, 2]], "distance": 1},
    ]
    doc = {"schema": "os-mech/design/1", "units": "mm", "features": features}
    for key, volume in [
        ("transition", 140),
        ("sphere", 32 * math.pi / 3),
        ("half", 6 * math.pi),
        ("bevel", 122.5),
    ]:
        part = build({**doc, "result": key})
        assert part.volume_mm3 == pytest.approx(volume)
        if key == "sphere":
            assert section(part, frame)["area_mm2"] == pytest.approx(4 * math.pi)
    features[-1]["edges"] = [[0, 0, 0]]
    with pytest.raises(KernelError) as caught:
        build({**doc, "result": "bevel"})
    assert caught.value.feature == "bevel"
