"""Check complete assemblies, including collisions hidden between endpoint poses."""

import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

from os_mech import Assembly, Frame, ModelError, loads

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def source(name):
    return loads((EXAMPLES / f"{name}.json").read_text(encoding="utf-8"))


@pytest.mark.parametrize(
    ("assembly", "requirements", "expected_volume"),
    [("slider", "stroke", 8), ("gripper", "grasp", 4), ("barrel", "insertion", 34 * math.pi)],
)
def test_installation_is_clear_but_travel_is_blocked(assembly, requirements, expected_volume):
    scene = Assembly(source(assembly))
    report = scene.report(source(requirements))
    assert report["status"] == "fail"
    rest, motion = report["checks"][:2]
    assert rest["status"] == "pass"
    assert motion["status"] == "fail"
    assert motion["witness"]["t"] == pytest.approx(0.5)
    assert motion["witness"]["interference_mm3"] == pytest.approx(expected_volume)
    assert scene.report()["status"] == "not_run"


def test_clear_samples_do_not_certify_an_interval():
    scene = Assembly(source("slider"))
    report = scene.report(source("stroke"))
    sparse, refined = report["checks"][2:]
    assert sparse["sampled_status"] == "pass"
    assert sparse["coverage"] == "partial"
    assert sparse["status"] == "unknown"
    assert refined["status"] == "fail"
    assert refined["witness"]["t"] == pytest.approx(0.375)
    assert refined["witness"]["interference_mm3"] == pytest.approx(8)


def test_opposite_insertion_can_be_covered_conservatively():
    scene = Assembly(source("barrel"))
    report = scene.report(source("insertion"))
    reverse = report["checks"][-1]
    assert reverse["status"] == "pass"
    assert reverse["coverage"] == "complete"
    assert len(reverse["samples"]) > 5
    assert min(s["gap_mm"] for s in reverse["samples"]) == pytest.approx(1)
    again = scene.report(positions={"ring": -4})
    assert again["assembly_id"] == report["assembly_id"]
    assert again["pose_id"] != report["pose_id"]
    assert scene.report()["pose_id"] == report["pose_id"]


def test_gripper_reuses_one_part_and_honors_both_independent_limits():
    scene = Assembly(source("gripper"))
    info = scene.report(source("grasp"))
    assert info["dof"] == 2
    assert {row["part"]: row["quantity"] for row in info["bom"]} == {"jaw": 2, "stop": 1}
    assert [c["status"] for c in info["checks"]] == ["pass", "fail", "pass", "pass"]
    for pose in ({"left": -1}, {"stop": 5}, {"right": 10}):
        with pytest.raises(ModelError):
            scene.report(positions=pose)
    assert scene.report()["positions"] == {"left": 8.0, "right": 8.0}


def test_rotating_offset_follows_arc_not_endpoint_chord():
    def cylinder(x, r, z, h):
        return {
            "schema": "os-mech/design/1",
            "units": "mm",
            "result": "c",
            "features": [
                {"id": "c", "op": "cylinder", "radius": r, "origin": [x, 0, z], "height": h}
            ],
        }

    scene = Assembly(
        {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"pin": cylinder(10, 0.5, -1, 4), "pad": cylinder(0, 1, 0, 2)},
            "instances": [
                {"id": "pin", "part": "pin"},
                {
                    "id": "pad",
                    "part": "pad",
                    "frame": Frame(origin=(10, 0, 0)).to_dict(),
                    "joint": {
                        "type": "revolute",
                        "axis": [0, 0, 1],
                        "pivot": [0, 0, 0],
                        "limits": [-60, 60],
                        "value": 60,
                    },
                },
            ],
        }
    )
    request = {
        "schema": "os-mech/assembly-requirements/1",
        "units": "mm",
        "checks": [
            {
                "id": "turn",
                "kind": "path",
                "left": "pad",
                "right": "pin",
                "minimum_mm": 0.5,
                "start": {"pad": -60},
                "end": {"pad": 60},
                "segments": 2,
            }
        ],
    }
    check = scene.report(request)["checks"][0]
    assert check["samples"][0]["gap_mm"] == pytest.approx(8.5)
    assert check["witness"]["interference_mm3"] == pytest.approx(math.pi / 2)


def test_assembly_cli_exports_requested_pose_and_reports_blockage(tmp_path):
    step = tmp_path / "assembly.step"
    cmd = [
        sys.executable,
        "-m",
        "os_mech",
        "assembly",
        EXAMPLES / "gripper.json",
        "--requirements",
        EXAMPLES / "grasp.json",
        "--position",
        "left=3",
        "--step",
        step,
    ]
    result = subprocess.run(cmd, capture_output=True, check=False)
    assert result.returncode == 1, (result.stderr, result.stdout)
    report = json.loads(result.stdout)
    assert report["positions"]["left"] == 3
    assert report["status"] == "fail"
    assert step.read_bytes().startswith(b"ISO-10303-21")
    result = subprocess.run([*cmd, "--position", "left=1"], capture_output=True, check=False)
    assert result.returncode == 2
    assert json.loads(result.stdout)["status"] == "error"
