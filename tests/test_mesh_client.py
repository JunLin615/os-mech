"""Round trips for the optional, standalone mesh query example."""

import json
import math
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from os_mech import Assembly, build, loads
from os_mech.observation import observe, pick

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def _run(tmp_path, packet, origin, direction, code):
    # A copy in an empty directory has no access to the checkout or site packages.
    client = shutil.copyfile(EXAMPLES / "mesh_client.py", tmp_path / "client.py")
    mesh = tmp_path / "mesh.json"
    mesh.write_text(json.dumps(packet), encoding="utf-8")
    proc = subprocess.run(
        [
            sys.executable,
            "-I",
            "-S",
            client.name,
            mesh.name,
            "--origin",
            *map(str, origin),
            "--direction",
            *map(str, direction),
        ],
        cwd=tmp_path,
        capture_output=True,
        timeout=20,
        check=False,
    )
    assert proc.returncode == code, (proc.stdout, proc.stderr)
    assert not proc.stderr
    result = json.loads(proc.stdout)
    if code != 2:
        assert result["observation_id"] == packet["observation_id"]
    return result


def _blocks():
    block = {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": [{"id": "body", "op": "box", "origin": [0, 0, 0], "size": [4, 3, 2]}],
        "result": "body",
    }
    joint = {"type": "prismatic", "axis": [0, 0, 1], "limits": [0, 20], "value": 0}
    return Assembly(
        {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"block": block},
            "instances": [
                {"id": "far", "part": "block"},
                {"id": "near", "part": "block", "joint": joint},
            ],
        }
    )


def _pick(subject, packet, result, positions=None):
    assert result["status"] == "ok"
    assert sum(result["weights"]) == pytest.approx(1)
    selected = {key: result[key] for key in ("instance", "triangle", "weights")}
    hit = pick(subject, packet, positions=positions, **selected)
    assert hit["status"] == "ok"
    assert hit["mesh_point_mm"] == pytest.approx(result["mesh_point_mm"])
    return hit["point_mm"]


def test_detached_script_returns_a_real_bore_pick(tmp_path):
    part = build(loads((EXAMPLES / "plate.json").read_text(encoding="utf-8")))
    packet = observe(part)
    result = _run(tmp_path, packet, [0, 0, 2], [1, 0.2, 0], 0)
    assert result["instance"] is None and 10.9 < result["distance_mm"] < 11
    x, y, z = _pick(part, packet, result)
    assert math.hypot(x, y) == pytest.approx(11)
    assert z == pytest.approx(2)


def test_first_hit_in_a_posed_assembly_and_from_inside_the_same_block(tmp_path):
    scene = _blocks()
    pose = {"near": 8}
    packet = observe(scene, positions=pose)
    for z, dz, distance in [(20, -9, 10), (9, 1, 1), (10, 1, 0)]:
        result = _run(tmp_path, packet, [1, 1, z], [0, 0, dz], 0)
        assert result["instance"] == "near" and result["distance_mm"] == distance
        assert _pick(scene, packet, result, pose) == pytest.approx([1, 1, 10])


def test_coincident_instances_do_not_select_the_first_one(tmp_path):
    result = _run(tmp_path, observe(_blocks()), [1, 1, 20], [0, 0, -1], 3)
    assert result["status"] == "ambiguous" and result["reason"] == "overlap"
    assert {c["instance"] for c in result["candidates"]} == {"near", "far"}
    assert "triangle" not in result


@pytest.mark.parametrize(
    ("origin", "direction", "reason"),
    [
        ([2, 1.5, 20], [0, 0, -1], "triangle_boundary"),  # internal diagonal
        ([-3, 1, 13], [1, 0, -1], "triangle_boundary"),  # real edge
        ([0, 1, 20], [0, 0, -1], "coplanar"),
    ],
)
def test_ambiguous_triangles_return_candidates(tmp_path, origin, direction, reason):
    packet = observe(_blocks(), positions={"near": 8})
    result = _run(tmp_path, packet, origin, direction, 3)
    assert result["status"] == "ambiguous" and result["reason"] == reason
    assert len(result["candidates"]) >= 2
    assert all(hit["instance"] == "near" for hit in result["candidates"])


def test_misses_behind_the_origin_and_outside_a_coplanar_triangle(tmp_path):
    packet = observe(_blocks())
    for origin, direction in [([1, 1, 20], [0, 0, 1]), ([-1, -1, 2], [1, 0, 0])]:
        assert _run(tmp_path, packet, origin, direction, 1)["status"] == "miss"


def test_zero_direction_and_changed_mesh_are_errors(tmp_path):
    packet = observe(_blocks())
    assert _run(tmp_path, packet, [1, 1, 20], [0, 0, 0], 2)["status"] == "error"
    packet["instances"][0]["vertices_mm"][0][0] += 1
    assert _run(tmp_path, packet, [1, 1, 20], [0, 0, -1], 2)["status"] == "error"
