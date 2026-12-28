"""Neutral observations, independent reconstruction and trimmed geometry picks."""

import json
import math
from copy import deepcopy
from itertools import combinations

import pytest

from os_mech import Assembly, Frame, ModelError, build
from os_mech.engine import _identity
from os_mech.observation import observe, pick

CENTRE = (1 / 3,) * 3


def _design(*features):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": list(features),
        "result": features[-1]["id"],
    }


def _box():
    return _design({"id": "body", "op": "box", "origin": [0, 0, 0], "size": [3, 4, 5]})


def _shaft(radius=10):
    return _design(
        {"id": "shaft", "op": "cylinder", "origin": [0, 0, 0], "radius": radius, "height": 6}
    )


def test_large_world_coordinates_cannot_turn_a_near_edge_pick_into_a_face_hit():
    part = build(_design({"id": "body", "op": "box", "origin": [0, 1e9, 0], "size": [4, 4, 2]}))
    packet = observe(part)
    hit = pick(part, packet, instance=None, triangle=0, weights=[0.25, 2**-33, 0.75 - 2**-33])
    assert hit["status"] == "unknown" and hit["reason"] == "placement_precision"
    assert hit["point_mm"] is hit["normal"] is None


def test_world_rounding_cannot_move_a_trim_witness_beyond_the_boundary_guard():
    part = build(_design({"id": "body", "op": "box", "origin": [0, 2e7, 0], "size": [4, 4, 2]}))
    packet = observe(part)
    item = packet["instances"][0]
    # Find a triangle with exactly two vertices on the low Y edge.
    for i, ids in enumerate(item["triangles"]):
        points = [item["vertices_mm"][j] for j in ids]
        if sum(p[1] == 2e7 for p in points) != 2 or any(p[0] != 0 for p in points):
            continue
        b = 9.9e-8 / 4
        weights = [(1 - b) / 2 if p[1] == 2e7 else b for p in points]
        hit = pick(part, packet, instance=None, triangle=i, weights=weights)
        assert hit["status"] == "unknown"
        break
    else:
        pytest.fail("No triangle adjacent to the low Y edge")


def _assembly():
    return Assembly(
        {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"roller": _shaft()},
            "instances": [
                {
                    "id": "mobile",
                    "part": "roller",
                    "parent": "pivot",
                    "joint": {
                        "type": "prismatic",
                        "axis": [1, 0, 0],
                        "limits": [0, 40],
                        "value": 22,
                    },
                },
                {
                    "id": "pivot",
                    "part": "roller",
                    "frame": Frame.axis_angle((0, 1, 0), 90, (10, 3, 2)).to_dict(),
                },
            ],
        }
    )


def _triangle_normal(item, triangle):
    a, b, c = [item["vertices_mm"][i] for i in item["triangles"][triangle]]
    u, v = [[point[i] - a[i] for i in range(3)] for point in (b, c)]
    return [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ]


def _at(part, packet, triangle=0, weights=CENTRE):
    return pick(part, packet, instance=None, triangle=triangle, weights=weights)


def test_box_packet_coverage_and_outward_winding():
    part = build(_box())
    packet = observe(part)
    assert json.loads(json.dumps(packet, allow_nan=False)) == packet
    assert packet["schema"] == "os-mech/observation/1"
    assert packet["units"] == "mm"
    assert packet["design_id"] == part.design_id
    assert packet["coordinates"] == "world"
    assert packet["winding"] == "ccw_outward"
    assert packet["assembly_id"] is packet["pose_id"] is None
    (item,) = packet["instances"]
    assert item["id"] is None and item["instance_path"] == []
    assert item["frame"] == Frame.identity().to_dict()
    assert len(item["faces"]) == 6
    assert len(item["triangles"]) == len(item["triangle_faces"]) == 12
    for index, face in enumerate(item["faces"]):
        start = face["first_triangle"]
        assert face["type"] == "plane"
        assert face["triangle_count"] == 2
        assert item["triangle_faces"][start : start + 2] == [index, index]
    centre = (1.5, 2, 2.5)
    for i, triangle in enumerate(item["triangles"]):
        assert len(set(triangle)) == 3
        normal = _triangle_normal(item, i)
        point = item["vertices_mm"][triangle[0]]
        assert sum(normal[k] * (point[k] - centre[k]) for k in range(3)) > 0
        result = _at(part, packet, i)
        assert result["schema"] == "os-mech/pick/1"
        assert result["status"] == "ok"
        assert result["candidate_faces"] == [item["triangle_faces"][i]]
        assert result["point_mm"] == pytest.approx(result["mesh_point_mm"])
        assert result["normal"] == pytest.approx([n / math.hypot(*normal) for n in normal])


def test_rebuilt_cylinder_reprojects_triangle_to_exact_radius():
    packet = json.loads(json.dumps(observe(build(_shaft()))))
    (item,) = packet["instances"]
    side = next(face for face in item["faces"] if face["type"] == "cylinder")
    triangle = side["first_triangle"]
    result = _at(build(_shaft()), packet, triangle, (0.2, 0.3, 0.5))
    assert result["status"] == "ok"
    assert result["observation_id"] == packet["observation_id"]
    mesh_r = math.hypot(*result["mesh_point_mm"][:2])
    assert mesh_r < 10
    assert math.hypot(*result["point_mm"][:2]) == pytest.approx(10, abs=1e-10)
    assert result["distance_mm"] == pytest.approx(10 - mesh_r, abs=1e-10)
    assert result["normal"] == pytest.approx([c / 10 for c in result["point_mm"][:2]] + [0])


def test_bore_normal_points_into_the_hole_and_agrees_with_mesh():
    source = _design(
        {"op": "box", "id": "stock", "origin": [-12, -12, 0], "size": [24, 24, 5]},
        {"op": "cylinder", "id": "tool", "origin": [0, 0, -1], "radius": 8, "height": 7},
        {"op": "cut", "id": "part", "left": "stock", "right": "tool"},
    )
    packet = observe(build(source))
    (item,) = packet["instances"]
    side = next(face for face in item["faces"] if face["type"] == "cylinder")
    index = side["first_triangle"]
    result = _at(build(source), packet, index)
    assert result["status"] == "ok"
    normal = _triangle_normal(item, index)
    assert sum(a * b for a, b in zip(normal, result["normal"], strict=True)) > 0
    x, y, _ = result["point_mm"]
    assert result["normal"] == pytest.approx([-x / 8, -y / 8, 0], abs=1e-10)


def test_mesh_diagonal_is_unambiguous_but_edges_and_vertices_are_not():
    part = build(_box())
    packet = observe(part)
    samples = [_at(part, packet, 0, w) for w in ([0, 0.5, 0.5], [0.5, 0, 0.5], [0.5, 0.5, 0])]
    assert [s["status"] for s in samples].count("ok") == 1
    for result in samples:
        if result["status"] == "unknown":
            assert result["reason"] == "face_boundary"
            assert result["point_mm"] is None
            assert len(result["candidate_faces"]) == 2
    corner = _at(part, packet, 0, [1, 0, 0])
    assert corner["status"] == "unknown"
    assert len(corner["candidate_faces"]) == 3
    assert len(corner["candidate_points_mm"]) == 1


def test_midpoint_of_cap_chord_requeries_the_true_circular_rim(monkeypatch):
    part = build(_shaft())
    packet = observe(part, deflection_mm=0.3, angle_deg=30)
    (item,) = packet["instances"]
    cap = next(face for face in item["faces"] if face["type"] == "plane")
    start = cap["first_triangle"]
    choices = []
    for i in range(start, start + cap["triangle_count"]):
        vertices = [item["vertices_mm"][v] for v in item["triangles"][i]]
        for a, b in combinations(range(3), 2):
            choices.append((math.dist(vertices[a], vertices[b]), i, a, b))
    # The shortest edge is a perimeter chord. Other edges can have both ends
    # on the same circular edge while crossing the interior of the cap.
    _, index, a, b = min(choices)
    weights = [0.5 if i in (a, b) else 0 for i in range(3)]
    result = _at(part, packet, index, weights)
    assert result["status"] == "unknown"
    assert result["reason"] == "face_boundary"
    assert len(result["candidate_faces"]) == 2
    assert math.hypot(*result["mesh_point_mm"][:2]) < 10
    (point,) = result["candidate_points_mm"]
    assert math.hypot(*point[:2]) == pytest.approx(10, abs=1e-10)
    monkeypatch.setattr("os_mech._mesh._boundary_edges", lambda *args: iter(()))
    assert _at(part, packet, index, weights)["reason"] == "unresolved_boundary"
    _, index, a, b = max(choices)
    result = _at(part, packet, index, [0.5 if i in (a, b) else 0 for i in range(3)])
    assert result["status"] == "ok"


def test_world_pose_and_instance_local_indices_survive_assembly_reconstruction():
    subject = _assembly()
    pose = {"mobile": 28}
    packet = observe(subject, positions=pose)
    report = subject.report(positions=pose)
    assert packet["assembly_id"] == report["assembly_id"]
    assert packet["pose_id"] == report["pose_id"]
    assert packet["positions"] == pose
    pose["mobile"] = 25
    assert packet["positions"]["mobile"] == 28
    members = {item["id"]: item for item in packet["instances"]}
    assert members["mobile"]["instance_path"] == ["pivot", "mobile"]
    assert members["mobile"]["design_id"] == members["pivot"]["design_id"]
    for name, z in (("pivot", 2), ("mobile", -26)):
        item = members[name]
        assert item["frame"]["origin"] == [10, 3, z]
        side = next(face for face in item["faces"] if face["type"] == "cylinder")
        hit = pick(
            _assembly(),
            packet,
            instance=name,
            positions={"mobile": 28},
            triangle=side["first_triangle"],
            weights=CENTRE,
        )
        assert hit["status"] == "ok"
        x, y, h = hit["point_mm"]
        assert 10 < x < 16
        assert math.hypot(y - 3, h - z) == pytest.approx(10)
        assert hit["normal"] == pytest.approx([0, (y - 3) / 10, (h - z) / 10])
    with pytest.raises(ModelError) as caught:
        pick(subject, packet, instance="pivot", triangle=0, weights=CENTRE)
    assert caught.value.code == "stale_observation"
    assert subject.positions() == {"mobile": 22}


def test_different_sources_controls_and_pose_have_distinct_identities():
    part = build(_shaft())
    fine = observe(part, deflection_mm=0.02, angle_deg=10)
    coarse = observe(part, deflection_mm=0.4, angle_deg=30)
    assert len(fine["instances"][0]["triangles"]) > len(coarse["instances"][0]["triangles"])
    assert fine["observation_id"] != coarse["observation_id"]
    with pytest.raises(ModelError, match="Refresh") as caught:
        _at(build(_shaft(radius=9)), coarse)
    assert caught.value.code == "stale_observation"
    with pytest.raises(ModelError):
        _at(_assembly(), coarse)
    assembly = _assembly()
    assert (
        observe(assembly)["observation_id"]
        != observe(assembly, positions={"mobile": 25})["observation_id"]
    )


def _rehash(packet):
    packet["observation_id"] = _identity({k: v for k, v in packet.items() if k != "observation_id"})


def test_changed_vertices_and_forged_face_mappings_cannot_authorize_a_pick():
    part = build(_box())
    packet = observe(part)
    original = deepcopy(packet)
    packet["instances"][0]["vertices_mm"][0][1] += 99
    with pytest.raises(ModelError) as caught:
        _at(part, packet)
    assert caught.value.code == "invalid_observation"
    _rehash(packet)
    with pytest.raises(ModelError, match="Refresh"):
        _at(part, packet)
    for key, value in [("triangle_faces", 5), ("triangles", [0, 0, 0]), ("triangle_faces", False)]:
        forged = deepcopy(original)
        forged["instances"][0][key][0] = value
        _rehash(forged)
        with pytest.raises(ModelError) as caught:
            _at(part, forged)
        assert caught.value.code == "stale_observation"
    assert observe(part) == original


@pytest.mark.parametrize(
    ("field", "bad"),
    [
        ("deflection_mm", True),
        ("deflection_mm", -1),
        ("deflection_mm", 1e-12),
        ("deflection_mm", float("nan")),
        ("angle_deg", False),
        ("angle_deg", 0),
        ("angle_deg", float("inf")),
        ("angle_deg", 181),
    ],
)
def test_invalid_mesh_controls(field, bad):
    with pytest.raises(ModelError) as caught:
        observe(build(_box()), **{field: bad})
    assert caught.value.path == field


@pytest.mark.parametrize(
    ("triangle", "weights"),
    [
        (0, [1, 1]),
        (False, CENTRE),
        (-1, CENTRE),
        (12, CENTRE),
        (1.0, CENTRE),
        (0, [True, 0, 0]),
        (0, [float("nan"), 0, 1]),
        (0, [0.5, -0.1, 0.6]),
        (0, [1, 1, 1]),
        (0, ["$a", 0, 1]),
    ],
)
def test_invalid_indices_and_barycentric_weights(triangle, weights):
    subject = build(_box())
    with pytest.raises(ModelError):
        _at(subject, observe(subject), triangle, weights)


def test_invalid_subject_pose_instance_and_packet():
    subject = build(_box())
    with pytest.raises(ModelError):
        observe(_box())
    with pytest.raises(ModelError):
        observe(subject, positions={})
    for obj, name in [(subject, "body"), (subject, []), (_assembly(), None), (_assembly(), "bad")]:
        with pytest.raises(ModelError):
            pick(obj, observe(obj), instance=name, triangle=0, weights=CENTRE)
    for bad in (None, {}, {"schema": "not-a-packet"}, {"schema": "os-mech/observation/1"}):
        with pytest.raises(ModelError):
            _at(subject, bad)
    packet = observe(subject)
    packet["instances"][0]["vertices_mm"][0][0] = float("nan")
    with pytest.raises(ModelError) as caught:
        _at(subject, packet)
    assert caught.value.code == "invalid_observation"
