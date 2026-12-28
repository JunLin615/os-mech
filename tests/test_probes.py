"""Finite path attribution, independently posed instances and conservative acceleration."""

import json
import math
from copy import deepcopy
from pathlib import Path

import pytest

from os_mech import Assembly, Frame, KernelError, ModelError, example, loads
from os_mech.probes import check_paths, probe_segments


def _example(name):
    path = Path(__file__).resolve().parents[1] / "examples" / "probes" / f"{name}.json"
    return loads(path.read_text(encoding="utf-8"))


def _single(part):
    return {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {"mask": part},
        "instances": [{"id": "front", "part": "mask"}],
    }


def _segments(**pairs):
    return [{"id": k, "start_mm": a, "end_mm": b} for k, (a, b) in pairs.items()]


def _paths(**polylines):
    return {
        "schema": "os-mech/polyline-set/1",
        "units": "mm",
        "source": "fixture/trial/1",
        "frame": Frame().to_dict(),
        "path_ids": list(polylines),
        "paths": [{"id": k, "vertices_mm": v} for k, v in polylines.items()],
    }


def _rows(report):
    assert json.loads(json.dumps(report, allow_nan=False)) == report
    assert sum(report["by_path"].values()) == len(report["paths"])
    pairs = report["pairs"]
    assert pairs["total"] == report["segments"] * len(report["instances"])
    assert pairs["total"] == sum(pairs[k] for k in ("blocked", "clear", "unknown"))
    assert pairs["blocked"] + pairs["unknown"] == sum(len(r["events"]) for r in report["paths"])
    return {r["id"]: r for r in report["paths"]}


def test_bent_centerline_and_child_pose_use_distinct_occurrences_of_one_part():
    pose = Frame.axis_angle((0, 1, 0), 90, origin=(40, 10, 5))
    doc = _single(example("plate.json"))
    doc["instances"][0]["frame"] = pose.to_dict()
    doc["instances"].append(
        {
            "id": "rear",
            "part": "mask",
            "parent": "front",
            "frame": Frame((0, 0, 20)).to_dict(),
            "joint": {"type": "prismatic", "axis": [0, 1, 0], "limits": [0, 16], "value": 0},
        }
    )
    assembly = Assembly(doc)
    packet = _paths(
        axis=[[0, 0, -4], [0, 0, 30]],
        bend=[[0, 0, -4], [0, 0, 10], [16, 0, 18], [16, 0, 30]],
        reverse=[[15, 0, 30], [15, 0, -4]],
    )
    packet["frame"] = pose.to_dict()
    roles = {"front": "obstacle", "rear": "obstacle"}
    report = check_paths(assembly, packet, roles)
    rows = _rows(report)
    assert report["by_path"] == {"clear": 1, "blocked": 2, "unknown": 0}
    assert rows["axis"]["events"] == []
    assert [e["instance"] for e in rows["reverse"]["events"]] == ["rear", "front"]
    (event,) = rows["bend"]["events"]
    assert (event["instance"], event["part"], event["segment"]) == ("rear", "mask", 2)
    assert event["start_mm"] == [58, 10, -11] and event["end_mm"] == [70, 10, -11]
    assert event["local_start_mm"] == [16, 0, -2] and event["local_end_mm"] == [16, 0, 10]
    (span,) = event["intervals"]
    assert span["entry_mm"] == pytest.approx([60, 10, -11])
    assert span["exit_mm"] == pytest.approx([66, 10, -11])
    assert span["local_entry_mm"] == pytest.approx([16, 0, 0])
    assert span["local_exit_mm"] == pytest.approx([16, 0, 6])
    assert span["thickness_mm"] == pytest.approx(6)
    moved = check_paths(assembly, packet, roles, positions={"rear": 14})
    (hit,) = _rows(moved)["axis"]["events"]
    assert hit["instance"] == "rear" and hit["local_start_mm"] == [0, -14, -24]
    assert moved["pose_id"] == assembly.report(positions={"rear": 14})["pose_id"]
    assert moved["assembly_id"] == report["assembly_id"]
    assert moved["input_id"] == report["input_id"] and moved["query_id"] != report["query_id"]
    assert check_paths(assembly, packet, roles) == report


@pytest.mark.parametrize(
    ("depth", "expected"),
    [(1.99999999999e-6, "unknown"), (2e-6, "unknown"), (2.1e-6, "blocked")],
)
@pytest.mark.parametrize("origin", [0, 10_000])
def test_reversing_segment_cannot_push_the_clipped_span_over_the_guard(depth, expected, origin):
    frame = Frame((0, 0, origin))
    doc = example("barrel.json")
    doc["instances"][1]["frame"] = frame.to_dict()
    scene = Assembly(doc)
    a, b = [8, 0, -1], [8, 0, depth]
    paths = dict(forward=(a, b), reverse=(b, a))
    world = {name: [list(frame.point(v)) for v in pts] for name, pts in paths.items()}
    probe = probe_segments(scene, _segments(**world), positions={"ring": 0}, instances=["ring"])
    roles = {"housing": "reference", "ring": "obstacle"}
    packet = {**_paths(**paths), "frame": frame.to_dict()}
    check = check_paths(scene, packet, roles, positions={"ring": 0})
    assert probe["paths"] == check["paths"]
    assert [row["status"] for row in probe["paths"]] == [expected] * 2
    assert (
        probe["coverage"]
        == check["coverage"]
        == {
            "scope": "finite_segments_only",
            "continuous_region": "unchecked",
            "convergence": "unchecked",
            "unresolved_pairs": 2 if expected == "unknown" else 0,
        }
    )


def test_finite_clipping_never_reports_material_beyond_an_endpoint():
    doc = _single(example("plate.json"))
    segments = _segments(
        short=([15, 0, -5], [15, 0, -0.1]),
        touch=([15, 0, -5], [15, 0, 0]),
        depart=([15, 0, 0], [15, 0, -5]),
        shallow=([15, 0, -5], [15, 0, 0.0000005]),
        end_inside=([15, 0, -5], [15, 0, 3]),
        start_inside=([15, 0, 3], [15, 0, -5]),
        contained=([15, 0, 2], [15, 0, 5]),
        edge=([11, 0, -4], [11, 0, 10]),
    )
    report = probe_segments(doc, segments)
    rows = _rows(report)
    assert report["by_path"] == {"clear": 1, "blocked": 3, "unknown": 4}
    assert rows["short"]["status"] == "clear"
    for name in ("touch", "depart", "shallow", "edge"):
        (event,) = rows[name]["events"]
        assert event["status"] == "unknown" and event["intervals"] == [] and event["reason"]
    for name, start, end in (("end_inside", 5, 8), ("start_inside", 0, 3), ("contained", 0, 3)):
        (event,) = rows[name]["events"]
        assert event["rechecked"] == "endpoint_not_outside"
        (span,) = event["intervals"]
        assert span["start_mm"] == pytest.approx(start)
        assert span["end_mm"] == pytest.approx(end)
        assert span["thickness_mm"] == pytest.approx(3)
        assert math.dist(event["start_mm"], span["entry_mm"]) == pytest.approx(start)
        assert math.dist(event["start_mm"], span["exit_mm"]) == pytest.approx(end)
    assert report["paths"] == probe_segments(doc, segments, accelerate=False)["paths"]


def test_tangent_and_endpoint_uncertainty_survive_other_confirmed_blockers():
    assembly = _single(example("plate.json"))
    packet = _paths(
        tangent=[[-40, 11, 2], [40, 11, 2]],
        two_walls=[[-40, 0, 2], [40, 0, 2]],
        mixed=[[15, 0, -2], [15, 0, 0], [15, 0, 4]],
    )
    report = check_paths(assembly, packet, {"front": "obstacle"})
    assert report["status"] == "blocked"
    rows = _rows(report)
    assert rows["tangent"]["status"] == "unknown"
    assert rows["tangent"]["events"][0]["reason"] == "tangent_probe"
    (wall,) = rows["two_walls"]["events"]
    assert [s["thickness_mm"] for s in wall["intervals"]] == pytest.approx([21, 21])
    assert rows["mixed"]["status"] == "blocked"
    assert [e["status"] for e in rows["mixed"]["events"]] == ["unknown", "blocked"]
    assert report["pairs"]["unknown"] == 2 and report["by_path"]["unknown"] == 1


def test_published_examples_and_fixed_sample_aperture_fault():
    doc = example("barrel.json")
    roles, packet = _example("roles"), _example("paths")
    good = check_paths(doc, packet, roles)
    assert good["status"] == "clear"
    shifted = check_paths(doc, packet, roles, positions={"ring": 20})
    assert shifted["by_path"] == {"clear": 1, "blocked": 1, "unknown": 0}
    (shifted_hit,) = _rows(shifted)["edge"]["events"]
    assert (shifted_hit["instance"], shifted_hit["segment"]) == ("ring", 1)
    faulty = deepcopy(doc)
    profile = faulty["parts"]["retainer"]["features"][0]["profile"]
    profile[0][0] = profile[-1][0] = 6
    bad = check_paths(faulty, packet, roles)
    assert bad["input_id"] == good["input_id"] and bad["assembly_id"] != good["assembly_id"]
    assert bad["query_id"] != good["query_id"] and bad["pose_id"] != good["pose_id"]
    assert bad["status"] == "blocked" and _rows(bad)["axis"]["status"] == "clear"
    (event,) = _rows(bad)["edge"]["events"]
    assert event["instance"] == "ring" and event["intervals"][0]["thickness_mm"] == pytest.approx(2)
    for role in ("reference", "optical"):
        excluded = check_paths(faulty, packet, {**roles, "ring": role})
        assert excluded["status"] == "clear" and excluded["instances"] == ["housing"]
        assert excluded["query_id"] != bad["query_id"]
    segments = _example("segments")["segments"]
    assert probe_segments(doc, segments)["status"] == "clear"
    moved = probe_segments(doc, segments, positions={"ring": 4}, instances=["ring"])
    assert moved["instances"] == ["ring"] and moved["status"] == "blocked"
    assert _rows(moved)["before_ring"]["events"][0]["local_start_mm"] == [7.5, 0, -3]
    assert (
        probe_segments(doc, segments, positions={"ring": 4}, instances=["housing"])["status"]
        == "clear"
    )


def test_broad_phase_matches_exhaustive_probes_across_poses_and_reuses_local_gauges(monkeypatch):
    from os_mech import _kernel

    scene = Assembly(example("barrel.json"))
    segments = _segments(
        axis=([0, 0, -4], [0, 0, 24]),
        outside=([16, 0, -5], [16, 0, 26]),
        reverse=([6.9, 0, 24], [6.9, 0, -5]),
        shoulder=([8.5, 0, -4], [8.5, 0, 24]),
        tangent=([7, 0, -5], [7, 0, 25]),
        slanted=([0, 0, 0], [8, 0, 24]),
        crosswise=([-20, 1, 9], [20, 1, 9]),
        near_cap=([5, 0, 9], [9, 0, 9]),
        oblique=([7, 0, 9], [7.2, 0, 9.000000001]),
    )
    for position in (8, 20):
        fast = probe_segments(scene, segments, positions={"ring": position})
        slow = probe_segments(scene, segments, positions={"ring": position}, accelerate=False)
        for key in ("status", "paths", "by_path", "by_instance", "pose_id", "input_id"):
            assert fast[key] == slow[key]
        assert fast["pairs"]["bore_culled"] > 0 and fast["pairs"]["box_culled"] > 0
        assert slow["pairs"]["probed"] == slow["pairs"]["total"] == len(segments) * 2
        assert fast["bore_bounds"]["retainer"]["radius_mm"] < 7
        assert fast["bore_bounds"]["housing"]["radius_mm"] < 8
        fast["bore_bounds"]["retainer"]["radius_mm"] = 1000

        def forbid_rebuild(*args):
            pytest.fail("Local gauges should be reusable after a rigid displacement")

        monkeypatch.setattr(_kernel, "measure", forbid_rebuild)


def test_sloped_segments_through_rotated_stock_match_exhaustive_results():
    doc = example("barrel.json")
    frame = Frame.axis_angle((1, 3, -2), 47, origin=(120, 16, -9))
    doc["instances"][0]["frame"] = frame.to_dict()
    doc["instances"][1]["parent"] = "housing"
    scene = Assembly(doc)
    segments = _segments(
        **{
            str(i): (frame.point((0.5 * i, -0.2, -6)), frame.point((0.1 * i, 0.3 * i, 25)))
            for i in range(32)
        }
    )
    for position in (0, 15):
        fast = probe_segments(scene, segments, positions={"ring": position})
        oracle = probe_segments(scene, segments, positions={"ring": position}, accelerate=False)
        assert fast["pairs"]["bore_culled"] and fast["pairs"]["blocked"]
        assert fast["paths"] == oracle["paths"]


def test_failed_bore_evidence_falls_back_to_geometry(monkeypatch):
    from os_mech import _kernel

    def fail_gauge(*args):
        raise KernelError("measurement_failed", "Failed gauge")

    monkeypatch.setattr(_kernel, "measure", fail_gauge)
    segments = _segments(**{str(x): ([x, 0, -2], [x, 0, 24]) for x in range(10)})
    report = probe_segments(example("barrel.json"), segments)
    assert report["bore_bounds"] == {}
    assert report["pairs"]["probed"] == report["pairs"]["total"]
    assert _rows(report)["8"]["status"] == "blocked"


def test_uncertain_world_coordinates_and_shallow_clip_cannot_prove_clear_or_blocked():
    # Only 0.0000005 mm deep at the tip despite 0.005 mm nominal overlap.
    segments = _segments(
        grazing=([14, 0, -0.0001], [15.005, 0, 0.0000005]),
        remote=([1e80, 0, 0], [1e80, 0, 10]),
    )
    doc = _single(example("plate.json"))
    report = probe_segments(doc, segments)
    assert report["status"] == "unknown"
    rows = _rows(report)
    assert rows["grazing"]["events"][0]["recheck_reason"] == "ambiguous_probe"
    assert rows["remote"]["events"][0]["reason"] == "insufficient_precision"
    assert report["paths"] == probe_segments(doc, segments, accelerate=False)["paths"]
    doc["instances"][0]["frame"] = Frame((1e80, 0, 0)).to_dict()
    assert probe_segments(doc, segments)["pairs"]["unknown"] == 2


def test_fingerprints_bind_source_metadata_geometry_and_exact_scope_without_aliases():
    scene = Assembly(example("barrel.json"))
    packet, roles = _example("paths"), _example("roles")
    original = check_paths(scene, packet, roles)
    packet["metadata"]["sample"] = {"trace": ["subgroup", 3], "complete": False}
    new = check_paths(scene, packet, roles)
    assert new["input_id"] != original["input_id"] and new["query_id"] != original["query_id"]
    assert new["paths"] == original["paths"]
    packet["source"] += "/updated"
    assert check_paths(scene, packet, roles)["input_id"] != new["input_id"]
    roles["ring"] = "reference"
    packet["frame"]["origin"][2] = 45
    assert new["roles"]["ring"] == "obstacle" and new["frame"]["origin"][2] == 0
    segments = _example("segments")["segments"]
    a = probe_segments(scene, segments, instances=["housing", "ring"])
    b = probe_segments(scene, segments, instances=["ring", "housing"])
    c = probe_segments(scene, segments, instances=["ring"])
    assert a == b and c["query_id"] != b["query_id"]
    assert a["input_id"] == c["input_id"]


@pytest.mark.parametrize(
    "overwrite",
    [
        {"source": " "},
        {"units": "m"},
        {"schema": "another"},
        {"unexpected": 1},
        {"path_ids": []},
        {"path_ids": ["axis", "axis"]},
        {"path_ids": ["axis", "missing"]},
        {"path_ids": ["axis", "edge", "extra"]},
        {"path_ids": [1]},
        {"paths": []},
        {"paths": [_example("paths")["paths"][0]] * 2},
        {"frame": {}},
        {"frame": {**Frame().to_dict(), "x": [0, 0, 1]}},
        {"metadata": [1]},
        {"metadata": {"tag": math.inf}},
        {"metadata": {"nested": {3: True}}},
        {"metadata": {"bad_string": "\ud800"}},
        {"metadata": {"bad": object()}},
    ],
)
def test_malformed_manifest_frame_and_non_json_metadata_are_rejected(overwrite):
    with pytest.raises(ModelError) as error:
        check_paths(example("barrel.json"), {**_example("paths"), **overwrite}, _example("roles"))
    assert error.value.path.startswith("packet.")


@pytest.mark.parametrize(
    "vertices",
    [
        [[0, 0, 0]],
        [[0, 0], [0, 0, 3]],
        [[0, 0, 0], [0, 0, 0]],
        [[0, 0, 0], [0, 0, 2e-6]],
        [[0, 0, 0], [0, 0, math.nan]],
        [[True, 0, 0], [0, 0, 3]],
        [[0, 0, 0], [1, 0, 0], [1, 0, 0]],
    ],
)
def test_invalid_or_unresolvable_segments_are_input_errors(vertices):
    with pytest.raises(ModelError) as error:
        check_paths(example("barrel.json"), _paths(test=vertices), _example("roles"))
    assert error.value.path.startswith("packet.paths[0].vertices_mm")


def test_no_implicit_instances_empty_targets_or_unclassified_roles():
    scene = Assembly(example("barrel.json"))
    for roles in (
        {"ring": "obstacle"},
        {**_example("roles"), "unrelated": "reference"},
        {"ring": "optical", "housing": "reference"},
        {"ring": "obstacle", "housing": "ignore"},
    ):
        with pytest.raises(ModelError):
            check_paths(scene, _example("paths"), roles)
    segments = _example("segments")["segments"]
    for instances in ([], ["ring", "ring"], ["missing"], "ring"):
        with pytest.raises(ModelError):
            probe_segments(scene, segments, instances=instances)
    for options in ({"positions": {"ring": 50}}, {"accelerate": 1}):
        with pytest.raises(ModelError):
            probe_segments(scene, segments, **options)
    for bad in ([], segments * 2, [{"start_mm": [0, 0, 0], "end_mm": [0, 0, 3]}]):
        with pytest.raises(ModelError):
            probe_segments(scene, bad)
