"""World-fixed solid gauges, conservative culling and independent batch evidence."""

import json
from copy import deepcopy
from pathlib import Path

import pytest

from os_mech import Assembly, Frame, KernelError, ModelError, build, loads
from os_mech.gauges import check_gauges


def read(name):
    path = Path(__file__).resolve().parents[1] / "examples" / f"{name}.json"
    return loads(path.read_text(encoding="utf-8"))


def box(origin=(0, 0, 0), size=(1, 1, 1)):
    return dict(
        schema="os-mech/design/1",
        units="mm",
        features=[dict(id="block", op="box", origin=origin, size=size)],
        result="block",
    )


def assembly(**fields):
    return dict(
        schema="os-mech/assembly/1",
        units="mm",
        parts={"unit": box()},
        instances=[dict(id="target", part="unit", **fields)],
    )


def gauge(x=2, **fields):
    return {
        "id": "probe",
        "design": box(),
        "frame": Frame((x, 0, 0)).to_dict(),
        "minimum_mm": 0,
        **fields,
    }


def witness(report):
    return report["checks"][0]["instances"][0]


def test_barrel_batch_culls_only_separated_pairs_and_leaves_pose_unchanged():
    doc, request = read("barrel"), read("gauges")
    before = deepcopy((doc, request))
    scene = Assembly(doc)
    rest = scene.report()
    fast = check_gauges(scene, **request)
    exact = check_gauges(doc, **request, accelerate=False)
    assert fast["schema"] == "os-mech/gauge-report/1"
    assert fast["status"] == exact["status"] == "pass"
    assert fast["pose_id"] == exact["pose_id"] == rest["pose_id"]
    assert fast["pair_count"] == exact["narrow_count"] == 3
    assert fast["narrow_count"] == 2 and fast["culled_count"] == 1
    assert exact["culled_count"] == 0 and fast["query_id"] != exact["query_id"]
    pin, stop = fast["checks"]
    assert pin["design_id"] == build(request["gauges"][0]["design"]).design_id
    assert [r["instance"] for r in pin["instances"]] == ["housing", "ring"]
    assert [r["gap_mm"] for r in pin["instances"]] == pytest.approx([2, 1])
    (clear,) = stop["instances"]
    assert clear["instance"] == "ring" and clear["method"] == "aabb"
    assert not {"gap_mm", "nearest_mm", "interference_mm3"}.intersection(clear)
    assert 0.5 < clear["lower_bound_mm"] < exact["checks"][1]["instances"][0]["gap_mm"] == 5
    moved = check_gauges(scene, **request, positions={"ring": 2})
    assert moved["status"] == "fail" and moved["complete"]
    hit = moved["checks"][1]["instances"][0]
    assert hit["method"] == "exact" and hit["reason"] == "interference"
    assert hit["interference_mm3"] == pytest.approx(1)
    assert moved["pose_id"] != fast["pose_id"]
    assert moved["query_id"] != fast["query_id"]
    assert moved["requirements_id"] == fast["requirements_id"] == exact["requirements_id"]
    assert moved["assembly_id"] == fast["assembly_id"] == rest["assembly_id"]
    assert json.loads(json.dumps(moved, allow_nan=False)) == moved
    moved["checks"][1]["frame"]["origin"][0] = 100
    moved["positions"]["ring"] = 99
    assert (doc, request) == before and scene.report() == rest
    assert not scene._balls


@pytest.mark.parametrize("accelerate", [True, False])
def test_fixed_slit_gauge_exposes_micron_shifts_in_a_rotated_foil(accelerate):
    frame = dict(origin=[-148, 0, 24], x=[0, 1, 0], z=[1, 0, 0])
    joint = dict(type="prismatic", axis=[0, 1, 0], limits=[-0.05, 0.05], value=0)
    doc = assembly(frame=frame, joint=joint)
    foil = box([-1, -1, -0.025], [2, 2, 0.025])
    foil["features"] += [
        dict(id="window", op="box", origin=[-0.022, -0.18, -1], size=[0.044, 0.36, 2]),
        dict(id="foil", op="cut", left="block", right="window"),
    ]
    foil["result"] = "foil"
    doc["parts"]["unit"] = foil
    scene = Assembly(doc)
    probe = gauge(
        design=box([-0.018655, -0.15, -0.05], [0.03731, 0.3, 0.1]),
        frame=frame,
        instances=["target"],
        minimum_mm=0.0008,
    )
    rest = check_gauges(scene, [probe], accelerate=accelerate)
    assert rest["status"] == "pass" and rest["narrow_count"] == 1
    assert witness(rest)["gap_mm"] == pytest.approx(0.003345, abs=1e-10)
    left, right = witness(rest)["nearest_mm"]
    assert abs(left[1]) == pytest.approx(0.018655)
    assert abs(right[1]) == pytest.approx(0.022)
    for shift in (0.01, 0.04):
        moved = check_gauges(scene, [probe], positions={"target": shift}, accelerate=accelerate)
        assert moved["status"] == "fail" and moved["narrow_count"] == 1
        assert moved["requirements_id"] == rest["requirements_id"]
        hit = witness(moved)
        assert hit["interference_mm3"] == pytest.approx((shift - 0.003345) * 0.3 * 0.025)
        assert hit["gap_mm"] == 0 and hit["nearest_mm"] is None


def test_contact_ambiguity_equality_positive_minimum_and_failure_precedence():
    requests = [
        gauge(1, id="touch"),
        gauge(1.0000005, id="near"),
        gauge(2, id="equal", minimum_mm=1),
        gauge(2, id="short", minimum_mm=1.01),
        gauge(1, id="touch_with_limit", minimum_mm=0.01),
    ]
    scene = Assembly(assembly())
    result = check_gauges(scene, requests)
    assert result["status"] == "fail" and not result["complete"]
    assert result["unresolved_count"] == 2
    assert result["narrow_count"] == len(requests)
    assert [(r["status"], r["instances"][0]["reason"]) for r in result["checks"]] == [
        ("unknown", "unresolved_contact"),
        ("unknown", "unresolved_contact"),
        ("pass", "clear"),
        ("fail", "insufficient_gap"),
        ("fail", "insufficient_gap"),
    ]
    assert check_gauges(scene, requests[:3])["status"] == "unknown"


def test_remote_pivot_precision_cannot_be_ignored_by_the_broad_phase():
    huge = 1.25 * 2**53
    rotor = dict(type="revolute", axis=[0, 0, 1], pivot=[0, 0, huge], limits=[0, 90], value=0)
    doc = assembly(joint=rotor)
    for accelerate in (True, False):
        row = witness(check_gauges(doc, [gauge()], accelerate=accelerate))
        assert row["gap_mm"] == pytest.approx(1)
        assert row["reason"] == "placement_precision" and row["status"] == "unknown"


def test_child_tracks_parent_rotation_while_world_gauge_stays_fixed():
    rotor = dict(type="revolute", axis=[0, 0, 1], pivot=[0, 0, 0], limits=[0, 90], value=0)
    doc = assembly(joint=rotor)
    doc["instances"].append(
        dict(id="tip", parent="target", part="unit", frame=Frame((5, 0, 0)).to_dict())
    )
    probe = gauge(instances=["tip"], frame=Frame((-1, 5, 0)).to_dict())
    scene = Assembly(doc)
    assert check_gauges(scene, [probe])["culled_count"] == 1
    moved = check_gauges(scene, [probe], positions={"target": 90})
    assert moved["status"] == "fail" and moved["pair_count"] == 1
    assert witness(moved)["interference_mm3"] == pytest.approx(1)


def test_arbitrary_design_selectors_and_resolved_identities():
    doc = assembly()
    doc["instances"].append(dict(id="second", part="unit", frame=Frame((3, 0, 0)).to_dict()))
    design = box(size=["$width", 1, 1])
    design["parameters"] = {"width": 1}
    design["features"] += [
        dict(id="tool", op="cylinder", origin=[0.5, 0.5, -1], height=3, radius=0.25),
        dict(id="bored", op="cut", left="block", right="tool"),
    ]
    design["result"] = "bored"
    request = gauge(3, design=design, instances=["target"])
    single = check_gauges(doc, [request])
    assert single["status"] == "pass" and single["pair_count"] == 1
    same = deepcopy(request)
    same["design"]["parameters"]["width"] = 1.0
    assert check_gauges(doc, [same])["query_id"] == single["query_id"]
    both = check_gauges(doc, [dict(request, instances=["second", "target"])])
    assert both["status"] == "fail" and both["pair_count"] == 2
    assert witness(both)["instance"] == "second"
    assert witness(both)["interference_mm3"] == pytest.approx(build(design).volume_mm3)
    for changed in (
        dict(request, instances=["second"]),
        dict(request, minimum_mm=1),
        dict(request, frame=Frame((0, 1, 0)).to_dict()),
        dict(request, design=box()),
    ):
        result = check_gauges(doc, [changed])
        assert result["query_id"] != single["query_id"]
        assert result["requirements_id"] != single["requirements_id"]


def test_batch_reuses_design_and_target_and_falls_back_if_boxes_fail(monkeypatch):
    from os_mech import _gauge_bounds, _kernel

    scene = Assembly(assembly())
    builds, placements = [], []
    native_build, native_place = _kernel.build, Assembly._shape_at

    def record_build(design):
        builds.append(design["result"])
        return native_build(design)

    def record_place(self, name, pose):
        placements.append(name)
        return native_place(self, name, pose)

    def no_box(*_):
        raise KernelError("bounds_failed", "No separating box")

    monkeypatch.setattr(_kernel, "build", record_build)
    monkeypatch.setattr(Assembly, "_shape_at", record_place)
    monkeypatch.setattr(_gauge_bounds, "padded_box", no_box)
    reply = check_gauges(scene, [gauge(5), gauge(6, id="second")])
    assert builds == ["block"] and placements == ["target"]
    assert reply["status"] == "pass" and reply["narrow_count"] == 2
    assert witness(reply)["gap_mm"] == 4


def test_failed_temporary_solid_is_local_to_its_check():
    broken = box()
    broken["features"].append(dict(id="empty", op="cut", left="block", right="block"))
    broken["result"] = "empty"
    reply = check_gauges(assembly(), [gauge(design=broken), gauge(4, id="other")])
    assert reply["status"] == "unknown" and reply["unresolved_count"] == 1
    assert witness(reply)["error"]["feature"] == "empty"
    assert reply["checks"][1]["status"] == "pass"


def test_unresolved_pair_does_not_hide_the_next_collision(monkeypatch):
    from os_mech import _kernel

    doc = assembly()
    doc["instances"].append(dict(id="other", part="unit", frame=Frame((3, 0, 0)).to_dict()))
    measure = _kernel.measure
    calls = 0

    def fail_once(a, b):
        nonlocal calls
        calls += 1
        if calls == 1:
            raise KernelError("measurement_failed", "No nearest points")
        return measure(a, b)

    monkeypatch.setattr(_kernel, "measure", fail_once)
    reply = check_gauges(doc, [gauge(3, instances=["target", "other"])], accelerate=False)
    assert reply["status"] == "fail" and reply["unresolved_count"] == 1
    assert reply["narrow_count"] == 2 and not reply["complete"]
    first, second = reply["checks"][0]["instances"]
    assert first["status"] == "unknown" and first["error"]["code"] == "measurement_failed"
    assert second["instance"] == "other" and second["reason"] == "interference"


@pytest.mark.parametrize(
    ("requests", "path"),
    [
        ([], "gauges"),
        ({}, "gauges"),
        ([gauge(), gauge()], "gauges[1].id"),
        ([gauge(id=" ")], "gauges[0].id"),
        ([gauge(extra=0)], "gauges[0].extra"),
        ([{"id": "test", "design": box()}], "gauges[0].frame"),
        ([dict(id="test", design=box(), frame=Frame().to_dict())], "gauges[0].minimum_mm"),
        ([gauge(instances=[])], "gauges[0].instances"),
        ([gauge(instances="target")], "gauges[0].instances"),
        ([gauge(instances=["target", "target"])], "gauges[0].instances[1]"),
        ([gauge(instances=["unit"])], "gauges[0].instances[0]"),
        ([gauge(minimum_mm=True)], "gauges[0].minimum_mm"),
        ([gauge(minimum_mm=-0.01)], "gauges[0].minimum_mm"),
        ([gauge(minimum_mm=float("nan"))], "gauges[0].minimum_mm"),
        ([gauge(design=box(size=[0, 1, 1]))], "gauges[0].design.features[0].size[0]"),
        ([gauge(frame=dict(origin=[0, 0, 0], x=[1, 0, 0], z=[1, 0, 0]))], "gauges[0].frame"),
    ],
)
def test_invalid_batch_has_an_indexed_error(requests, path):
    with pytest.raises(ModelError) as error:
        check_gauges(assembly(), requests)
    assert error.value.path == path


def test_invalid_target_options_and_pose_are_rejected_before_measurements():
    for subject in (None, box(), build(box())):
        with pytest.raises(ModelError):
            check_gauges(subject, [gauge()])
    scene = Assembly(read("barrel"))
    for options in (
        dict(positions={"ring": 30}),
        dict(positions={"unknown": 0}),
        dict(accelerate=1),
    ):
        with pytest.raises(ModelError):
            check_gauges(scene, [gauge()], **options)
