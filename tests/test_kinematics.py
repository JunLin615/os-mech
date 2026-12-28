"""Directed placements, structural joint count and independent assembly snapshots."""

import json
from copy import deepcopy
from itertools import product
from math import dist

import pytest

from os_mech import engine
from os_mech._kernel import measure
from os_mech.errors import KernelError
from os_mech.frames import Frame
from os_mech.kinematics import Mechanism
from os_mech.model import ModelError


def _cube():
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": [{"op": "box", "id": "body", "origin": [-1, -1, -1], "size": [2, 2, 2]}],
        "result": "body",
    }


def _slide(**changes):
    return {"type": "prismatic", "axis": [1, 0, 0], "limits": [-5, 5], "value": 3, **changes}


def _hinge(**changes):
    return {
        "type": "revolute",
        "pivot": [1, 0, 0],
        "axis": [0, 0, 1],
        "limits": [-360, 360],
        "value": 90,
        **changes,
    }


def _assembly(*instances):
    return {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {"cube": _cube()},
        "instances": [{"part": "cube", **item} for item in instances],
    }


def _chain():
    return _assembly(
        {"id": "tip", "parent": "hinge", "frame": Frame((1, 2, 0)).to_dict()},
        {
            "id": "hinge",
            "parent": "slide",
            "frame": Frame((3, 0, 0)).to_dict(),
            "joint": _hinge(),
        },
        {
            "id": "slide",
            "parent": "base",
            "frame": Frame((2, 1, 0)).to_dict(),
            "joint": _slide(),
        },
        {"id": "base", "frame": Frame.axis_angle((0, 0, 1), 90, (5, 7, 0)).to_dict()},
    )


def test_child_before_parent_joint_before_fixed_frame_and_nonzero_pivot():
    mechanism = Mechanism(_chain())
    frames = mechanism.frames()
    assert frames["base"].origin == (5, 7, 0)
    assert frames["slide"].origin == (4, 12, 0)
    assert frames["hinge"].origin == (2, 13, 0)
    assert frames["hinge"].x == (-1, 0, 0)
    assert frames["tip"].origin == (1, 11, 0)
    moved = mechanism.summary({"hinge": 0, "slide": -5})
    assert moved["dof"] == 2
    assert moved["positions"] == {"hinge": 0, "slide": -5}
    records = {record["id"]: record for record in moved["instances"]}
    assert records["hinge"]["joint"]["value"] == 0
    assert records["hinge"]["frame"]["origin"] == [4, 7, 0]
    assert records["hinge"]["parent"] == "slide"
    assert mechanism.positions({"hinge": -360}) == {"hinge": -360, "slide": 3}
    assert mechanism.frames() == frames


def test_bom_counts_occurrences_and_parts_build_once(monkeypatch):
    source = _chain()
    source["parts"]["base"] = _cube()
    source["parts"]["base"]["features"][0]["size"][0] = 7
    source["instances"][-1]["part"] = "base"
    built = []
    original = engine.build

    def count(design):
        built.append(design)
        return original(design)

    monkeypatch.setattr(engine, "build", count)
    mechanism = Mechanism(source)
    bom = {row["part"]: row for row in mechanism.summary()["bom"]}
    assert bom["base"]["quantity"] == 1
    assert bom["cube"] == {
        "part": "cube",
        "quantity": 3,
        "instances": ["hinge", "slide", "tip"],
        "design_id": mechanism.parts["cube"].report()["design_id"],
    }
    assert bom["base"]["design_id"] != bom["cube"]["design_id"]
    assert mechanism.parts["cube"] is mechanism.parts["cube"]
    mechanism._shape_at("tip")
    mechanism._shape_at("tip", {"slide": 0})
    assert len(built) == 2


def test_assembly_identity_is_independent_of_instance_order_and_temporary_pose():
    source = _chain()
    mechanism = Mechanism(source)
    summary = mechanism.summary()
    assert json.loads(json.dumps(summary, allow_nan=False)) == summary
    assert mechanism.summary({"slide": 2})["assembly_id"] == summary["assembly_id"]
    source["instances"].reverse()
    assert Mechanism(source).summary() == summary
    source["instances"][1]["joint"]["value"] = 2
    assert Mechanism(source).summary()["assembly_id"] != summary["assembly_id"]
    source["instances"][1]["joint"]["value"] = 3
    source["parts"]["cube"]["features"][0]["size"][1] = 7
    assert Mechanism(source).summary()["assembly_id"] != summary["assembly_id"]


def test_assembly_documents_reports_and_native_copies_are_isolated():
    source = _assembly({"id": "fixed"}, {"id": "jaw", "joint": _slide()})
    original = deepcopy(source)
    mechanism = Mechanism(source)
    summary = mechanism.summary()
    assert source == original
    source["instances"][1]["joint"]["value"] = 1
    source["parts"]["cube"]["features"].clear()
    mechanism.parts.clear()
    mechanism.instances["jaw"]["joint"]["axis"][0] = -1
    mechanism.positions()["jaw"] = 2
    other = mechanism.summary()
    other["instances"][0]["frame"]["x"][0] = -1
    other["instances"][1]["joint"]["limits"][0] = 2
    other["bom"][0]["instances"].clear()
    assert mechanism.summary() == summary
    base = mechanism._shape_at("fixed")
    moved = mechanism._shape_at("jaw", {"jaw": 1})
    assert not base.IsPartner(moved)
    assert not base.IsPartner(mechanism.parts["cube"]._shape)
    assert measure(base, moved)["interference_mm3"] == pytest.approx(4)
    assert measure(base, mechanism._shape_at("jaw"))["gap_mm"] == pytest.approx(1)
    assert measure(base, moved)["interference_mm3"] == pytest.approx(4)


def test_deep_chains_use_iterative_placement_and_fixed_poses_have_no_dof():
    links = [
        {"id": str(i), "parent": str(i + 1), "frame": Frame((1, 0, 0)).to_dict()}
        for i in range(1100)
    ]
    mechanism = Mechanism(_assembly(*links, {"id": "1100"}))
    assert mechanism.summary()["dof"] == 0
    assert mechanism.frames()["0"].origin == (1100, 0, 0)
    assert mechanism.motion_bound("0", {}, {}) == 0


@pytest.mark.parametrize(
    ("instances", "code", "path"),
    [
        ([], "invalid_type", "instances"),
        ([{"id": "one", "part": "bad"}], "unknown_part", "instances[0].part"),
        ([{"id": "one"}, {"id": "one"}], "duplicate_id", "instances[1].id"),
        ([{"id": "one", "parent": "none"}], "unknown_instance", "instances[0].parent"),
        ([{"id": "one", "parent": "one"}], "parent_cycle", "instances[0].parent"),
        (
            [{"id": "a", "parent": "b"}, {"id": "b", "parent": "a"}],
            "parent_cycle",
            "instances[1].parent",
        ),
        ([{"id": "one", "frame": None}], "invalid_type", "instances[0].frame"),
        ([{"id": "one", "fixed": True}], "unknown_field", "instances[0].fixed"),
        ([{"id": "one", "joint": None}], "invalid_type", "instances[0].joint"),
    ],
)
def test_strict_instance_graph(instances, code, path):
    with pytest.raises(ModelError) as caught:
        Mechanism(_assembly(*instances))
    assert (caught.value.code, caught.value.path) == (code, path)


@pytest.mark.parametrize(
    ("joint", "code", "field"),
    [
        (_slide(type="fixed"), "unsupported_joint", "type"),
        (_slide(type="revolute"), "missing_field", "pivot"),
        (_slide(pivot=[0, 0, 0]), "unknown_field", "pivot"),
        (_slide(axis=[0, 0, 0]), "invalid_axis", "axis"),
        (_slide(axis=[0, 1, 1]), "invalid_axis", "axis"),
        (_slide(axis=[0, 0, True]), "invalid_number", "axis[2]"),
        (_slide(limits=[1, 1]), "invalid_limits", "limits"),
        (_slide(limits=[5, 1]), "invalid_limits", "limits"),
        (_slide(limits=[1, 2, 3]), "invalid_limits", "limits"),
        (_slide(limits=[-5, float("inf")]), "invalid_number", "limits[1]"),
        (_slide(value=True), "invalid_number", "value"),
        (_hinge(value=-361), "joint_limit", "value"),
        (_hinge(pivot=[0, 0]), "invalid_type", "pivot"),
    ],
)
def test_joint_validation(joint, code, field):
    with pytest.raises(ModelError) as caught:
        Mechanism(_assembly({"id": "joint", "joint": joint}))
    assert (caught.value.code, caught.value.path) == (code, f"instances[0].joint.{field}")


def test_nested_part_diagnostic_and_runtime_pose_validation():
    source = _chain()
    mechanism = Mechanism(source)
    source["parts"]["cube"]["features"][0]["size"][1] = 0
    with pytest.raises(ModelError) as caught:
        Mechanism(source)
    assert caught.value.path == "parts.cube.features[0].size[1]"
    for key, value, code in [
        ("base", 1, "unknown_joint"),
        ("other", 1, "unknown_joint"),
        ("slide", 5.01, "joint_limit"),
        ("hinge", False, "invalid_number"),
    ]:
        with pytest.raises(ModelError) as caught:
            mechanism.positions({key: value}, path="checks[1].start")
        assert (caught.value.code, caught.value.path) == (code, f"checks[1].start.{key}")
    with pytest.raises(ModelError, match="No instance"):
        mechanism._shape_at("missing")
    with pytest.raises(ModelError, match="No instance"):
        mechanism.motion_bound("missing", {}, {})


def test_translation_bound_includes_ancestors_and_ignores_unrelated_motion():
    mechanism = Mechanism(_chain())
    a, b = {"slide": -5}, {"slide": 5}
    assert mechanism.motion_bound("tip", a, b) == pytest.approx(10)
    assert mechanism.motion_bound("hinge", a, b) == pytest.approx(10)
    assert mechanism.motion_bound("base", a, b) == 0
    assert mechanism.motion_bound("slide", {"hinge": 0}, {"hinge": 360}) == 0


def test_full_turn_with_identical_endpoints_still_has_motion():
    mechanism = Mechanism(_assembly({"id": "arm", "joint": _hinge()}))
    start, end = {"arm": 0}, {"arm": 360}
    assert mechanism.frames(start) == mechanism.frames(end)
    assert mechanism.motion_bound("arm", start, end) >= 4
    assert mechanism.motion_bound("arm", start, {"arm": 1}) < 0.1


def test_rotating_ancestor_accounts_for_a_descendant_extending_mid_path():
    mechanism = Mechanism(
        _assembly(
            {"id": "arm", "joint": _hinge(pivot=[0, 0, 0])},
            {"id": "slide", "parent": "arm", "joint": _slide(limits=[0, 100])},
            {"id": "tip", "parent": "slide", "frame": Frame((1, 0, 0)).to_dict()},
        )
    )
    a, b = {"arm": 0, "slide": 0}, {"arm": 360, "slide": 100}
    # Tip centres at t=1/2 and t=1 are -51 mm and 101 mm on the X axis.
    bound = mechanism.motion_bound("tip", a, b)
    assert bound >= 152
    assert mechanism.motion_bound("tip", b, a) == pytest.approx(bound)
    assert mechanism.motion_bound("tip", a, {"arm": 1, "slide": 0.1}) < 0.2


def test_mixed_oblique_joint_bounds_cover_all_pairs_of_sampled_box_corners():
    source = _chain()
    source["instances"][3]["joint"] = _hinge(axis=[0, 0.6, 0.8], pivot=[2, -4, 5])
    mechanism = Mechanism(source)
    a = {"base": -35, "slide": -4, "hinge": 270}
    b = {"base": 100, "slide": 2, "hinge": -63}
    frames = [
        mechanism.frames({k: v + (b[k] - v) * i / 32 for k, v in a.items()})["tip"]
        for i in range(33)
    ]
    bound = mechanism.motion_bound("tip", a, b)
    for corner in product((-1, 1), repeat=3):
        points = [frame.point(corner) for frame in frames]
        assert max(dist(p, q) for p in points for q in points) <= bound


def test_nonfinite_motion_does_not_produce_a_usable_certificate():
    joint = _slide(limits=[-1e308, 1e308])
    mechanism = Mechanism(_assembly({"id": "slide", "joint": joint}))
    with pytest.raises(KernelError) as caught:
        mechanism.motion_bound("slide", {"slide": -1e308}, {"slide": 1e308})
    assert caught.value.code == "motion_bound_failed"


def test_small_slide_survives_cancellation_in_the_same_or_a_later_frame():
    from os_mech import Assembly

    huge = 1.25 * 2**53
    offset = Frame((-huge, 0, 0)).to_dict()
    assembly = Assembly(
        _assembly(
            {"id": "root", "frame": Frame((huge, 0, 0)).to_dict()},
            {"id": "a", "parent": "root", "frame": offset, "joint": _slide()},
            {"id": "b", "parent": "root", "joint": _slide()},
            {"id": "tip", "parent": "b", "frame": offset},
            {"id": "stop", "frame": Frame((2.5, 0, 0)).to_dict()},
        )
    )
    frames = assembly.frames({"a": 0.9, "b": 0.9})
    assert frames["a"].origin == frames["tip"].origin == (0.9, 0, 0)
    check = {
        "id": "stroke",
        "kind": "path",
        "left": "a",
        "right": "stop",
        "start": {"a": 0},
        "end": {"a": 0.9},
        "segments": 4,
        "minimum_mm": 0,
    }
    req = {"schema": "os-mech/assembly-requirements/1", "units": "mm", "checks": [check]}
    result = assembly.report(req)["checks"][0]
    assert result["status"] == "fail"
    assert result["samples"][-1]["interference_mm3"] == pytest.approx(0.4 * 2 * 2)


def test_pivot_stays_fixed_when_large_offsets_cancel():
    huge = 1.25 * 2**53
    scene = Mechanism(
        _assembly(
            {"id": "root", "frame": Frame((-huge, 0, 0)).to_dict()},
            {
                "id": "rotor",
                "parent": "root",
                "frame": Frame((huge, 0, 0)).to_dict(),
                "joint": _hinge(pivot=[huge, 0, 0]),
            },
        )
    )
    for angle in (140, 140.5, 141):
        assert scene.frames({"rotor": angle})["rotor"].origin == (0, 0, 0)
    # No sub-millimetre path certificate at this coordinate resolution.
    assert scene.motion_bound("rotor", {"rotor": 140}, {"rotor": 141}) > 1


def test_remote_pivot_retains_axial_offset_and_cannot_certify_unresolved_clearance():
    from os_mech import Assembly

    scene = Assembly(
        _assembly(
            {
                "id": "rotor",
                "frame": Frame((0, 0, 0.75)).to_dict(),
                "joint": _hinge(pivot=[0, 0, 1.25 * 2**53]),
            },
            {"id": "stop", "frame": Frame((0, 0, 2.5)).to_dict()},
            {"id": "farther", "frame": Frame((0, 0, 3)).to_dict()},
        )
    )
    for angle in (0, 45, 90, 360):
        assert scene.frames({"rotor": angle})["rotor"].origin == (0, 0, 0.75)
    checks = [
        {"id": k, "kind": "clearance", "left": "rotor", "right": k, "minimum_mm": 0}
        for k in ("stop", "farther")
    ]
    requirements = {"schema": "os-mech/assembly-requirements/1", "units": "mm", "checks": checks}
    hit, near = scene.report(requirements)["checks"]
    assert hit["status"] == "fail"
    assert hit["interference_mm3"] == pytest.approx(1)
    assert near["status"] == "unknown"
    assert near["reason"] == "placement_precision"
