"""Analytic and adversarial tests for physical datum binding and acceptance."""

import json
import math
from copy import deepcopy

import pytest
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec

from os_mech import KernelError, ModelError, _kernel, _surfaces, interfaces

BASE = {"id": "base", "op": "box", "origin": [-5, -4, 0], "size": [10, 8, 4]}
TOOL = {"id": "tool", "op": "cylinder", "origin": [0, 0, -1], "radius": 2, "height": 6}
CUT = {"id": "plate", "op": "cut", "left": "base", "right": "tool"}
SEAT = {"type": "plane", "point": [0, 0, 0], "normal": [0, 0, -1]}
BORE = {"type": "cylinder", "point": [0, 0, 0], "axis": [0, 0, 1], "radius": 2, "side": "inner"}


def _shape(*features):
    return _kernel.build({"features": features, "result": features[-1]["id"]})


def _check(name="seat", expected=SEAT, **fields):
    return interfaces.resolve_check(
        {
            "kind": "interface",
            "id": "anchor",
            "datum": name,
            "expect": expected,
            "tolerance_mm": 0.0001,
            "tolerance_deg": 0.001,
            **fields,
        },
        "checks[0]",
    )


@pytest.fixture(scope="module")
def plate():
    return _shape(BASE, TOOL, CUT)


def test_resolve_is_independent_and_closed():
    raw = {"bore": {**BORE, "point": ("$x", 2, 0), "radius": "$r"}}
    original = deepcopy(raw)
    resolved = interfaces.resolve_datums(raw, "datums", {"x": 3, "r": 4})
    assert resolved["bore"] == {**BORE, "point": [3, 2, 0], "radius": 4}
    assert interfaces.resolve_datums(resolved, "datums", {}) == resolved
    resolved["bore"]["axis"][0] = 1
    assert raw == original
    assert interfaces.resolve_datums({}, "datums", {}) == {}


@pytest.mark.parametrize(
    ("selector", "field"),
    [
        ({**SEAT, "normal": [0, 0, 0]}, "normal"),
        ({**SEAT, "normal": [0, 0, -1.01]}, "normal"),
        ({**SEAT, "normal": [0, 0, "$z"]}, "normal[2]"),
        ({**SEAT, "point": [True, 0, 1]}, "point[0]"),
        ({**SEAT, "point": [1, 2]}, "point"),
        ({**SEAT, "type": "cone"}, "type"),
        ({**SEAT, "side": "outer"}, "side"),
        ({**BORE, "side": "either"}, "side"),
        ({**BORE, "radius": 0}, "radius"),
        ({**BORE, "axis": [math.inf, 0, 0]}, "axis[0]"),
        ({k: v for k, v in BORE.items() if k != "side"}, "side"),
    ],
)
def test_invalid_selector_paths(selector, field):
    with pytest.raises(ModelError) as caught:
        interfaces.resolve_datums({"anchor": selector}, "datums", {"z": -1})
    assert caught.value.path == f"datums.anchor.{field}"


@pytest.mark.parametrize(
    ("fields", "path"),
    [
        ({"name": " "}, "datum"),
        ({"expected": {**BORE, "radius": "$r"}}, "expect.radius"),
        ({"tolerance_deg": 181}, "tolerance_deg"),
        ({"tolerance_deg": -1}, "tolerance_deg"),
        ({"tolerance_mm": -1}, "tolerance_mm"),
        ({"tolerance_mm": True}, "tolerance_mm"),
        ({"tolerance_mm": "$x"}, "tolerance_mm"),
        ({"surface_points": []}, "surface_points"),
        ({"surface_points": [[0, "$x", 0]]}, "surface_points[0][1]"),
        ({"ignore": True}, "ignore"),
    ],
)
def test_invalid_requirements_and_forbidden_parameter_references(fields, path):
    with pytest.raises(ModelError) as caught:
        _check(**fields)
    assert caught.value.path == f"checks[0].{path}"


def test_final_faces_and_snapshot_isolation(plate):
    selectors = {"bore": deepcopy(BORE), "seat": deepcopy(SEAT)}
    query = interfaces.Query(plate, selectors)
    selectors["seat"]["point"][2] = 4
    inspection = query.describe()
    assert inspection == _surfaces.describe(plate)
    assert inspection["bounds_mm"] == {"min": [-5, -4, 0], "max": [5, 4, 4]}
    assert len(inspection["faces"]) == 7
    bindings = query.inspect()
    assert {value["status"] for value in bindings.values()} == {"resolved"}
    (seat,) = bindings["seat"]["candidates"]
    (bore,) = bindings["bore"]["candidates"]
    assert seat["area_mm2"] == pytest.approx(80 - math.pi * 4)
    assert bore["area_mm2"] == pytest.approx(16 * math.pi)
    assert bore["centroid_mm"] == pytest.approx([0, 0, 2])
    assert bore["bounds_mm"] == {"min": [-2, -2, 0], "max": [2, 2, 4]}
    assert len(_surfaces.select(plate, BORE)) == 1
    json.dumps([inspection, bindings], allow_nan=False)
    seat["normal"][2] = 0
    bindings["seat"]["selector"]["point"][2] = 10
    inspection["faces"].clear()
    report = query.check(_check())
    assert report["status"] == "pass"
    report["actual"]["normal"][2] = 0
    assert query.inspect()["seat"]["selector"] == SEAT
    assert query.check(_check())["actual"]["normal"] == SEAT["normal"]
    assert len(query.describe()["faces"]) == 7


def test_revolved_profile_orientation_and_nonselectable_cones():
    profile = [[2, 0], [4, 0], [4, 3], [3, 4], [2, 4]]
    expected = {
        "seat": SEAT,
        "outer": {**BORE, "side": "outer", "radius": 4},
        "inner": BORE,
        "cap": {**SEAT, "point": [0, 0, 4], "normal": [0, 0, 1]},
    }
    for points in (profile, profile[::-1]):
        sleeve = _shape({"id": "sleeve", "op": "revolve", "profile": points})
        query = interfaces.Query(sleeve, expected)
        assert all(d["status"] == "resolved" for d in query.inspect().values())
        assert "cone" in {face["type"] for face in query.describe()["faces"]}


def test_world_placement_and_undirected_axis(plate):
    tr = gp_Trsf()
    tr.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), math.pi / 2)
    tr.SetTranslationPart(gp_Vec(3, 8, 5))
    placed = BRepBuilderAPI_Transform(plate, tr, False).Shape()
    seat = {**SEAT, "point": [3, 8, 5], "normal": [0, 1, 0]}
    bore = {**BORE, "point": [3, 0, 5], "axis": [0, 1, 0]}
    query = interfaces.Query(placed, {"seat": seat, "bore": bore})
    assert query.check(_check("seat", seat, surface_points=[[6, 8, 5]]))["status"] == "pass"
    assert query.check(_check("bore", bore, surface_points=[[5, 6, 5]]))["status"] == "pass"
    assert query.describe()["bounds_mm"]["min"] == pytest.approx([-2, 4, 1])
    assert query.describe()["bounds_mm"]["max"] == pytest.approx([8, 8, 9])


@pytest.mark.parametrize("shift", [(12, 0, 0), (0, -8, 0), (0, 0, 7), (-3, 4, 5)])
def test_relabelling_moved_geometry_cannot_change_fixed_acceptance(plate, shift):
    tr = gp_Trsf()
    tr.SetTranslation(gp_Vec(*shift))
    moved = BRepBuilderAPI_Transform(plate, tr, False).Shape()
    datums = {"seat": {**SEAT, "point": shift}, "bore": {**BORE, "point": shift}}
    query = interfaces.Query(moved, datums)
    assert all(item["status"] == "resolved" for item in query.inspect().values())
    seat = query.check(_check())
    bore = query.check(_check("bore", BORE))
    assert seat["offset_mm"] == pytest.approx(abs(shift[2]))
    assert bore["offset_mm"] == pytest.approx(math.hypot(*shift[:2]))
    assert "fail" in (seat["status"], bore["status"])


def test_missing_or_erased_datum_fails_even_with_a_loose_requirement(plate):
    assert interfaces.check(plate, {}, _check())["reason"] == "datum_missing"
    for changed, selector in [
        (_shape(BASE), BORE),
        (plate, {**BORE, "radius": 2.00001}),
        (plate, {**BORE, "side": "outer"}),
        (plate, {**SEAT, "normal": [0, 0, 1]}),
    ]:
        result = interfaces.check(changed, {"seat": selector}, _check(tolerance_mm=100))
        assert (result["status"], result["reason"]) == ("fail", "datum_not_found")


def test_split_plane_and_split_cylinder_never_pick_a_first_match():
    groove = {**BASE, "id": "tool", "origin": [-1, -5, 3], "size": [2, 10, 2]}
    pocket = {**TOOL, "id": "pocket", "origin": [0, 0, 1], "radius": 3, "height": 1}
    cut_again = {**CUT, "id": "out", "left": "plate", "right": "pocket"}
    top = {**SEAT, "point": [3, 0, 4], "normal": [0, 0, 1]}
    for shape, selector, probe in [
        (_shape(BASE, groove, CUT), top, [3, 0, 4]),
        (_shape(BASE, TOOL, CUT, pocket, cut_again), BORE, [2, 0, 0.5]),
    ]:
        query = interfaces.Query(shape, {"seat": selector})
        binding = query.inspect()["seat"]
        assert binding["status"] == "ambiguous"
        first, second = binding["candidates"]
        assert first["bounds_mm"] != second["bounds_mm"]
        assert len(_surfaces.select(shape, selector)) == 2
        verdict = query.check(_check(expected=selector, surface_points=[probe]))
        assert (verdict["status"], verdict["reason"]) == ("unknown", "datum_ambiguous")
        assert "actual" not in verdict


def test_material_points_detect_removed_material_and_axial_limits(plate):
    query = interfaces.Query(plate, {"seat": SEAT, "bore": BORE})
    assert query.check(_check())["status"] == "pass"
    holes = query.check(_check(surface_points=[[3, 2, 0], [0, 0, 0], [6, 0, 0]]))
    assert holes["reason"] == "surface_point_mismatch"
    assert holes["surface_distances_mm"] == pytest.approx([0, 2, 1])
    axial = query.check(_check("bore", BORE, surface_points=[[2, 0, 1], [0, 2, 5]]))
    assert axial["status"] == "fail"
    assert axial["surface_distances_mm"] == pytest.approx([0, 1])


def test_expectation_is_checked_against_the_measured_support(plate):
    almost = {**BORE, "radius": 2 + interfaces.BIND_MM / 2}
    query = interfaces.Query(plate, {"seat": SEAT, "bore": almost})
    assert query.check(_check("bore", almost, tolerance_mm=0))["status"] == "fail"
    assert query.check(_check("bore", BORE, tolerance_mm=0))["status"] == "pass"
    assert query.check(_check("bore", SEAT))["reason"] == "type_mismatch"
    assert query.check(_check("bore", {**BORE, "side": "outer"}))["reason"] == "side_mismatch"
    assert query.check(_check("bore", {**BORE, "radius": 2.1}))["reason"] == "support_mismatch"
    assert query.check(_check(expected={**SEAT, "normal": [0, 0, 1]}))["angle_deg"] == 180
    near = {**SEAT, "normal": [1e-9, 0, -1]}
    # The dot product rounds to one, while the cross product retains this small angle.
    assert query.check(_check(expected=near, tolerance_deg=1e-8))["status"] == "fail"
    assert query.check(_check(expected=near, tolerance_deg=1e-7))["status"] == "pass"


def test_kernel_failure_is_unknown_and_cannot_create_an_empty_success(monkeypatch, plate):
    def broken(face):
        raise RuntimeError("backend failure")

    monkeypatch.setattr(_surfaces, "_support", broken)
    query = interfaces.Query(plate, {"seat": SEAT})
    assert query.inspect()["seat"]["status"] == "unknown"
    result = query.check(_check())
    assert (result["status"], result["error"]["code"]) == ("unknown", "surface_failed")
    with pytest.raises(KernelError):
        query.describe()
