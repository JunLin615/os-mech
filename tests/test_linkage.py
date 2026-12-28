"""Independent circle-intersection, joint coupling and face binding checks."""

import json
import math
from copy import deepcopy

import pytest

from os_mech import Assembly, Frame, ModelError
from os_mech.linkage import solve_linkage, trace_linkage


def box(length=2):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": [{"op": "box", "id": "body", "origin": [0, -1, 0], "size": [length, 2, 1]}],
        "result": "body",
    }


def revolute(name, value, pivot=0, parent=None, part="bar"):
    origin = [pivot, 0, 0]
    return {
        "id": name,
        "part": part,
        **({"parent": parent} if parent else {}),
        "frame": Frame(origin=origin).to_dict(),
        "joint": {
            "type": "revolute",
            "axis": [0, 0, 1],
            "pivot": origin,
            "value": value,
            "limits": [-180, 180],
        },
    }


def slide(name="slide", value=2):
    return {
        "id": name,
        "part": "bar",
        "joint": {"type": "prismatic", "axis": [1, 0, 0], "value": value, "limits": [0, 10]},
    }


def rule(kind, *refs, **extra):
    return {"kind": kind, "refs": list(refs), **extra}


def linkage(instances, rules, parts=None, **extra):
    return {
        "schema": "os-mech/linkage/1",
        "units": "mm",
        "assembly": {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"bar": box()} if parts is None else parts,
            "instances": instances,
        },
        "constraints": [{"id": f"c{i}", **item} for i, item in enumerate(rules)],
        **extra,
    }


def four_bar(*, coupler=50, rocker=40, **extra):
    return linkage(
        [
            {"id": "base", "part": "ground"},
            revolute("crank", 30, part="input"),
            revolute("coupler", 10, 20, "crank", part="link"),
            revolute("rocker", 90, 60, part="output"),
        ],
        [
            rule(
                "coincident",
                {"instance": "coupler", "point": [coupler, 0, 0]},
                {"instance": "rocker", "point": [rocker, 0, 0]},
                id="pin",
            )
        ],
        parts={"input": box(20), "link": box(coupler), "output": box(rocker), "ground": box(60)},
        parameters={"angle": 30},
        drivers={"crank": "$angle"},
        **extra,
    )


def intersection(angle, sign=1, coupler=50, rocker=40):
    """Circle intersection from B to the grounded pin D, independent of the solver."""
    theta = math.radians(angle)
    bx, by = 20 * math.cos(theta), 20 * math.sin(theta)
    dx, dy = 60 - bx, -by
    span = math.hypot(dx, dy)
    along = (coupler**2 - rocker**2 + span**2) / (2 * span)
    height = sign * math.sqrt(coupler**2 - along**2)
    return (bx + (along * dx - height * dy) / span, by + (along * dy + height * dx) / span, 0)


def test_driven_four_bar_has_two_isolated_assemblies_and_one_released_dof():
    document = four_bar(seeds=[{"coupler": -90, "rocker": -120}])
    source = deepcopy(document)
    result = solve_linkage(document)
    assert document == source and result["status"] == "ok" and result["solved"]
    assert result["rank"] == 2 and result["dof"] == 0 and result["equations"] == 3
    assert result["structural_dof"] == 3 and result["mobility"] == 1
    assert result["closure_rank"] == 2 and result["dependent_equations"] == 1
    assert result["ambiguous"] and len(result["solutions"]) == 2
    assert result["constraints"][0]["id"] == "pin"
    assert result["constraints"][0]["residual"] == pytest.approx([0, 0, 0], abs=1e-9)
    scene = Assembly(document["assembly"])
    for solution, sign in zip(result["solutions"], (1, -1), strict=True):
        assert solution["positions"]["crank"] == 30
        frames = scene.frames(solution["positions"])
        expected = intersection(30, sign)
        assert frames["coupler"].point((50, 0, 0)) == pytest.approx(expected, abs=1e-8)
        assert frames["rocker"].point((40, 0, 0)) == pytest.approx(expected, abs=1e-8)
        evaluated = scene.report(positions=solution["positions"])
        assert solution["pose_id"] == evaluated["pose_id"]
        assert result["assembly_id"] == evaluated["assembly_id"]
        assert solution["frames"]["coupler"] == frames["coupler"].to_dict()
    assert json.loads(json.dumps(result, allow_nan=False)) == result


def test_four_bar_with_no_drive_reports_continuous_mobility():
    doc = four_bar()
    del doc["drivers"]
    report = solve_linkage(doc)
    assert report["solved"] and report["diagnosis"] == "underconstrained"
    assert report["mobility"] == report["dof"] == 1
    assert set(report["movable"]) == {"coupler", "crank", "rocker"}


@pytest.mark.parametrize("limit", [180, 180.000002, 200])
def test_dead_centre_reports_local_rank_loss(limit):
    doc = four_bar(coupler=20, rocker=20, search_branches=False)
    _, _, link, output = doc["assembly"]["instances"]
    link["joint"]["value"] = 0
    output["joint"].update(value=180, limits=[-200, limit])
    report = solve_linkage(doc, overrides={"angle": 0})
    assert report["solved"] and report["rank"] == 1
    assert report["dof"] == 1 and report["mobility"] == 2


def test_four_bar_trace_closes_at_each_sample_and_leaves_intervals_unchecked():
    angles = [20, 30, 40, 50, 60, 90, 110]
    trace = trace_linkage(four_bar(search_branches=False), [{"angle": value} for value in angles])
    assert trace["completed"] == trace["requested"] == len(angles)
    assert trace["status"] == "ok" and trace["restarts"] == []
    assert trace["coverage"] == "samples" and not trace["continuous_path_checked"]
    for sample, angle in zip(trace["samples"], angles, strict=True):
        assert sample["drivers"] == {"crank": angle}
        joint = Frame.from_dict(sample["frames"]["coupler"]).point((50, 0, 0))
        assert joint == pytest.approx(intersection(angle), abs=1e-8)


def test_unreachable_closure_stops_a_trace_and_omits_unsafe_positions():
    document = four_bar(coupler=20, rocker=30, search_branches=False)
    trace = trace_linkage(document, [{"angle": 0}, {"angle": 90}, {"angle": 0}])
    assert trace["completed"] == 1 and trace["requested"] == 3
    assert len(trace["samples"]) == 2 and trace["status"] in ("fail", "unknown")
    failure = trace["samples"][1]
    assert not failure["solved"] and failure["max_residual"] > 1
    assert "positions" not in failure and failure["solutions"] == []


def test_screw_ratio_uses_degrees_and_millimetres_and_respects_joint_limits():
    doc = linkage(
        [revolute("drive", 0), slide()],
        [rule("ratio", "drive", "slide", ratio="$travel_per_degree", offset=1)],
        drivers={"drive": "$rotation"},
        parameters={
            "rotation": 90,
            "pitch": 8,
            "travel_per_degree": {"op": "div", "args": ["$pitch", 360]},
        },
    )
    report = solve_linkage(doc, overrides={"rotation": 180})
    assert report["solved"] and report["positions"] == pytest.approx({"drive": 180, "slide": 5})
    assert report["mobility"] == 1 and report["constraints"][0]["units"] == ["mm"]
    blocked = solve_linkage(doc, overrides={"pitch": 48})
    assert blocked["status"] == "fail" and blocked["active_bounds"] == {"slide": "upper"}
    assert blocked["conflicts"] == ["c0"] and blocked["estimate"] == {"slide": 10}


def test_algebraic_linear_coupling_and_fully_prescribed_pose():
    doc = linkage(
        [slide("a"), slide("b"), slide("mean")],
        [rule("linear", "a", "b", "mean", weights=[1, 1, -2], value=0)],
        drivers={"a": 2, "b": 8},
    )
    result = solve_linkage(doc)
    assert result["positions"]["mean"] == pytest.approx(5)
    assert result["dof"] == 0 and result["mobility"] == 2
    doc["drivers"]["mean"] = 5
    result = solve_linkage(doc)
    assert result["solved"] and result["rank"] == 0 and result["closure_rank"] == 1
    doc["drivers"]["mean"] = 4
    assert solve_linkage(doc)["status"] == "fail"


@pytest.mark.parametrize(
    ("kind", "target", "extra", "expected"),
    [
        ("coincident", {"point": [6, 0, 0]}, {}, 6),
        ("distance", {"point": [5, 0, 0]}, {"value": 0}, 5),
        ("distance", {"point": [8, 0, 0]}, {"value": 1}, 7),
        ("point_on_line", {"point": [4, 0, 2], "axis": [0, 0, 1]}, {}, 4),
        ("point_on_plane", {"point": [3, 4, 0], "normal": [1, 0, 0]}, {"value": 2}, 5),
    ],
)
def test_geometric_slider_closure(kind, target, extra, expected):
    ref = {"instance": "slide", "point": [0, 0, 0]}
    report = solve_linkage(
        linkage([slide()], [rule(kind, ref, target, **extra)], search_branches=False)
    )
    assert report["solved"] and report["positions"]["slide"] == pytest.approx(expected)


@pytest.mark.parametrize(
    ("kind", "value", "start", "expected"),
    [
        ("angle", 45, 15, 45),
        ("angle", 180, 150, 180),
        ("angle", 0, 15, 0),
        ("parallel", None, 20, 0),
        ("perpendicular", None, 25, 90),
    ],
)
def test_direction_closure_in_degrees(kind, value, start, expected):
    axis = {"instance": "bar", "axis": [1, 0, 0]}
    extra = {"value": value} if value is not None else {}
    item = rule(kind, axis, {"axis": [1, 0, 0]}, **extra)
    report = solve_linkage(linkage([revolute("bar", start)], [item], search_branches=False))
    assert report["solved"] and report["positions"]["bar"] == pytest.approx(expected, abs=1e-9)
    assert report["rank"] == 1 and report["mobility"] == 0


def test_named_physical_supports_bind_to_measured_faces():
    block = {
        **box(),
        "datums": {"nose": {"type": "plane", "point": [2, 0, 0], "normal": [1, 0, 0]}},
    }
    plane = {"point": [7, 10, 0], "normal": [-1, 0, 0]}
    ref = {"instance": "slide", "datum": "nose"}
    doc = linkage([slide()], [rule("coplanar", ref, plane)], parts={"bar": block})
    report = solve_linkage(doc)
    assert report["solved"] and report["positions"]["slide"] == pytest.approx(5)
    assert report["constraints"][0]["refs"][0]["normal"] == [1, 0, 0]

    cylinder = {
        **box(),
        "features": [
            {"op": "cylinder", "id": "body", "origin": [0, 0, 0], "radius": 2, "height": 5}
        ],
        "datums": {
            "boss": {
                "type": "cylinder",
                "axis": [0, 0, 1],
                "point": [0, 0, 0],
                "side": "outer",
                "radius": 2,
            }
        },
    }
    ref = {"instance": "slide", "datum": "boss"}
    axis = {"point": [8, 0, 4], "axis": [0, 0, -1]}
    doc = linkage([slide()], [rule("coaxial", ref, axis)], parts={"bar": cylinder})
    assert solve_linkage(doc)["positions"]["slide"] == pytest.approx(8)
    cylinder["datums"]["boss"]["radius"] = 3
    with pytest.raises(ModelError) as raised:
        solve_linkage(doc)
    assert (
        raised.value.code == "unresolved_datum"
        and raised.value.path == "constraints[0].refs[0].datum"
    )


def test_unrepresentable_offset_is_inconclusive():
    instance = {**slide(), "frame": Frame(origin=(1e18, 0, 0)).to_dict()}
    item = rule("coincident", {"instance": "slide", "point": [0, 0, 0]}, {"point": [1e18, 0, 0]})
    report = solve_linkage(linkage([instance], [item]))
    assert report["status"] == "unknown" and report["diagnosis"] == "placement_precision"
    assert report["rank"] is report["mobility"] is None and report["solutions"] == []


@pytest.mark.parametrize(
    ("fields", "code", "path"),
    [
        ({"assembly": {}}, "missing_field", "assembly.schema"),
        ({"drivers": {"unknown": 20}}, "unknown_joint", "drivers.unknown"),
        ({"drivers": {"crank": 181}}, "joint_limit", "drivers.crank"),
        ({"drivers": {"crank": "$bad"}}, "unknown_parameter", "drivers.crank"),
        ({"seeds": [{"rocker": -200}]}, "joint_limit", "seeds[0].rocker"),
        ({"seeds": [{"crank": 20}]}, "driven_joint", "seeds[0].crank"),
        ({"seeds": [{"unknown": 20}]}, "unknown_joint", "seeds[0].unknown"),
        (
            {"constraints": [rule("custom", {}, {}, id="x")]},
            "unsupported_constraint",
            "constraints[0].kind",
        ),
        ({"constraints": [rule("coincident", {}, id="x")]}, "invalid_arity", "constraints[0].refs"),
        (
            {"constraints": [rule("ratio", "unknown", "crank", id="x", ratio=2)]},
            "unknown_joint",
            "constraints[0].refs[0]",
        ),
        (
            {"constraints": [rule("ratio", "crank", "crank", id="x", ratio=2)]},
            "duplicate_id",
            "constraints[0].refs[1]",
        ),
        (
            {"constraints": [rule("linear", "crank", id="x", weights=[0], value=0)]},
            "invalid_number",
            "constraints[0].weights",
        ),
        (
            {"constraints": [rule("parallel", {"axis": [2, 0, 0]}, {}, id="x")]},
            "invalid_axis",
            "constraints[0].refs[0].axis",
        ),
        (
            {"constraints": [rule("coincident", {"instance": "bad"}, {}, id="x")]},
            "unknown_instance",
            "constraints[0].refs[0].instance",
        ),
        (
            {"constraints": [rule("parallel", {"instance": "base", "datum": "bad"}, {}, id="x")]},
            "unknown_datum",
            "constraints[0].refs[0].datum",
        ),
        (
            {
                "constraints": [
                    rule("distance", {"point": [0, 1, 2]}, {"point": [0, 1, 2]}, value=-1, id="x")
                ]
            },
            "invalid_number",
            "constraints[0].value",
        ),
    ],
)
def test_invalid_joint_specs(fields, code, path):
    with pytest.raises(ModelError) as raised:
        solve_linkage({**four_bar(), **fields})
    assert (raised.value.code, raised.value.path) == (code, path)


def test_linear_coupling_rejects_mixed_units():
    item = rule("linear", "rotation", "slide", weights=[1, 1], value=0)
    with pytest.raises(ModelError) as raised:
        solve_linkage(linkage([revolute("rotation", 20), slide()], [item]))
    assert raised.value.code == "mixed_units"


def test_trace_invalid_sample_reports_its_index():
    with pytest.raises(ModelError) as raised:
        trace_linkage(four_bar(search_branches=False), [{"angle": 45}, {"bad": 5}])
    assert raised.value.path == "samples[1].bad"


@pytest.mark.parametrize("radius", [0.01, 1, 50, 5e5])
def test_a_constant_pivot_radius_never_constrains_a_rotor(radius):
    pin = revolute("arm", 0)
    source = linkage(
        [pin],
        [
            rule(
                "distance",
                {"point": [0, 0, 0]},
                {"instance": "arm", "point": [radius, 0, 0]},
                id="radius",
                value=radius,
            )
        ],
    )
    for angle in (
        0,
        1,
        5,
        10,
        15,
        20,
        23,
        25,
        30,
        35,
        40,
        45,
        50,
        60,
        70,
        76,
        80,
        90,
        120,
        155,
        180,
    ):
        pin["joint"]["value"] = angle
        report = solve_linkage(source)
        assert report["solved"] and report["diagnosis"] == "underconstrained"
        assert report["rank"] == report["closure_rank"] == 0
        assert report["dof"] == report["mobility"] == 1
        assert report["movable"] == ["arm"] and report["redundant"] == ["radius"]
        assert not report["ambiguous"] and len(report["solutions"]) == 1


def test_a_world_pivot_and_tilted_axis_retain_rotation_but_a_second_anchor_stops_it():
    origin = (1e6, -500, 1000)
    base = Frame.axis_angle([1, -2, 3], 47, origin=origin)
    pin = revolute("arm", 45, parent="base")
    pin["joint"]["axis"] = [1 / 3, 2 / 3, -2 / 3]
    tip = {"instance": "arm", "point": [50, 0, 0]}
    source = linkage(
        [{"id": "base", "part": "bar", "frame": base.to_dict()}, pin],
        [rule("distance", {"point": origin}, tip, value=50)],
        search_branches=False,
    )
    report = solve_linkage(source)
    assert report["solved"] and report["rank"] == 0 and report["mobility"] == 1
    target = Assembly(source["assembly"]).frames()["arm"].point((50, 0, 0))
    source["constraints"].append(rule("coincident", tip, {"point": target}, id="stop"))
    locked = solve_linkage(source)
    assert locked["solved"] and locked["rank"] == 1 and locked["mobility"] == 0


def mounted(doc, tilt, offset):
    base, crank, _, rocker = doc["assembly"]["instances"]
    base["frame"] = Frame.axis_angle(
        (1, 2, 3), tilt, origin=(2 * offset, offset, -offset)
    ).to_dict()
    crank["parent"] = rocker["parent"] = "base"
    return doc


@pytest.mark.parametrize("driven", [True, False])
@pytest.mark.parametrize("tilt, offset", [(0, 0), (30, 500), (30, -500), (79, 1000), (47, 1e6)])
def test_four_bar_rank_is_invariant_under_a_rigid_mount(tilt, offset, driven):
    doc = mounted(four_bar(search_branches=False), tilt, offset)
    if not driven:
        del doc["drivers"]
    result = solve_linkage(doc)
    assert result["solved"] and result["closure_rank"] == result["rank"] == 2
    assert result["mobility"] == 1 and result["dof"] == (0 if driven else 1)
    frames = Assembly(doc["assembly"]).frames(result["positions"])
    assert math.dist(frames["coupler"].point((50, 0, 0)), frames["rocker"].point((40, 0, 0))) < 1e-7


@pytest.mark.parametrize("tilt, offset", [(0, 0), (79, 1000), (33, 1e6)])
def test_four_bar_at_full_extension_from_an_off_axis_start(tilt, offset):
    doc = mounted(four_bar(coupler=20, rocker=20, search_branches=False), tilt, offset)
    result = solve_linkage(doc, overrides={"angle": 0})
    assert result["solved"] and result["closure_rank"] == result["rank"] == 1
    assert result["mobility"] == 2 and result["dof"] == 1


def test_closing_a_loop_does_not_constrain_motion_of_its_common_mount():
    doc = mounted(four_bar(search_branches=False), 34, 300)
    base = doc["assembly"]["instances"][0]
    base["joint"] = revolute("mount", 45)["joint"]
    result = solve_linkage(doc)
    assert result["solved"] and result["rank"] == 2
    assert result["movable"] == ["base"] and result["positions"]["base"] == 45
    assert result["structural_dof"] == 4 and result["mobility"] == 2


@pytest.mark.parametrize("gain", [1e-20, 1e-12, 1, 1e8])
def test_unopposed_physical_gain_is_preserved_before_row_scaling(gain):
    doc = linkage([slide(value=5)], [rule("linear", "slide", weights=[gain], value=3 * gain)])
    report = solve_linkage(doc)
    assert report["solved"] and report["rank"] == 1
    assert report["positions"]["slide"] == pytest.approx(3, abs=1e-10)


def test_a_weakly_independent_affine_control_is_not_a_repeated_dimension():
    doc = linkage(
        [slide("a", value=2), slide("b", value=3)],
        [
            rule("linear", "a", "b", weights=[1, 1], value=5),
            rule("linear", "a", "b", weights=[1, 1 + 1e-9], value=5 + 3e-9),
        ],
    )
    result = solve_linkage(doc)
    assert result["solved"] and result["rank"] == 2 and result["dof"] == 0
