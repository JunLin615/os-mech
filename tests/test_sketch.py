"""Sketch dimensions, geometry, diagnostics and handoff to native CAD features."""

import json
import math
from copy import deepcopy

import pytest

from os_mech import ModelError, build
from os_mech.sketch import solve_sketch


def rule(kind, *refs, **extra):
    return {"kind": kind, "refs": list(refs), **extra}


def sketch(points, rules, **extra):
    return {
        "schema": "os-mech/sketch/1",
        "units": "mm",
        "points": points,
        "constraints": [{"id": f"c{i}", **item} for i, item in enumerate(rules)],
        **extra,
    }


def volume(profile, height):
    return build(
        {
            "schema": "os-mech/design/1",
            "units": "mm",
            "features": [
                {"id": "part", "op": "extrude", "profile": profile, "z": 0, "height": height}
            ],
            "result": "part",
        }
    ).volume_mm3


def rectangle():
    return sketch(
        {"A": [0, 0], "B": [10, 1], "C": [11, 6], "D": [0, 5]},
        [
            rule("fixed", "A"),
            rule("horizontal", "AB"),
            rule("vertical", "B", "C"),
            rule("horizontal", "C", "D"),
            rule("vertical", "DA"),
            rule("distance_x", "A", "B", value="$width"),
            rule("distance_y", "A", "D", value="$height"),
        ],
        parameters={"width": 12, "height": {"op": "div", "args": ["$width", 2]}},
        lines={"AB": ["A", "B"], "DA": ["D", "A"]},
        profile=["A", "B", "C", "D"],
    )


def test_solved_rectangle_drives_an_extrusion_and_recomputes_dimensions():
    document = rectangle()
    original = deepcopy(document)
    for width in (12, 24, 2.5):
        report = solve_sketch(document, overrides={"width": width})
        assert report["schema"] == "os-mech/sketch-report/1"
        assert report["status"] == "ok" and report["solved"]
        assert report["diagnosis"] == "fully_constrained"
        assert report["rank"] == report["equations"] == 8
        assert report["dof"] == 0 and report["movable"] == []
        assert not report["overconstrained"] and not report["ambiguous"]
        assert report["lines"] == document["lines"]
        assert report["points"]["C"] == pytest.approx([width, width / 2])
        assert report["profile"][2] == report["points"]["C"]
        assert volume(report["profile"], 3) == pytest.approx(1.5 * width**2)
        assert json.loads(json.dumps(report, allow_nan=False)) == report
        report["points"]["A"][0] = 123
        report["constraints"][0]["refs"].append("extra")
        report["profile"][0][0] = 234
        assert report["solutions"][0]["points"]["A"][0] == pytest.approx(0)
    assert document == original


def triangle(y=5, **extra):
    return sketch(
        {"A": [0, 0], "B": [6, 0], "T": [3, y]},
        [
            rule("fixed", "A"),
            rule("fixed", "B"),
            rule("distance", "A", "T", value=5),
            rule("distance", "B", "T", value=5),
        ],
        profile=["A", "B", "T"],
        **extra,
    )


def test_mirrored_isolated_roots_are_distinct_from_structural_mobility():
    report = solve_sketch(triangle())
    assert report["rank"] == 6 and report["dof"] == 0 and report["ambiguous"]
    assert [s["points"]["T"][1] for s in report["solutions"]] == pytest.approx([4, -4])
    assert report["points"]["T"] == pytest.approx([3, 4])
    local = solve_sketch(triangle(search_branches=False))
    assert not local["ambiguous"] and len(local["attempts"]) == 1
    explicit = solve_sketch(triangle(search_branches=False, seeds=[{"points": {"T": [3, -6]}}]))
    assert explicit["ambiguous"] and explicit["solutions"][1]["seed"] == 1


def test_collinear_start_can_escape_the_stationary_distance_equations():
    report = solve_sketch(triangle(0))
    assert report["attempts"][0]["reason"] == "stationary"
    assert report["solved"] and report["selected_seed"] != 0
    assert abs(report["points"]["T"][1]) == pytest.approx(4)
    assert report["ambiguous"]


def test_unconstrained_coincidence_and_zero_distance_have_correct_rank():
    points = {"A": [0, 0], "B": [4, 3], "C": [1, 2]}
    free = solve_sketch(sketch(points, []))
    assert free["dof"] == 6 and free["points"] == points
    report = solve_sketch(
        sketch(
            points,
            [rule("coincident", "A", "B"), rule("distance", "B", "C", value=0)],
        )
    )
    assert report["solved"] and report["diagnosis"] == "underconstrained"
    assert report["rank"] == 4 and report["dof"] == 2
    assert set(report["movable"]) == {"A.x", "A.y", "B.x", "B.y", "C.x", "C.y"}
    assert report["points"]["A"] == pytest.approx(report["points"]["C"])


def test_redundant_and_conflicting_dimensions_are_not_silently_accepted():
    duplicate = rule("x", "P", id="duplicate", value=4)
    doc = sketch({"P": [1, 1]}, [rule("fixed", "P", value=[4, 2]), duplicate])
    report = solve_sketch(doc)
    assert report["status"] == "ok" and report["diagnosis"] == "redundant"
    assert report["redundant"] == ["duplicate"] and report["conflicts"] == []
    assert report["constraints"][1]["rank_added"] == 0
    assert report["constraints"][1]["refs"] == ["P"]
    doc["constraints"][1]["value"] = 7
    failed = solve_sketch(doc)
    assert failed["status"] == "fail" and not failed["solved"]
    assert failed["diagnosis"] == "conflict" and failed["overconstrained"]
    assert failed["conflicts"] == ["c0", "duplicate"]
    assert failed["constraints"][1]["residual"] == pytest.approx([-1.5])
    assert "points" not in failed and failed["solutions"] == []


def test_oriented_rectangle_with_parallel_perpendicular_and_equal_lines():
    doc = sketch(
        {"A": [0, 0], "B": [8, 4], "C": [6, 9], "D": [-1, 5]},
        [
            rule("fixed", "A"),
            rule("length", "AB", value=10),
            rule("angle", "AB", value=30),
            rule("perpendicular", "AB", "BC"),
            rule("length", "BC", value=5),
            rule("parallel", "AB", "CD"),
            rule("equal", "AB", "CD"),
        ],
        lines={"AB": ["A", "B"], "BC": ["B", "C"], "CD": ["C", "D"]},
        profile=["A", "B", "C", "D"],
        search_branches=False,
    )
    result = solve_sketch(doc)
    assert result["solved"] and result["dof"] == 0
    assert result["points"]["B"] == pytest.approx([5 * math.sqrt(3), 5])
    assert result["points"]["D"] == pytest.approx([-2.5, 2.5 * math.sqrt(3)])
    assert result["constraints"][2]["units"] == ["deg"]
    assert volume(result["profile"], 2) == pytest.approx(100)


def test_oriented_line_angle_wraps_at_180_degrees():
    result = solve_sketch(
        sketch(
            {"A": [0, 0], "B": [1, 0], "C": [-1, -0.02]},
            [
                rule("fixed", "A"),
                rule("fixed", "B"),
                rule("angle", "axis", "arm", value=179),
                rule("length", "arm", value=2),
            ],
            lines={"axis": ["A", "B"], "arm": ["A", "C"]},
            search_branches=False,
        )
    )
    assert result["solved"]
    assert result["points"]["C"][1] == pytest.approx(2 * math.sin(math.radians(179)))


def test_symmetry_midpoint_signed_offsets_and_collinearity():
    report = solve_sketch(
        sketch(
            {
                "A": [2, 0],
                "B": [2, 4],
                "P": [1, 3],
                "Q": [3, 2],
                "M": [1, 1],
                "S": [1, 6],
                "R": [2, 7],
                "T": [8, 7],
            },
            [
                rule("fixed", "A"),
                rule("fixed", "B"),
                rule("y", "P", value=3),
                rule("distance_to_line", "P", "axis", value=2),
                rule("symmetric", "P", "Q", "axis"),
                rule("midpoint", "M", "axis"),
                rule("y", "S", value=6),
                rule("y", "R", value=7),
                rule("collinear", "axis", "other"),
                rule("point_on_line", "S", "axis"),
                rule("distance", "T", "axis", value=5),
                rule("y", "T", value=7),
            ],
            lines={"axis": ["A", "B"], "other": ["S", "R"]},
            search_branches=False,
        )
    )
    assert report["solved"] and report["redundant"] == ["c9"]
    assert report["points"]["Q"] == pytest.approx([4, 3])
    assert report["points"]["M"] == pytest.approx([2, 2])
    assert report["points"]["T"] == pytest.approx([7, 7])
    assert report["points"]["R"] == pytest.approx([2, 7])


def test_circle_line_tangency_concentricity_external_tangency_and_equal_radii():
    result = solve_sketch(
        sketch(
            {"A": [0, 0], "B": [10, 0], "P": [4, 1], "Q": [5, 2], "R": [9, 2]},
            [
                rule("fixed", "A"),
                rule("fixed", "B"),
                rule("x", "P", value=4),
                rule("radius", "c", value=2),
                rule("tangent", "base", "c", side="left"),
                rule("concentric", "c", "outer"),
                rule("diameter", "outer", value=8),
                rule("equal", "c", "e"),
                rule("y", "R", value=2),
                rule("tangent", "c", "e"),
            ],
            lines={"base": ["A", "B"]},
            circles={
                "c": {"center": "P", "radius": 1},
                "outer": {"center": "Q", "radius": 3},
                "e": {"center": "R", "radius": 2},
            },
            search_branches=False,
            profile={"circle": "outer"},
        )
    )
    assert result["solved"] and result["dof"] == 0
    assert result["points"]["Q"] == pytest.approx([4, 2])
    assert result["points"]["R"] == pytest.approx([8, 2])
    assert result["circles"]["outer"]["radius"] == pytest.approx(4)
    assert volume(result["profile"], 2) == pytest.approx(32 * math.pi)


def test_internal_tangency_and_ambiguous_circle_line_side():
    result = solve_sketch(
        sketch(
            {"A": [0, 0], "B": [10, 0], "P": [1, 1], "Q": [4, 1]},
            [
                rule("fixed", "A"),
                rule("fixed", "B"),
                rule("x", "P", value=1),
                rule("horizontal", "P", "Q"),
                rule("tangent", "inner", "base"),
                rule("radius", "inner", value=1),
                rule("radius", "outer", value=4),
                rule("tangent", "inner", "outer", mode="internal"),
            ],
            lines={"base": ["A", "B"]},
            circles={
                "inner": {"center": "P", "radius": 0.8},
                "outer": {"center": "Q", "radius": 3},
            },
            seeds=[{"points": {"Q": [4, -1], "P": [1, -1]}, "radii": {"outer": 4}}],
            search_branches=False,
        )
    )
    assert result["ambiguous"]
    assert result["points"]["Q"] == pytest.approx([4, 1])
    assert result["solutions"][1]["points"]["Q"] == pytest.approx([4, -1])


def test_three_point_arc_and_line_are_consumable_without_tessellation():
    result = solve_sketch(
        sketch(
            {"O": [0, 0], "A": [-2, 0], "B": [2, 0], "T": [0, 1]},
            [
                rule("fixed", "O"),
                rule("fixed", "A"),
                rule("fixed", "B"),
                rule("radius", "arc", value=2),
                rule("point_on_circle", "T", "arc"),
                rule("x", "T", value=0),
            ],
            circles={"arc": {"center": "O", "radius": 2}},
            profile={
                "start": "A",
                "segments": [{"arc": {"through": "T", "to": "B"}}, {"line": "A"}],
            },
            search_branches=False,
        )
    )
    assert result["solved"]
    assert result["profile"]["segments"][0]["arc"]["through"] == pytest.approx([0, 2])
    assert volume(result["profile"], 3) == pytest.approx(6 * math.pi)


def test_invalid_numerical_geometry_does_not_leak_as_a_solved_profile():
    crossing = solve_sketch(
        sketch({"A": [0, 0], "B": [4, 4], "C": [0, 3], "D": [3, 0]}, [], profile=list("ABCD"))
    )
    assert crossing["status"] == "unknown"
    assert crossing["error"]["code"] == "invalid_profile" and "profile" not in crossing
    collapsed = solve_sketch(sketch({"A": [0, 0], "B": [0, 0]}, [], lines={"L": ["A", "B"]}))
    assert collapsed["status"] == "unknown" and collapsed["diagnosis"] == "degenerate_line"
    coincident = solve_sketch(
        sketch(
            {"A": [0, 0]},
            [rule("tangent", "c", "d", mode="internal")],
            circles={"c": {"center": "A", "radius": 2}, "d": {"center": "A", "radius": 2}},
        )
    )
    assert coincident["diagnosis"] == "degenerate_tangency" and not coincident["solved"]


def test_bad_or_incomplete_constraint_solve_is_inconclusive():
    report = solve_sketch(triangle(20, max_iterations=1, search_branches=False))
    assert report["status"] == "unknown" and report["diagnosis"] == "iteration_limit"
    assert report["conflicts"] == [] and "profile" not in report


@pytest.mark.parametrize(
    ("fields", "code", "path"),
    [
        ({"points": {}}, "invalid_type", "points"),
        ({"points": {"P": [0, True]}}, "invalid_number", "points.P[1]"),
        ({"lines": {"A": ["A", "B"]}}, "duplicate_id", "lines.A"),
        ({"lines": {"L": ["A", "A"]}}, "degenerate_line", "lines.L"),
        ({"lines": {"L": ["A", "Z"]}}, "unknown_point", "lines.L[1]"),
        ({"circles": {"c": {"center": "P", "radius": 1}}}, "unknown_point", "circles.c.center"),
        ({"circles": {"c": {"center": "A", "radius": 0}}}, "invalid_number", "circles.c.radius"),
        ({"seeds": [{"points": {"Z": [1, 0]}}]}, "unknown_point", "seeds[0].points.Z"),
        ({"seeds": [{"radii": {"Z": 3}}]}, "unknown_circle", "seeds[0].radii.Z"),
        ({"seeds": [{}] * 33}, "solver_limit", "seeds"),
        ({"profile": ["A", "B", "A"]}, "invalid_profile", "profile"),
        ({"profile": {"circle": "X"}}, "unknown_circle", "profile.circle"),
        (
            {"profile": {"start": "A", "segments": [{"line": "Q"}]}},
            "unknown_point",
            "profile.segments[0].line",
        ),
        ({"max_iterations": True}, "invalid_number", "max_iterations"),
        ({"tolerance": 0}, "invalid_number", "tolerance"),
        ({"search_branches": 1}, "invalid_type", "search_branches"),
        ({"unknown": True}, "unknown_field", "unknown"),
    ],
)
def test_invalid_entities_and_options(fields, code, path):
    with pytest.raises(ModelError) as raised:
        solve_sketch({**rectangle(), **fields})
    assert (raised.value.code, raised.value.path) == (code, path)


@pytest.mark.parametrize(
    ("item", "code", "path"),
    [
        (rule("fixed", "A", id="c0"), "duplicate_id", "id"),
        (rule("injected", "A"), "unsupported_constraint", "kind"),
        (rule("fixed", "X"), "unknown_entity", "refs[0]"),
        (rule("length", "A", value=5), "invalid_reference", "refs[0]"),
        (rule("parallel", "L", "A"), "invalid_reference", "refs[1]"),
        (rule("equal", "L"), "invalid_arity", "refs"),
        (rule("x", "A"), "missing_field", "value"),
        (rule("vertical", "L", value=3), "unknown_field", "value"),
        (rule("distance", "A", "B", value=-5), "invalid_number", "value"),
        (rule("distance_x", "A", "B", value="$bad"), "unknown_parameter", "value"),
        (rule("tangent", "L", "c", side="away"), "invalid_side", "side"),
        (rule("tangent", "c", "c", mode="left"), "invalid_mode", "mode"),
    ],
)
def test_invalid_constraints(item, code, path):
    doc = sketch(
        {"A": [0, 0], "B": [1, 0]},
        [rule("fixed", "A"), item],
        lines={"L": ["A", "B"]},
        circles={"c": {"center": "A", "radius": 1}},
    )
    with pytest.raises(ModelError) as raised:
        solve_sketch(doc)
    assert (raised.value.code, raised.value.path) == (code, f"constraints[1].{path}")
