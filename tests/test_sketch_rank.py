"""Rank must follow geometry, independently of sketch placement and dimensions."""

import math

import pytest

from os_mech import ModelError, instantiate
from os_mech.sketch import solve_sketch


def rule(name, kind, *refs, **extra):
    return {"id": name, "kind": kind, "refs": list(refs), **extra}


def gusset(b, c=(0, 10)):
    return {
        "schema": "os-mech/sketch/1",
        "units": "mm",
        "points": {"A": [0, 0], "B": list(b), "C": list(c)},
        "lines": {"arm": ["A", "B"]},
        "profile": ["A", "B", "C"],
        "constraints": [rule("pin", "fixed", "A")],
        "search_branches": False,
    }


def as_project(sketch):
    return {
        "schema": "os-mech/project/1",
        "units": "mm",
        "parameters": {},
        "sketches": {"gusset": sketch},
        "model": {
            "schema": "os-mech/design/1",
            "units": "mm",
            "result": "blank",
            "features": [
                {
                    "id": "blank",
                    "op": "extrude",
                    "profile": {"$profile": "gusset"},
                    "height": 2,
                    "z": 0,
                }
            ],
        },
    }


@pytest.mark.parametrize(
    ("x", "y"),
    [
        (30, 40),
        (40, 30),
        (14, 48),
        (48, 14),
        (50, 0),
        (10, math.sqrt(2400)),
        (20, math.sqrt(2100)),
        (25, math.sqrt(1875)),
        (45, math.sqrt(475)),
    ],
)
def test_endpoint_on_its_own_line_cannot_fix_arm_orientation(x, y):
    sketch = gusset((x, y))
    sketch["constraints"].extend(
        [
            rule("top", "fixed", "C"),
            rule("r", "length", "arm", value=50),
            rule("loc", "point_on_line", "B", "arm"),
            rule("repeat", "distance", "B", "A", value=50),
        ]
    )
    report = solve_sketch(sketch)
    assert report["status"] == "ok" and report["diagnosis"] == "underconstrained"
    assert report["rank"] == 5 and report["dof"] == 1
    assert report["redundant"] == ["loc", "repeat"]
    with pytest.raises(ModelError) as raised:
        instantiate(as_project(sketch))
    assert (raised.value.code, raised.value.path) == ("unresolved_sketch", "sketches.gusset")


def rotatable_triangle(scale, angle, offset):
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    sketch = gusset((3 * scale * c, 3 * scale * s), (-4 * scale * s, 4 * scale * c))
    for point in sketch["points"].values():
        point[0] += offset
        point[1] -= offset
    sketch["lines"].update(rise=["A", "C"], hyp=["B", "C"])
    sketch["constraints"].extend(
        [
            rule("base", "length", "arm", value=3 * scale),
            rule("rise", "length", "rise", value=4 * scale),
            rule("hyp", "length", "hyp", value=5 * scale),
            rule("corner", "perpendicular", "arm", "rise"),
        ]
    )
    return sketch


@pytest.mark.parametrize("scale", [0.01, 0.1, 1, 150, 200, 1e5])
@pytest.mark.parametrize("offset", [0, -500])
def test_rotatable_triangle_and_true_orientation_control_across_scales(scale, offset):
    for angle in (0, 10, 15, 20, 30, 35, 40, 45, 50, 60, 70, 80):
        sketch = rotatable_triangle(scale, angle, offset)
        report = solve_sketch(sketch)
        assert report["solved"] and report["rank"] == 5 and report["dof"] == 1
        assert report["redundant"] == ["corner"]
        sketch["constraints"].append(rule("heading", "angle", "arm", value=angle))
        locked = solve_sketch(sketch)
        assert locked["solved"] and locked["rank"] == 6 and locked["dof"] == 0
        assert locked["constraints"][-1]["rank_added"] == 1


def test_unoriented_triangle_is_rejected_even_without_an_identity_constraint():
    doc = rotatable_triangle(200, 0, 0)
    with pytest.raises(ModelError) as raised:
        instantiate(as_project(doc))
    assert raised.value.code == "unresolved_sketch"


@pytest.mark.parametrize("start", [0, 1e-10, 0.1, 1, 50])
def test_tangent_circle_intersection_has_a_singular_direction_from_different_seeds(start):
    data = gusset((3, start), (6, 0))
    del data["profile"]
    data["constraints"].extend(
        [
            rule("right", "fixed", "C"),
            rule("ab", "distance", "A", "B", value=3),
            rule("bc", "distance", "B", "C", value=3),
        ]
    )
    result = solve_sketch(data)
    assert result["solved"] and result["rank"] == 5 and result["dof"] == 1


def test_close_but_resolvable_circle_intersection_contributes_full_rank():
    height = 1e-4
    data = gusset((3, 0.01), (6, 0))
    data["constraints"].extend(
        [
            rule("right", "fixed", "C"),
            rule("ab", "distance", "A", "B", value=math.hypot(3, height)),
            rule("bc", "distance", "B", "C", value=math.hypot(3, height)),
        ]
    )
    result = solve_sketch(data)
    assert result["solved"] and result["rank"] == 6 and result["dof"] == 0
    assert result["points"]["B"][1] == pytest.approx(height, abs=1e-9)


def test_coordinate_rounding_is_not_reported_as_a_proven_dimension_conflict():
    origin = 1e12
    data = gusset((origin + 0.00017, 0))
    data["points"]["A"] = [origin, 0]
    del data["profile"]
    data["constraints"].extend(
        [rule("end", "fixed", "B"), rule("gap", "distance_x", "A", "B", value=0.00017)]
    )
    report = solve_sketch(data)
    assert report["status"] == "unknown" and report["diagnosis"] == "coordinate_precision"
    assert not report["solved"] and report["conflicts"] == []
    # Moving close to the origin makes the very same mismatch measurable.
    data["points"]["A"][0] = 0
    data["points"]["B"][0] -= origin
    assert solve_sketch(data)["diagnosis"] == "conflict"
