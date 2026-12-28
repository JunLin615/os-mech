"""Strict, idempotent feature resolution and backend-free geometry queries."""

import json
import math
import subprocess
import sys
from copy import deepcopy

import pytest

from os_mech import advanced, model

CURVE = {"degree": 2, "poles": [[1, 0], [1, 1], [0, 1]], "weights": [1, math.sqrt(0.5), 1]}
SURFACE = {"u_degree": 1, "v_degree": 1, "poles": [[[0, 0, 0], [0, 2, 0]], [[4, 0, 0], [4, 2, 2]]]}
PLANE = {"type": "plane", "point": [0, 0, 0], "normal": [0, 0, 1]}
RAILS = [{"degree": 1, "poles": [[x, y, 0], [x, y, 8]]} for x, y in ((0, 0), (0, 3), (4, 0))]
FEATURES = {
    "spline_extrude": {"curves": [CURVE], "z": "$z", "height": 2},
    "spline_sweep": {"path": RAILS[0], "radius": 1},
    "surface_thicken": {"surface": SURFACE, "thickness": 1, "trim": [[0, 0], [1, 0], [1, 0.7]]},
    "sew": {"patches": [{"surface": SURFACE}, {"polygon": [[0, 0, 0], [1, 0, 0], [0, 1, 0]]}]},
    "guided_loft": {"rails": RAILS},
    "helix": {"radius": 8, "wire_radius": 0.8, "pitch": "$pitch", "turns": 1.5},
    "thread": {
        "pitch": "$pitch",
        "turns": 1.5,
        "hand": "left",
        "profile": [[4, -0.4], [5, 0], [4, 0.4]],
    },
    "draft": {
        "source": "box",
        "faces": [{**PLANE, "normal": [1, 0, 0]}],
        "neutral": PLANE,
        "angle_deg": 3,
    },
    "offset": {"source": "box", "distance": -1},
    "deform": {
        "source": "box",
        "face": PLANE,
        "center": [1, 2, "$z"],
        "x": [1, 0, 0],
        "size": [1, 2],
        "height": 1,
    },
    "sheet_metal": {
        "width": 10,
        "thickness": 1,
        "lengths": [20, 12],
        "bends": [{"angle_deg": 90, "inside_radius": 1}],
        "k_factor": 0.4,
    },
}


def test_advanced_fields_reference_resolution_and_round_trip():
    assert set(FEATURES) == advanced.OPERATIONS.keys()
    features = [{"id": "box", "op": "box", "origin": [0, 0, 0], "size": [10, 10, 10]}]
    features.extend({"id": op, "op": op, **data} for op, data in FEATURES.items())
    doc = {
        "schema": "os-mech/design/1",
        "units": "mm",
        "parameters": {"pitch": 2, "z": 3},
        "features": features,
        "result": "sheet_metal",
    }
    original = deepcopy(doc)
    resolved = model.resolve(doc, {"pitch": 2.5})
    assert model.resolve(json.loads(json.dumps(resolved, allow_nan=False))) == resolved
    items = {f["id"]: f for f in resolved["features"]}
    assert items["helix"]["pitch"] == items["thread"]["pitch"] == 2.5
    assert items["helix"]["hand"] == "right"
    assert items["deform"]["center"] == [1, 2, 3]
    assert items["offset"]["join"] == "round"
    items["guided_loft"]["rails"][0]["poles"][0][0] = 99
    items["sew"]["patches"][0]["surface"]["poles"][1][0][1] = 42
    assert items["surface_thicken"]["surface"]["poles"][1][0][1] == 0
    assert items["spline_sweep"]["path"]["poles"][0][0] == 0
    assert doc == original


def test_pure_queries_do_not_bind_native_types():
    text = """
import sys
from os_mech import advanced
advanced.curve_point({"degree":1,"poles":[[0,0],[1,1]]},.2)
advanced.surface_point({"u_degree":1,"v_degree":1,"poles":[[[0,0,0],[0,1,0]],[[1,0,0],[1,1,0]]]},.1,.2)
advanced.helix_point(10,4,.5)
advanced.flat_pattern({"op":"sheet_metal","width":4,"lengths":[2,3],"thickness":1,"k_factor":.5,"bends":[{"angle_deg":90,"inside_radius":2}]})
assert "OCP" not in sys.modules
"""
    subprocess.run([sys.executable, "-c", text], check=True)


def test_nonuniform_and_repeated_knots_in_original_domain():
    q = math.sqrt(0.5)
    assert advanced.curve_point(CURVE, 0.5) == pytest.approx([q, q])
    data = {
        "degree": 2,
        "poles": [[0, 0], [1, 0], [2, 0], [2, 2], [2, 4]],
        "knots": [-1, -1, -1, 0.25, 0.25, 2, 2, 2],
    }
    for t, expected in ((-1, [0, 0]), (0.25, [2, 0]), (1.125, [2, 2]), (2, [2, 4])):
        assert advanced.curve_point(data, t) == pytest.approx(expected)
    assert advanced.surface_point(SURFACE, 0.25, 0.5) == pytest.approx([1, 1, 0.25])
    surface = {
        "u_degree": 2,
        "v_degree": 1,
        "poles": [[[x, y, 0], [x, y, "$h"]] for x, y in CURVE["poles"]],
        "weights": [[w, w] for w in CURVE["weights"]],
        "v_knots": [2, 2, 6, 6],
    }
    assert advanced.surface_point(surface, 0.5, 3, {"h": 12}) == pytest.approx([q, q, 3])


@pytest.mark.parametrize(
    ("op", "changes", "path"),
    [
        ("spline_extrude", {"curves": [{**CURVE, "degree": 3}]}, "curves[0].degree"),
        ("spline_extrude", {"curves": [{**CURVE, "degree": 1.5}]}, "curves[0].degree"),
        ("spline_extrude", {"curves": [{**CURVE, "bad": 1}]}, "curves[0].bad"),
        ("spline_extrude", {"curves": [{**CURVE, "knots": [0, 0, 1, 1, 1, 1]}]}, "curves[0].knots"),
        ("spline_extrude", {"curves": [{**CURVE, "knots": [1, 1, 1, 0, 0, 0]}]}, "curves[0].knots"),
        ("spline_extrude", {"curves": [CURVE, CURVE]}, "curves[1].poles[0]"),
        ("spline_sweep", {"path": CURVE}, "path.poles[0]"),
        ("spline_sweep", {"path": {**RAILS[0], "weights": [1, 0]}}, "path.weights[1]"),
        ("spline_sweep", {"path": {**RAILS[0], "weights": [1, 1e-100]}}, "path.weights[1]"),
        ("surface_thicken", {"surface": {**SURFACE, "weights": [[1, 1]]}}, "surface.weights"),
        (
            "surface_thicken",
            {"surface": {**SURFACE, "poles": [SURFACE["poles"][0], [[0, 0, 1]]]}},
            "surface.poles[1]",
        ),
        ("surface_thicken", {"surface": {**SURFACE, "v_knots": [0, 0, 1]}}, "surface.v_knots"),
        ("surface_thicken", {"trim": [[0, 0], [1, 0], [1, 1.1]]}, "trim[2][1]"),
        ("surface_thicken", {"thickness": 0}, "thickness"),
        (
            "sew",
            {"patches": [{"polygon": [[0, 0, 0], [1, 2, 3]], "surface": SURFACE}]},
            "patches[0].surface",
        ),
        ("sew", {"patches": [{"polygon": [[0, 0, 0], [1, 2, 3]]}]}, "patches[0].polygon"),
        ("guided_loft", {"rails": RAILS[:2]}, "rails"),
        ("guided_loft", {"rails": [*RAILS[:2], {**RAILS[2], "weights": [1, 2]}]}, "rails[2]"),
        ("guided_loft", {"rails": [*RAILS, RAILS[0]]}, "rails"),
        ("helix", {"wire_radius": 1}, "wire_radius"),
        ("helix", {"hand": False}, "hand"),
        ("helix", {"turns": 999}, "turns"),
        ("helix", {"pitch": "$absent"}, "pitch"),
        ("thread", {"pitch": -1}, "pitch"),
        ("thread", {"profile": [[-1, 0], [2, 1], [1, 2]]}, "profile[0][0]"),
        ("draft", {"angle_deg": 90}, "angle_deg"),
        ("draft", {"faces": [PLANE]}, "faces[0]"),
        ("offset", {"source": "later"}, "source"),
        ("offset", {"join": "fallback"}, "join"),
        ("deform", {"size": [1, False]}, "size[1]"),
        ("deform", {"height": 0}, "height"),
        ("sheet_metal", {"bends": [{"inside_radius": 1, "angle_deg": 0}]}, "bends[0].angle_deg"),
        ("sheet_metal", {"k_factor": -1}, "k_factor"),
        ("sheet_metal", {"lengths": [10, 8, 12]}, "bends"),
        ("sheet_metal", {"state": "unfolded"}, "state"),
        ("sheet_metal", {"holes": [{"leg": 2, "center": [3, 4], "radius": 2}]}, "holes[0].leg"),
        ("sheet_metal", {"holes": [{"leg": 1, "center": [2, 4], "radius": 2}]}, "holes[0]"),
        ("sheet_metal", {"holes": [{"leg": 1, "center": [5, 4], "radius": 2}] * 2}, "holes[1]"),
    ],
)
def test_bad_fields_name_exact_location(op, changes, path):
    data = {"op": op, **FEATURES[op], **changes}
    with pytest.raises(model.ModelError) as caught:
        advanced.resolve_feature(data, "features[2]", {"pitch": 2, "z": 1}, {"box"})
    assert caught.value.path == f"features[2].{path}"


@pytest.mark.parametrize(
    "function,args",
    [
        (advanced.curve_point, (CURVE, 1.01)),
        (advanced.curve_point, (CURVE, False)),
        (advanced.surface_point, (SURFACE, -1, 0)),
        (advanced.flat_pattern, ({"op": "box"},)),
        (advanced.helix_point, (3, 0, 1)),
    ],
)
def test_pure_queries_reject_extrapolation_and_bad_arguments(function, args):
    with pytest.raises(model.ModelError):
        function(*args)
