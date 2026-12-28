from copy import deepcopy
from math import pi

import pytest

from os_mech import Assembly, FeatureCache, ModelError, build, revision
from os_mech.project import attempt, compile_project, evaluate, explain, instantiate


def rod():
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "parameters": {"r": 3, "od": {"op": "mul", "args": [2, "$r"]}},
        "features": [
            {"id": "shaft", "op": "cylinder", "radius": "$r", "origin": [0, 0, 0], "height": "$od"}
        ],
        "result": "shaft",
    }


def scene():
    a, b = rod(), rod()
    a["parameters"]["r"] = {"$": "bore"}
    b["parameters"]["r"] = {"$": "r"}
    model = {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {"bar": a, "pin": b},
        "instances": [
            {"id": "u", "part": "bar"},
            {
                "id": "v",
                "part": "pin",
                "frame": {"origin": [{"$": "pitch"}, 0, 0], "x": [1, 0, 0], "z": [0, 0, 1]},
            },
        ],
    }
    return {
        "schema": "os-mech/project/1",
        "units": "mm",
        "model": model,
        "parameters": {
            "r": 2,
            "slack": 1,
            "bore": {"op": "add", "args": ["$r", "$slack"]},
            "pitch": {"op": "mul", "args": [3, "$r"]},
        },
    }


def test_parametric_edits_retain_formulas():
    original = rod()
    base = revision(original)
    edit = base.edit(overrides={"r": 4})
    assert edit.design["parameters"]["od"] == original["parameters"]["od"]
    assert edit.report["volume_mm3"] == pytest.approx(pi * 16 * 8)
    next_edit = edit.edit(overrides={"r": 5})
    assert next_edit.report["volume_mm3"] == pytest.approx(250 * pi)
    assert original["parameters"]["r"] == 3
    bad = edit.edit(overrides={"od": 1})
    assert bad.error["code"] == "derived_parameter" and bad.part is edit.part
    cache = FeatureCache()
    cache.evaluate(original)
    report, stats = cache.evaluate(original, overrides={"r": 5})
    assert report["volume_mm3"] == pytest.approx(250 * pi) and stats["built"] == ["shaft"]


def test_compiled_and_source_are_equivalent():
    p = scene()
    original = deepcopy(p)
    output = compile_project(p, overrides={"r": 4})
    subject = instantiate(p, overrides={"r": 4})
    assert isinstance(subject, Assembly)
    assert subject.parts["bar"].volume_mm3 == pytest.approx(250 * pi)
    assert subject.parts["pin"].volume_mm3 == pytest.approx(128 * pi)
    assert subject.frames()["v"].origin[0] == 12
    report = evaluate(p, overrides={"r": 4})
    assert report["project"] == output["context"]
    assert report["pose_id"] == Assembly(output["document"]).report()["pose_id"]
    assert evaluate(p)["project"]["revision_id"] != report["project"]["revision_id"]
    output["document"]["parts"]["bar"]["result"] = "other"
    assert p == original


def test_explanations():
    report = explain(scene())
    assert report["adjustable"] == ["r", "slack"]
    assert report["features"][0]["parameters"] == ["bore", "r", "slack"]
    assert report["features"][1]["parameters"] == ["r"]
    assert report["placements"]["v"] == ["pitch", "r"]
    assert explain(rod())["features"][0]["parameters"] == ["od", "r"]


def test_single_project_and_invalid_calls():
    p = scene()
    p["model"] = p["model"]["parts"]["bar"]
    assert instantiate(p).volume_mm3 == pytest.approx(build(rod()).volume_mm3)
    assert explain(p)["features"][0]["parameters"] == ["bore", "r", "slack"]
    assert attempt(p, positions={"v": 2})["status"] == "error"
    assert attempt(p, overrides={"bore": 2})["error"]["code"] == "derived_parameter"
    del p["parameters"]["bore"]
    with pytest.raises(ModelError, match="project parameter"):
        compile_project(p)
    with pytest.raises(ModelError):
        evaluate(scene()["model"], overrides={"r": 1})


def test_parent_parameters_drive_descendants_and_local_dependencies_remain_visible():
    p = scene()
    p["model"]["instances"][0]["parent"] = "v"
    report = explain(p)
    assert report["placements"]["u"] == ["pitch", "r"]
    concrete = compile_project(p)["document"]
    local = explain(concrete)["locals"]["pin"]
    assert local["upstream"]["od"] == ["r"]
    assert local["features"][0]["parameters"] == ["od", "r"]


def test_solved_sketch_is_rebuilt_and_unresolved_sketch_blocks_project():
    def rule(k, *points, **extra):
        return dict(id=k, kind=k, refs=list(points), **extra)

    sketch = dict(
        schema="os-mech/sketch/1",
        units="mm",
        points={"a": [0, 0], "b": [4, 0], "c": [0, 3]},
        constraints=[
            rule("fixed", "a"),
            rule("horizontal", "a", "b"),
            rule("vertical", "a", "c"),
            rule("distance_x", "a", "b", value={"$": "length"}),
            rule("distance_y", "a", "c", value=3),
        ],
        profile=["a", "b", "c"],
    )
    data = dict(
        schema="os-mech/project/1",
        units="mm",
        parameters={"length": 4},
        sketches={"plate": sketch},
        model=dict(
            schema="os-mech/design/1",
            units="mm",
            result="shape",
            features=[dict(id="shape", op="extrude", profile={"$profile": "plate"}, z=0, height=4)],
        ),
    )
    assert evaluate(data, overrides={"length": 8})["volume_mm3"] == pytest.approx(48)
    assert explain(data)["features"][0]["parameters"] == ["length"]
    sketch["search_branches"] = 0
    assert attempt(data)["error"]["code"] == "invalid_type"
    sketch["search_branches"] = False
    assert evaluate(data)["volume_mm3"] == pytest.approx(24)
    sketch["constraints"][-1] = rule("distance", "a", "c", value=3)
    assert attempt(data)["error"]["code"] == "unresolved_sketch"
    sketch["constraints"].pop()
    assert attempt(data)["error"]["code"] == "unresolved_sketch"


def test_named_pattern_frames_keep_shared_parameter_lineage():
    project = scene()
    part = project["model"] = project["model"]["parts"]["bar"]
    part["frames"] = {"next": {"origin": [{"$": "pitch"}, 0, 0], "x": [1, 0, 0], "z": [0, 0, 1]}}
    part["features"].append(
        dict(
            id="array", op="pattern", mode="fuse", source="shaft", tool="shaft", placements=["next"]
        )
    )
    part["result"] = "array"
    assert "pitch" in explain(project)["features"][-1]["parameters"]


@pytest.mark.parametrize("value", [float("nan"), object(), 10**400])
def test_non_json_or_non_finite_source_is_rejected_before_identity(value):
    p = scene()
    p["model"]["parts"]["bar"]["features"][0]["origin"][0] = value
    assert attempt(p)["status"] == "error"
