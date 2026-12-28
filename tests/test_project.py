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
