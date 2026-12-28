"""Feature discovery contracts and replay of shipped examples."""

import json
import math
import subprocess
import sys

import pytest

from os_mech import ModelError, capabilities, engine, guide, loads, model
from os_mech.recipes import describe_feature


@pytest.mark.parametrize("op", model.OPERATIONS)
def test_description_matches_parser_and_bundled_guide(op):
    info = describe_feature(op)
    encoded = json.dumps(info, allow_nan=False)
    assert len(encoded.encode("utf-8")) < 2048
    assert loads(encoded) == info
    assert info["schema"] == "os-mech/feature-description/1"
    assert info["op"] == op and info["units"] == "mm" and info["summary"]
    assert info["guide_command"] == "os-mech guide " + info["guide"]
    assert op in guide(info["guide"])["text"]
    cap = capabilities()
    assert info["required"] == cap["operations"][op]
    optional = [] if op == "transform" else ["frame"]
    assert info["optional"] == optional + cap["optional_fields"].get(op, [])
    assert set(info["fields"]) == set(info["required"] + info["optional"])
    assert all(isinstance(note, str) and note.strip() for note in info["fields"].values())
    assert info["template"] == {"id": "part", "op": op, **dict.fromkeys(info["required"])}


@pytest.mark.parametrize("op", [name for name in model.OPERATIONS if name != "brep"])
def test_example_replays_standalone_and_builds_the_requested_feature(op):
    doc = loads(json.dumps(describe_feature(op)["example"], allow_nan=False))
    feature = doc["features"][-1]
    assert feature["op"] == op and feature["id"] == doc["result"]
    part = engine.build(doc)
    assert math.isfinite(part.volume_mm3) and part.volume_mm3 > 0
    if op == "cylinder":
        assert part.volume_mm3 == pytest.approx(
            math.pi * feature["radius"] ** 2 * feature["height"]
        )


def test_brep_uses_an_import_instead_of_an_embedded_fixture(tmp_path, monkeypatch, capsys):
    from os_mech import cli

    info = describe_feature("brep")
    assert info["example"] is None
    assert "os-mech import part.brep --units mm --out part.json" in info["summary"]
    command = "os-mech import part.step --out part.json"
    assert command in info["summary"]
    monkeypatch.chdir(tmp_path)
    part = engine.build(describe_feature("box")["example"])
    (tmp_path / "part.step").write_bytes(part.step_bytes())
    assert cli.main(command.split()[1:]) == 0
    assert loads(capsys.readouterr().out)["document_schema"] == "os-mech/design/1"
    doc = loads((tmp_path / "part.json").read_text(encoding="utf-8"))
    assert doc["features"][-1]["op"] == "brep"
    assert engine.build(doc).volume_mm3 == pytest.approx(part.volume_mm3)


def test_queries_return_detached_fields_examples_and_operands():
    info = describe_feature("pattern")
    original = loads(json.dumps(info))
    info["required"].clear()
    info["optional"].clear()
    info["fields"]["placements"] = "changed"
    info["template"]["id"] = "changed"
    info["example"]["features"][0]["size"][0] = 99
    info["example"]["features"][-1]["placements"][0]["origin"][0] = 42
    assert describe_feature("pattern") == original
    assert describe_feature("cut")["example"]["features"][0] == original["example"]["features"][0]


@pytest.mark.parametrize("op", ["unknown", "evaluate", "../README", "", None, []])
def test_invalid_feature_has_a_model_error_at_op(op):
    with pytest.raises(ModelError) as caught:
        describe_feature(op)
    assert caught.value.path == "op"
    assert caught.value.code == ("unsupported_op" if isinstance(op, str) and op else "invalid_id")


def test_all_descriptions_work_without_loading_the_kernel():
    script = """
import sys
from os_mech import model, recipes
for op in model.OPERATIONS:
    recipes.describe_feature(op)
assert 'OCP' not in sys.modules
assert 'os_mech._kernel' not in sys.modules
"""
    subprocess.run([sys.executable, "-I", "-B", "-c", script], check=True)
