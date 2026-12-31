import io
import json
import sys
import tomllib
from importlib.resources import files

import pytest
from os_mech import ModelError, loads

import os_mech_kit as kit
from os_mech_kit.cli import main


def test_resource_paths_and_version(examples):
    metadata = tomllib.loads((examples.parents[1] / "pyproject.toml").read_text(encoding="utf-8"))
    assert metadata["project"]["version"] == kit.__version__
    skill = files("os_mech_kit").joinpath(*kit.capabilities()["skill_resource"].split("/"))
    assert "name: os-mech-kit" in skill.read_text(encoding="utf-8")


def test_catalog_json_keys_work_in_case_insensitive_readers():
    def check(value):
        if isinstance(value, dict):
            assert len({key.casefold() for key in value}) == len(value)
            for child in value.values():
                check(child)
        if isinstance(value, list):
            for child in value:
                check(child)

    check(kit.capabilities())
    check(kit.catalog())
    for name in ("C", "CS", "T", "S"):
        a, b = kit.thread(name + "-mount"), kit.thread(name + "-Mount")
        assert a.pop("input") == name + "-mount" and b.pop("input") == name + "-Mount"
        assert a == b


def test_data_and_geometry_dispatch(examples, capsys):
    for command in ["capabilities", "catalog"]:
        assert main([command]) == 0
        report = loads(capsys.readouterr().out)
        assert report["kit_version"] == kit.__version__
    req = kit.capabilities()["request"]
    assert kit.run(req)["travel_mm"] == 0.635
    assert main(["run", str(examples / "register.json")]) == 0
    assert loads(capsys.readouterr().out)["status"] == "pass"
    assert main(["run", str(examples / "blocked.json")]) == 1
    result = loads(capsys.readouterr().out)
    assert result["status"] == "fail"
    by_id = {r.get("id"): r for r in result["checks"]}
    assert by_id["flute:side_clamp"]["status"] == "pass"
    assert by_id["holder:side_clamp"]["interference_mm3"] > 0


def test_utf8_bom_duplicate_keys_and_statuses(monkeypatch, capsys):
    request = {
        "schema": "os-mech-kit/request/1",
        "units": "mm",
        "op": "expansion",
        "args": {"material_id": "304L", "length_mm": 1, "start_c": 0, "end_c": 90},
    }
    monkeypatch.setattr(sys, "stdin", io.StringIO("\ufeff" + json.dumps(request)))
    assert main(["run", "-"]) == 3
    assert loads(capsys.readouterr().out)["reason"] == "outside_temperature_range"
    for raw in ['{"x":1,"x":1}', '{"x":NaN}', '{"x":1e999}', "[]", '{"x":true}']:
        monkeypatch.setattr(sys, "stdin", io.StringIO(raw))
        assert main(["run", "-"]) == 2
        assert loads(capsys.readouterr().out)["status"] == "error"
    for args in [[], ["run"], ["run", "absent.json"], ["catalog", "extra"], ["hello"]]:
        assert main(args) == 2
        assert loads(capsys.readouterr().out)["status"] == "error"


def test_arguments_are_closed():
    valid = kit.capabilities()["request"]
    assert (
        kit.run(valid)["request_id"] == kit.run(dict(reversed(list(valid.items()))))["request_id"]
    )
    for bad in [
        {"unexpected": 1},
        {"units": "m"},
        {"op": "globals"},
        {"schema": "other"},
        {"args": {}},
        {"args": {"designation": "M6", "typo": 1}},
        {"args": {"designation": "M6", "sex": []}},
    ]:
        with pytest.raises(ModelError):
            kit.run({**valid, **bad})
