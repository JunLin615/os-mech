"""Exercise the data returned by installed discovery through the public protocol."""

import json

import pytest
from os_mech import ModelError, loads

import os_mech_kit as kit
from os_mech_kit.cli import main


def test_all_guides_and_examples_are_advertised(examples, capsys):
    info = kit.capabilities()
    assert info["examples"]["operations"] == sorted(info["operations"])
    assert info["examples"]["expected_failures"] == ["machining_access"]
    assert len(info["operations"]) == len(list(examples.glob("*.json")))
    for topic in info["guides"]:
        assert main(["guide", topic]) == 0
        doc = loads(capsys.readouterr().out)
        assert doc == kit.guide(topic)
        assert doc["format"] == "markdown" and doc["topic"] == topic and doc["text"].strip()
    assert main(["guide"]) == 0
    assert loads(capsys.readouterr().out) == kit.guide("skill")
    assert "name: os-mech-kit" in kit.guide()["text"]
    links = kit.guide("usage")["links"]
    assert links["../examples/group.json"] == {"example": "fastener_group"}
    assert links["processes.md"] == {"guide": "processes"}
    for topic in info["guides"]:
        for path, ref in kit.guide(topic)["links"].items():
            source = examples.parent / "docs" / path
            assert source.is_file()
            if "example" in ref:
                assert kit.example(ref["example"]) == loads(source.read_text(encoding="utf-8"))


@pytest.mark.parametrize("op", sorted(kit.capabilities()["operations"]))
def test_runnable_sample(op, capsys):
    assert main(["example", op]) == 0
    req = loads(capsys.readouterr().out)
    assert req["op"] == op and req == kit.example(op)
    result = kit.run(req)
    assert result.get("status", "pass") == ("fail" if op == "machining_access" else "pass")
    req["args"].clear()
    assert kit.example(op)["args"]


def test_fresh_destination(tmp_path, capsys):
    path = tmp_path / "M6 试件.json"
    args = ["example", "cut_hole", "--out", str(path)]
    assert main(args) == 0
    assert loads(capsys.readouterr().out)["path"] == str(path)
    assert loads(path.read_text(encoding="utf-8")) == kit.example("cut_hole")
    path.write_text("keep", encoding="utf-8")
    assert main(args) == 2 and path.read_text(encoding="utf-8") == "keep"
    assert json.loads(capsys.readouterr().out)["status"] == "error"


def test_closed_discovery(tmp_path, capsys):
    path = tmp_path / "unused.json"
    for fn in (kit.guide, kit.example):
        for invalid in ("../usage", "unknown", 3, []):
            with pytest.raises(ModelError):
                fn(invalid)
    for args in (
        ["guide", "../usage"],
        ["example"],
        ["example", "absent"],
        ["catalog", "--out", str(path)],
    ):
        assert main(args) == 2
        assert loads(capsys.readouterr().out)["status"] == "error"
    assert not path.exists()
