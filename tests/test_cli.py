"""Observe exactly the machine-facing output of an installed CLI."""

import json
import subprocess
import sys
from pathlib import Path

import pytest

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
PLATE = EXAMPLES / "plate.json"
SHAFT = EXAMPLES / "shaft.json"


def call(*args, code=0, stdin=b""):
    proc = subprocess.run(
        [sys.executable, "-m", "os_mech", *args], input=stdin, capture_output=True, check=False
    )
    assert proc.returncode == code, (proc.stdout, proc.stderr)
    assert b"Traceback" not in proc.stderr
    return json.loads(proc.stdout)


def test_capabilities_does_not_need_a_design():
    info = call("capabilities")
    assert info["operations"]["cut"] == ["left", "right"]
    assert info["units"] == "mm"


def test_step_does_not_pollute_stdout_or_replace_an_existing_file(tmp_path):
    output = tmp_path / "零件.step"
    result = call("run", PLATE, "--requirements", SHAFT, "--step", output)
    assert result["status"] == "pass"
    assert output.read_bytes().startswith(b"ISO-10303-21")
    output.write_bytes(b"prior evidence")
    error = call("run", PLATE, "--step", output, code=2)
    assert error["status"] == "error"
    assert output.read_bytes() == b"prior evidence"


def test_stdin_and_override():
    result = call(
        "run", "-", "--requirements", SHAFT, "--set", "bore=10.8", code=1, stdin=PLATE.read_bytes()
    )
    assert result["status"] == "fail"
    assert result["checks"][0]["gap_mm"] == pytest.approx(0.3)


@pytest.mark.parametrize(
    "args",
    [
        ["run", PLATE, "--set", "bore=10", "--set", "bore=11"],
        ["run", PLATE, "--set", "typo=0"],
        ["run", PLATE, "--requirements", "-"],
        ["run", "-", "--requirements", "-"],
        ["run", PLATE, "--set", "bore=NaN"],
        ["run", PLATE, "--requirements", "-", f"--requirements={SHAFT}"],
        ["run", PLATE, "--req", SHAFT],
        ["run", PLATE, "--unsupported"],
    ],
)
def test_invalid_request_is_a_structured_error(args):
    assert call(*args, code=2, stdin=b"null")["status"] == "error"


def test_unbuildable_feature_returns_a_diagnostic():
    result = call("run", PLATE, "--set", "bore=100", code=3)
    assert result["status"] == "unknown"
    assert result["error"]["feature"] == "bored"


def test_repeated_output_rejected_before_writing(tmp_path):
    first, second = tmp_path / "first.step", tmp_path / "second.step"
    error = call("run", PLATE, "--step", first, f"--step={second}", code=2)
    assert error["status"] == "error"
    assert not first.exists() and not second.exists()


def test_probe_plane_and_independent_rule_pack():
    design = EXAMPLES / "housing.json"
    production = EXAMPLES / "rules" / "production.json"
    failed = call("run", design, "--requirements", production, code=1)
    assert failed["checks"][0]["reason"] == "wall_too_thin"
    probe = call(
        "probe", design, "--set", "wall=3", "--start", "-5", "12", "8", "--end", "45", "12", "8"
    )
    assert [v["thickness_mm"] for v in probe["intervals"]] == pytest.approx([3, 3])
    plane = b'{"origin":[0,0,8],"x":[1,0,0],"z":[0,0,1]}'
    cut = call("section", design, "--plane", "-", "--deflection-mm", "0.1", stdin=plane)
    assert cut["status"] == "ok" and cut["design_id"] == failed["design_id"]
    assert cut["area_mm2"] == pytest.approx(239.5880423813)
    assert call("section", design, "--z", "16", code=3)["reason"] == "coincident_face"
    assert call("section", design, "--z", "17")["status"] == "empty"


@pytest.mark.parametrize(
    "args",
    [
        ["section", PLATE, "--z", "3", "--z", "4"],
        ["section", PLATE, "--z", "3", "--plane", "-"],
        ["section", "-", "--plane", "-"],
        [
            "probe",
            PLATE,
            "--start",
            "0",
            "0",
            "0",
            "--start",
            "1",
            "1",
            "1",
            "--end",
            "0",
            "0",
            "1",
        ],
    ],
)
def test_ambiguous_query_is_rejected(args):
    assert call(*args, code=2)["status"] == "error"
