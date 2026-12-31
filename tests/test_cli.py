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
    assert info["batch"]["defaults"]["isolated"]
    assert info["observation"]["pick"] == "os-mech/pick/1"


def test_bundled_kit_is_discoverable_through_the_core_cli():
    info = call("capabilities")
    kit = info["kit"]
    assert kit["version"] == info["versions"]["os-mech"]
    assert kit["python"] == "os_mech.kit"
    assert kit["capabilities"] == ["os-mech", "kit", "capabilities"]
    tools = call(*kit["capabilities"][1:])
    assert tools == call("kit", "capabilities")
    assert set(kit["tasks"]) <= set(tools["operations"])
    assert tools["kit_version"] == kit["version"]
    assert "name: os-mech-kit" in call(*kit["guide"][1:])["text"]
    assert call(*kit["example"][1:])["op"] == "fastener_group"
    assert call("kit", "run", "-", stdin=b"{}", code=2)["status"] == "error"


@pytest.mark.parametrize("args", [[], ["kit"]])
def test_help_and_missing_action_point_to_the_bundled_skill(args):
    output = subprocess.check_output([sys.executable, "-m", "os_mech", *args, "--help"])
    assert b"os-mech kit guide skill" in output
    if args:
        assert b"os-mech kit example fastener_group --out fixture.json" in output
        assert b"os-mech kit run fixture.json" in output
    message = call(*args, code=2)["error"]["message"]
    assert "os-mech kit guide skill" in message
    assert "capabilities" in message


def test_bundled_kit_is_lazy_and_compatible_with_existing_imports():
    subprocess.run(
        [
            sys.executable,
            "-I",
            "-c",
            "import sys, os_mech; os_mech.capabilities(); "
            "assert 'os_mech_kit' not in sys.modules; "
            "kit = os_mech.kit; import os_mech.kit, os_mech_kit; "
            "assert kit is os_mech.kit and kit.run is os_mech_kit.run; "
            "assert kit.example('thermal_gap')['op'] == 'thermal_gap'; "
            "assert 'OCP' not in sys.modules",
        ],
        check=True,
    )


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


def test_batch_cli_respects_cold_flag_and_independent_rows(tmp_path):
    candidates = (EXAMPLES / "bores.json").read_bytes()
    args = ("batch", PLATE, "-", "--requirements", SHAFT)
    output = tmp_path / "reports.json"
    summary = call(*args, "--out", output, stdin=candidates, code=1)
    warm = json.loads(output.read_bytes())
    assert summary["schema"] == "os-mech/batch-summary/1"
    assert summary["counts"] == warm["counts"]
    assert summary["results"][1]["fail"] == ["shaft"]
    assert summary["results"][3]["error"]["feature"] == "bored"
    assert "report" not in summary["results"][0]
    assert warm["schema"] == "os-mech/batch-report/1"
    cold = call(*args, "--cold", "--in-process", stdin=candidates, code=1)
    assert warm["execution"]["isolated"] is True
    assert not cold["execution"]["isolated"] and cold["execution"]["max_features"] == 0
    for a, b in zip(warm["results"], cold["results"], strict=True):
        assert a.get("report") == b.get("report")
        assert a.get("error") == b.get("error")
    tiny = call(
        *args,
        "--max-output-bytes",
        "16",
        stdin=b'{"schema":"os-mech/batch/1","units":"mm","candidates":[{"id":"one","overrides":{}}]}',
        code=3,
    )
    assert tiny["results"][0]["error"]["code"] == "worker_output_limit"


def test_observe_then_requery_same_assembly_at_same_pose(tmp_path):
    file = tmp_path / "slide.mesh.json"
    design = EXAMPLES / "slider.json"
    summary = call("observe", design, "--position", "slide=15", "--out", file)
    packet = json.loads(file.read_bytes())
    assert summary["observation_id"] == packet["observation_id"]
    assert summary["schema"] == "os-mech/observation-summary/1"
    assert sum(i["triangles"] for i in summary["instances"]) > 0
    args = (
        "pick",
        design,
        file,
        "--instance",
        "slide",
        "--triangle",
        "0",
        "--weights",
        "0.2",
        "0.3",
        "0.5",
    )
    result = call(*args, "--position", "slide=15")
    assert result["status"] == "ok" and result["observation_id"] == packet["observation_id"]
    assert 13 <= result["point_mm"][0] <= 17
    assert call(*args, code=2)["error"]["code"] == "stale_observation"
    assert call("observe", design, "--out", file, code=2)["error"]["code"] == "input_output"
    assert json.loads(file.read_bytes()) == packet


def test_mesh_packet_from_stdout_can_return_on_stdin():
    mesh = call("observe", PLATE, "--set", "bore=12", "--deflection-mm", "0.1", "--angle-deg", "12")
    data = json.dumps(mesh).encode()
    assert mesh["angle_deg"] == 12
    args = ("pick", PLATE, "-", "--triangle", "0", "--weights", "0.2", "0.3", "0.5")
    assert call(*args, "--set", "bore=12", stdin=data)["status"] == "ok"
    assert call(*args, code=2, stdin=data)["error"]["code"] == "stale_observation"


@pytest.mark.parametrize(
    "args",
    [
        ["batch", "-", "-"],
        ["batch", PLATE, EXAMPLES / "bores.json", "--cold", "--max-features", "8"],
        ["batch", PLATE, EXAMPLES / "bores.json", "--timeout-s", "1", "--timeout-s", "5"],
        ["observe", PLATE, "--position", "slide=0"],
        ["observe", EXAMPLES / "slider.json", "--set", "bore=5"],
        ["pick", "-", "-", "--triangle", "0", "--weights", "1", "0", "0"],
    ],
)
def test_batch_or_observation_rejects_conflicting_options(args):
    assert call(*args, code=2)["status"] == "error"
