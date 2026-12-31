"""Exercise the engine and bundled kit from one installed wheel."""

import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def smoke(work: Path) -> None:
    env = os.environ.copy()
    for name in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV"):
        env.pop(name, None)

    def uv(*args: str | Path) -> None:
        subprocess.run([env.get("UV", "uv"), *args], check=True, cwd=work, env=env)

    dist = work / "dist"
    uv("build", "--wheel", "--python", sys.executable, "--out-dir", dist, ROOT)
    (wheel,) = dist.glob("os_mech-*.whl")
    venv = work / "venv"
    uv("venv", "--python", sys.executable, venv)
    scripts = venv / ("Scripts" if os.name == "nt" else "bin")
    python = scripts / ("python.exe" if os.name == "nt" else "python")
    cli = scripts / ("os-mech.exe" if os.name == "nt" else "os-mech")
    uv("pip", "install", "--python", python, wheel)

    def invoke(*args: str | Path, expected: int = 0, executable: Path = cli) -> dict:
        result = subprocess.run([executable, *args], cwd=work, env=env, stdout=subprocess.PIPE)
        if result.returncode != expected:
            detail = result.stdout.decode("utf-8", errors="replace")[:1200]
            raise RuntimeError(
                f"Expected exit {expected}, got {result.returncode} for {args}: {detail}"
            )
        data = json.loads(result.stdout)
        if not isinstance(data, dict) or not data:
            raise ValueError("Expected a nonempty JSON object")
        print(args[0], data.get("schema"), data.get("status"), data.get("counts", ""))
        return data

    core_info = invoke("capabilities")
    examples = ROOT / "examples"
    if not invoke("guide", "audit")["text"].strip():
        raise ValueError("Missing bundled audit guide")
    for op, expected in (
        ("check_paths", "clear"),
        ("probe_segments", "clear"),
        ("check_group_motion", "pass"),
        ("check_contacts", "pass"),
        ("analyze_intervals", "pass"),
        ("check_service", "pass"),
        ("run_stations", "pass"),
        ("operating_envelope", "pass"),
        ("check_gauges", "pass"),
        ("axial_profile", "ok"),
    ):
        request = work / (op + ".json")
        invoke("example", op, "--out", request)
        if invoke("task", request)["status"] != expected:
            raise ValueError(f"Unexpected result for installed task {op}")
    for topic in (
        "probes",
        "group-motion",
        "gauges",
        "axial-profile",
        "numbers",
        "contacts",
        "contact-proof",
        "intervals",
        "guided-motion",
        "service",
        "stations",
        "operating-envelope",
    ):
        if not invoke("guide", topic)["text"].strip():
            raise ValueError(f"Missing bundled guide {topic}")
    recipe = invoke("describe", "cylinder")
    if invoke("example", "cylinder") != recipe["example"]:
        raise ValueError("Installed operation example differs from its description")
    cylinder = work / "cylinder.json"
    cylinder.write_text(json.dumps(recipe["example"]), encoding="utf-8")
    if invoke("run", cylinder)["volume_mm3"] <= 0:
        raise ValueError("The discovered feature recipe did not make a solid")
    workflow = work / "workflow.json"
    invoke("example", "agent-workflow.json", "--out", workflow)
    result = invoke("task", workflow)
    outputs = result["outputs"]
    if (
        result["status"] != "pass"
        or outputs["acceptance"] != "pass"
        or not math.isclose(outputs["gap_mm"], 0.2, abs_tol=1e-7)
        or not math.isclose(outputs["wall_mm"], 1.5, abs_tol=1e-7)
    ):
        raise ValueError("Unexpected result from the isolated workspace workflow")
    trial = work / "compare.json"
    invoke("example", "compare_cad", "--out", trial)
    if invoke("task", trial)["status"] != "changed":
        raise ValueError("Expected a measured change in the supplied CAD example")
    run = ("run", examples / "plate.json", "--requirements", examples / "shaft.json")
    step = work / "plate.step"
    nominal = invoke(*run, "--step", step)
    tight = invoke(*run, "--set", "bore=10.8", expected=1)
    for report, status, gap in ((nominal, "pass", 0.5), (tight, "fail", 0.3)):
        check = report["checks"][0]
        if (
            report["status"] != status
            or not math.isclose(check["gap_mm"], gap, abs_tol=1e-7)
            or check["interference_mm3"] != 0
        ):
            raise ValueError(f"Expected {status} with {gap} mm clearance and no interference")
    payload = step.read_bytes().strip()
    if not payload.startswith(b"ISO-10303-21;") or not payload.endswith(b"END-ISO-10303-21;"):
        raise ValueError("Missing STEP header or trailer")
    replay = work / "imported.json"
    invoke("import", step, "--out", replay)
    imported = invoke("run", replay, "--requirements", examples / "shaft.json")
    expected_volume = 6 * (64 * 40 - math.pi * (11**2 + 4 * 1.7**2))
    if imported["status"] != "pass" or not math.isclose(
        imported["volume_mm3"], expected_volume, abs_tol=1e-5
    ):
        raise ValueError("The imported plate lost material or clearance")

    edit = invoke(
        "diff",
        examples / "bracket.json",
        "--set",
        "bolt_radius=3",
        "--requirements",
        examples / "mount.json",
    )
    if edit["status"] != "pass" or not math.isclose(edit["volume_mm3"]["removed"], 30 * math.pi):
        raise ValueError("The enlarged bolt hole invalidated the mount or lost material evidence")
    pose = work / "barrel.step"
    barrel = invoke(
        "assembly",
        examples / "barrel.json",
        "--requirements",
        examples / "insertion.json",
        "--step",
        pose,
        expected=1,
    )
    installed, blocked, clear = barrel["checks"]
    if (
        [installed["status"], blocked["status"], clear["status"]] != ["pass", "fail", "pass"]
        or not math.isclose(blocked["witness"]["interference_mm3"], 34 * math.pi)
        or clear["coverage"] != "complete"
        or b"NEXT_ASSEMBLY_USAGE_OCCURRENCE" not in pose.read_bytes()
    ):
        raise ValueError("Expected two distinct insertion results and a posed assembly STEP")

    shell = examples / "housing.json"
    rules = examples / "rules" / "production.json"
    thin = invoke("run", shell, "--requirements", rules, expected=1)
    thick = invoke("run", shell, "--requirements", rules, "--set", "wall=3")
    cut = invoke("section", shell, "--z", "8")
    if (
        thin["checks"][0]["reason"] != "wall_too_thin"
        or thick["status"] != "pass"
        or cut["design_id"] != thin["design_id"]
        or not math.isclose(cut["area_mm2"], 239.5880423813, abs_tol=1e-6)
    ):
        raise ValueError("Unexpected wall assessment or section area")

    candidates = (
        "batch",
        examples / "plate.json",
        examples / "bores.json",
        "--requirements",
        examples / "shaft.json",
    )
    warm = invoke(*candidates, expected=1)
    cold = invoke(*candidates, "--cold", "--in-process", expected=1)
    statuses = [row["status"] for row in warm["results"]]
    if statuses != ["pass", "fail", "fail", "unknown", "pass", "pass"]:
        raise ValueError("Unexpected candidate decisions")
    for a, b in zip(warm["results"], cold["results"], strict=True):
        if a.get("report") != b.get("report") or a.get("error") != b.get("error"):
            raise ValueError(f"Rebuild disagrees on {a['id']}")
    if len(warm["results"][4]["cache"]["reused"]) != 11:
        raise ValueError("Failed candidates disturbed the worker cache")

    packet = work / "posed.mesh.json"
    target = (examples / "slider.json", "--position", "slide=15")
    summary = invoke("observe", *target, "--out", packet)
    hit = invoke(
        "pick",
        *target,
        packet,
        "--instance",
        "slide",
        "--triangle",
        "0",
        "--weights",
        "0.2",
        "0.3",
        "0.5",
    )
    if hit["observation_id"] != summary["observation_id"] or not 13 <= hit["point_mm"][0] <= 17:
        raise ValueError("The observation and CAD query disagree on the slide pose")

    uv("pip", "check", "--python", python)
    kit_cli = scripts / ("os-mech-kit.exe" if os.name == "nt" else "os-mech-kit")
    info = invoke("capabilities", executable=kit_cli)
    discovery = core_info["kit"]
    if info["kit_version"] != core_info["versions"]["os-mech"]:
        raise ValueError("Kit and engine versions differ")
    if invoke(*discovery["capabilities"][1:]) != info:
        raise ValueError("Kit commands disagree")
    if not set(discovery["tasks"]) <= set(info["operations"]):
        raise ValueError("Core advertised unknown kit tasks")
    if "name: os-mech-kit" not in invoke(*discovery["guide"][1:])["text"]:
        raise ValueError("Missing bundled skill")
    for topic in info["guides"]:
        if not invoke("guide", topic, executable=kit_cli)["text"].strip():
            raise ValueError(f"Missing installed kit guide {topic!r}")
    subprocess.run(
        [
            python,
            "-I",
            "-c",
            "from importlib.resources import files\nimport sys\n"
            "from os_mech import kit as k\n"
            "data = files('os_mech_kit').joinpath(sys.argv[1]).read_text(encoding='utf-8')\n"
            "if 'name: os-mech-kit' not in data or k.guide()['text'] != data:\n"
            "    raise ValueError('Missing skill')\n"
            "for op in k.capabilities()['operations']:\n"
            "    if k.example(op)['op'] != op: raise ValueError(op)\n"
            "if 'OCP' in sys.modules: raise ValueError('Discovery initialized OCP')",
            info["skill_resource"],
        ],
        env=env,
        cwd=work,
        check=True,
    )

    def kit_case(op, expected=0):
        request = work / (op + ".json")
        invoke("example", op, "--out", request, executable=kit_cli)
        return invoke("run", request, expected=expected, executable=kit_cli)

    tapped = kit_case("tapped_joint")
    if tapped["status"] != "pass" or not math.isclose(
        tapped["engagement"]["effective_mm"], 7.8, abs_tol=1e-7
    ):
        raise ValueError("Expected full-diameter engagement to exclude the tip chamfer")
    joint = kit_case("fastener_joint")
    protrusion = next(x for x in joint["checks"] if x["kind"] == "protrusion")
    if joint["status"] != "pass" or not math.isclose(protrusion["actual_mm"], 1.2):
        raise ValueError("Unexpected fastener stack or access result")
    if kit_case("fastener_group")["status"] != "pass":
        raise ValueError("Unexpected fixture access failure")
    driver = kit_case("driver_access")
    if driver["status"] != "pass" or driver["match"]["flats"]["confirmed_walls"] != 6:
        raise ValueError("Installed hex driver did not match the actual socket")
    blocked_cut = kit_case("machining_access", expected=1)
    if blocked_cut["status"] != "fail":
        raise ValueError("The holder obstruction was missed")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="os-mech-") as directory:
        smoke(Path(directory))
