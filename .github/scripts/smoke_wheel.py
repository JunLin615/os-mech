"""Build a wheel, install it outside the checkout and exercise its console script."""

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

    def invoke(*args: str | Path, expected: int = 0) -> dict:
        result = subprocess.run([cli, *args], cwd=work, env=env, stdout=subprocess.PIPE)
        print(result.stdout.decode("utf-8"))
        if result.returncode != expected:
            raise RuntimeError(f"Expected exit {expected}, got {result.returncode} for {args}")
        data = json.loads(result.stdout)
        if not isinstance(data, dict) or not data:
            raise ValueError("Expected a nonempty JSON object")
        return data

    invoke("capabilities")
    examples = ROOT / "examples"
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


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="os-mech-") as directory:
        smoke(Path(directory))
