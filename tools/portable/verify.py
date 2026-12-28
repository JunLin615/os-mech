"""Check a trusted extracted package and exercise the public Windows launcher."""

from __future__ import annotations

import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def inventory(root):
    manifest = json.loads((root / "manifest.json").read_bytes())
    require(manifest["schema"] == "os-mech/portable/1", "Unexpected manifest version")
    for path in (root / "runtime").rglob("*"):
        if path.is_file() and not (path.parent.name == "__pycache__" and path.suffix == ".pyc"):
            name = path.relative_to(root).as_posix()
            require(name in manifest["files"], f"Unlisted runtime file {name!r}")
    for name, expected in manifest["files"].items():
        path = (root / name).resolve()
        require(path.is_relative_to(root) and digest(path) == expected, f"Bad file {name!r}")
    return manifest


def exercise(root, cwd, kit):
    # Use the caller's directory for outputs and trap accidental ambient imports.
    for module in ("os_mech", "os_mech_kit", "OCP", "sitecustomize"):
        (cwd / (module + ".py")).write_bytes(b"raise RuntimeError('ambient import')\n")
    env = {key: os.environ[key] for key in ("SystemRoot", "ComSpec", "WINDIR") if key in os.environ}
    env.update(
        PATH=str(Path(env["SystemRoot"]) / "System32"),
        PYTHONPATH=str(cwd),
        PYTHONHOME=str(cwd),
        TMP=str(cwd),
        TEMP=str(cwd),
    )

    def run(*args, code=0, data=None, launcher="os-mech.cmd"):
        proc = subprocess.run(
            [root / launcher, *args],
            input=data,
            capture_output=True,
            env=env,
            cwd=cwd,
            timeout=90,
            check=False,
        )
        require(
            proc.returncode == code,
            f"{args[0]} exited {proc.returncode}, expected {code}. "
            f"stdout {proc.stdout[:500]!r}, stderr {proc.stderr[:500]!r}",
        )
        report = json.loads(proc.stdout)
        require(type(report) is dict, "Expected one JSON object on stdout")
        return report

    examples = root / "examples"
    plate = examples / "plate.json"
    criteria = ("--requirements", examples / "shaft.json")
    require("tasks" in run("capabilities")["tasks"]["guides"], "Task discovery failed")
    kit_evidence = {}
    if kit:
        launcher = "os-mech-kit.cmd"
        info = run("capabilities", launcher=launcher)
        require("fastener_group" in info["operations"], "Kit discovery failed")
        skill = run("guide", "skill", launcher=launcher)
        require("name: os-mech-kit" in skill["text"], "Missing installed kit skill")

        def sample(op, code=0):
            request = run("example", op, launcher=launcher)
            require(request["op"] == op, "Wrong kit input")
            data = json.dumps(request).encode("utf-8")
            return run("run", "-", data=data, launcher=launcher, code=code)

        joint = sample("fastener_joint")
        actual = [x["actual_mm"] for x in joint["checks"] if x["kind"] == "protrusion"]
        require(
            joint["status"] == "pass" and len(actual) == 1 and math.isclose(actual[0], 1.2),
            "Incorrect bolt protrusion",
        )
        blocked = sample("machining_access", code=1)
        checks = {x.get("id"): x for x in blocked["checks"]}
        overlap = checks["holder:side_clamp"]["interference_mm3"]
        require(
            blocked["status"] == "fail"
            and checks["flute:side_clamp"]["status"] == "pass"
            and overlap > 0,
            "Missed the holder collision",
        )
        kit_evidence = {"protrusion_mm": actual[0], "holder_interference_mm3": overlap}
    require(run("example", "plate.json") == json.loads(plate.read_bytes()), "Wrong plate example")
    require("os-mech/workflow/1" in run("guide", "tasks")["text"], "Missing installed guide")
    report = run("run", plate, *criteria, "--step", "plate.step")
    gap = report["checks"][0]["gap_mm"]
    require(report["status"] == "pass" and math.isclose(gap, 0.5), "Incorrect nominal gap")
    failure = run("run", plate, *criteria, "--set", "bore=10.8", code=1)
    require(
        failure["status"] == "fail" and math.isclose(failure["checks"][0]["gap_mm"], 0.3),
        "Expected the undersize bore to fail",
    )
    imported = run("import", "plate.step", "--out", "replay.json")
    require(imported["source"]["sha256"] == digest(cwd / "plate.step"), "Wrong STEP source")
    replay = run("run", "replay.json", *criteria)
    require(
        replay["status"] == "pass" and math.isclose(replay["volume_mm3"], report["volume_mm3"]),
        "STEP round trip changed the solid",
    )
    flow = run("task", "-", data=(examples / "agent-workflow.json").read_bytes())
    require(
        flow["status"] == "pass" and math.isclose(flow["outputs"]["wall_mm"], 1.5),
        "Isolated workflow failed",
    )
    batch = run("batch", plate, examples / "bores.json", *criteria, "--out", "batch.json", code=1)
    require(
        batch["execution"]["isolated"]
        and (cwd / "batch.json").is_file()
        and batch["counts"] == {"error": 0, "fail": 2, "unknown": 1, "pass": 3, "not_run": 0},
        "Unexpected isolated batch results",
    )
    return {
        "status": "pass",
        "kit": kit,
        **kit_evidence,
        "gap_mm": gap,
        "step_replay_mm3": replay["volume_mm3"],
        "wall_mm": flow["outputs"]["wall_mm"],
        "batch": batch["counts"],
    }


def verify(root):
    manifest = inventory(root)
    runtime = root / "runtime"
    require(Path(sys.executable).resolve() == runtime / "python.exe", "Use runtime\\python.exe")
    require(
        sys.flags.isolated
        and sys.flags.no_site
        and all(Path(p).resolve().is_relative_to(runtime) for p in sys.path),
        "Ambient Python path",
    )
    with tempfile.TemporaryDirectory(prefix="OS Mech 验证 ") as work:
        result = exercise(root, Path(work), "os-mech-kit.cmd" in manifest["files"])
    return {**result, "commit": manifest["commit"], "checked_files": len(manifest["files"])}


if __name__ == "__main__":
    try:
        print(json.dumps(verify(Path(__file__).resolve().parent)))
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        raise SystemExit(str(exc)) from exc
