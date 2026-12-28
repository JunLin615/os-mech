"""Rebuild and independently grade the reviewed OS Mech exam submissions offline."""

import argparse
import json
import subprocess
import sys
import tempfile
import time
from hashlib import sha256
from importlib.metadata import version
from pathlib import Path

HERE = Path(__file__).resolve().parent
HISTORY = json.loads((HERE / "first_run.json").read_bytes())["cases"]
PYTHON = [sys.executable, "-I", "-B"]


def save(path, data):
    with path.open("x", encoding="ascii", newline="\n") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write("\n")


def read(path):
    if not path.is_file() or path.is_symlink():
        raise ValueError(f"Missing or linked file {path.name}")
    return path.read_bytes()


def verify(packet, expected):
    if {path.name for path in packet.iterdir()} != expected.keys():
        raise ValueError("Unexpected packet contents")
    for filename, digest in expected.items():
        if sha256(read(packet / filename)).hexdigest() != digest:
            raise ValueError(f"SHA-256 mismatch for {filename}")


def solve(name, packet, issued, out):
    """Run only a pinned, reviewed script beside its own issued files."""
    history = HISTORY[name]
    expected = {key: item["sha256"] for key, item in issued.items()}
    original = {"brief.json": history["brief_sha256"], **history.get("stock_sha256", {})}
    result = {
        "first_packet_match": expected == original,
        "inputs_verified": False,
        "returncode": None,
        "wall_seconds": None,
    }
    try:
        if expected.keys() != original.keys() or expected["brief.json"] != original["brief.json"]:
            raise ValueError("Brief or file list differs from the original trial")
        verify(packet, expected)
        source = HERE / "submissions" / name
        if source.resolve() != source:
            raise ValueError("Linked submission directory")
        for filename in ("solve.py", "SOLUTION.md"):
            data = read(source / filename)
            expected[filename] = sha256(data).hexdigest()
            with (packet / filename).open("xb") as stream:
                stream.write(data)
        result["solver_sha256"] = expected["solve.py"]
        if expected["solve.py"] != history["published_solver_sha256"]:
            raise ValueError("Refusing to run a modified solve.py")
        verify(packet, expected)
        with (out / "logs" / f"{name}.log").open("xb") as log:
            started = time.perf_counter()
            child = subprocess.run(
                [*PYTHON, "solve.py", "--out", out / "results" / name],
                cwd=packet,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
            )
            result["wall_seconds"] = round(time.perf_counter() - started, 6)
            result["returncode"] = child.returncode
        verify(packet, expected)
        result["inputs_verified"] = True
        if child.returncode:
            result["error"] = f"Solver exited {child.returncode}. See logs/{name}.log"
    except (OSError, ValueError) as exc:
        result["error"] = str(exc)
    return result


def report(cases, grade):
    """Keep the grader's verdict separate from solver and input failures."""
    for name, run in cases.items():
        item = grade["cases"][name]
        run["grade"] = item["status"]
        run["control"] = item["control"].get("mutation")
        run["control_rejected"] = item["control"]["rejected"]
        run["first_design_match"] = (
            item["hashes"].get("design.json") == HISTORY[name]["design_sha256"]
        )
        if item["status"] != "pass" or not run["control_rejected"]:
            run.setdefault("error", "Unexpected grade or missed negative control. See grade.json")
        if "error" in run:
            print(f"{name}: {run['error']}", file=sys.stderr)
    return {
        "schema": "os-mech/agent-exam-replay/1",
        "python": sys.version.split()[0],
        "os-mech": version("os-mech"),
        "passed": grade["passed"] and all("error" not in run for run in cases.values()),
        "summary": grade["summary"],
        "cases": cases,
    }


def replay(out, names):
    stock = out / "stock"
    results = out / "results"
    (out / "logs").mkdir()
    results.mkdir()
    selection = [arg for name in names for arg in ("--case", name)]
    subprocess.run([*PYTHON, HERE / "make_stock.py", stock], check=True, stdout=subprocess.DEVNULL)
    with tempfile.TemporaryDirectory(prefix="os-mech-exam-") as temp:
        packets = Path(temp) / "packets"
        issued = subprocess.run(
            [*PYTHON, HERE / "issue.py", "--stock", stock, "--out", packets, *selection],
            check=True,
            stdout=subprocess.PIPE,
        )
        manifest = json.loads(issued.stdout)
        save(out / "issue.json", manifest)
        cases = {name: solve(name, packets / name, manifest["cases"][name], out) for name in names}

    # Grade even incomplete runs. A failed solver may have left useful artifacts.
    target = out / "grade.json"
    grader = subprocess.run(
        [
            *PYTHON,
            HERE / "grader.py",
            "--results",
            results,
            "--stock",
            stock,
            "--out",
            target,
            *selection,
        ],
        stdout=subprocess.DEVNULL,
    )
    if grader.returncode not in (0, 1):
        grader.check_returncode()
    result = report(cases, json.loads(read(target)))
    if grader.returncode:
        result["passed"] = False
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="New directory for replay evidence")
    parser.add_argument("--case", action="append", choices=HISTORY, help="Repeat to select several")
    args = parser.parse_args()
    out = args.out.absolute()
    try:
        out.mkdir(parents=True, exist_ok=False)
    except FileExistsError:
        parser.error("Choose a new output directory")
    except OSError as exc:
        parser.error(str(exc))
    try:
        result = replay(out, list(dict.fromkeys(args.case or HISTORY)))
        save(out / "replay.json", result)
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        print(f"Replay failed: {exc}", file=sys.stderr)
        return 1
    print(json.dumps({"passed": result["passed"], "summary": result["summary"]}))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
