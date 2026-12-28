"""Rebuild and challenge the six optomechanical designs. Runs only on request."""

from __future__ import annotations

import argparse
import json
import platform
import sys
import time
import traceback
from importlib.metadata import version
from pathlib import Path

# The flight also runs under python -I with installed, non-editable packages.
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from evidence import CASES, read, require, verify_inputs, write  # noqa: E402


def run_case(key, destination, live):
    from cad_checks import check_cad
    from operation_checks import check_operations
    from path_checks import check_light

    from os_mech import Assembly

    folder = HERE / "cases" / key
    source = read(folder / "assembly.json")
    ref = read(folder / "reference.json")
    scene = Assembly(source)
    result = {"description": ref["design"]}
    for stage, function, args in (
        ("cad", check_cad, (key, scene, ref, destination)),
        ("operations", check_operations, (key, folder, destination, scene, source, ref)),
        ("light", check_light, (key, folder, destination, scene, source, ref, live)),
    ):
        print(json.dumps({"case": key, "running": stage}), flush=True)
        result[stage] = function(*args)
    require(source == read(folder / "assembly.json"), "Changed the source design in memory")
    return result


def totals(cases):
    values = [case["cad"] for case in cases.values()]
    counts = {
        name: sum(row[name] for row in values)
        for name in ("instances", "products", "pairs", "contacts", "axial_profiles", "pole_events")
    }
    trials = [(name, row) for case in cases.values() for name, row in case["light"].items()]
    counts["regular_paths"] = sum(
        row["design"]["paths"] for name, row in trials if name.endswith("/paths")
    )
    counts["targeted_paths"] = sum(
        row["design"]["paths"] for name, row in trials if name.endswith("/targets")
    )
    counts["segments"] = sum(row["design"]["segments"] for _, row in trials)
    counts["blocked_in_controls"] = sum(row["control"]["by_path"]["blocked"] for _, row in trials)
    seats = [r["operations"]["cover"] for r in cases.values() if "cover" in r["operations"]]
    counts["cover_pairs_per_direction"] = sum(r["pairs_per_direction"] for r in seats)
    counts["seats_per_direction"] = sum(r["seats_per_direction"] for r in seats)
    counts["driver_trials"] = sum(len(r["operations"].get("drivers", {})) for r in cases.values())
    replays = [row["replay"] for _, row in trials if row["replay"] is not None]
    if replays:
        counts["max_vertex_error_mm"] = max(r["max_error_mm"] for r in replays)
        counts["vertices"] = sum(r["vertices"] for r in replays)
        counts["direct_packets"] = sum(len(r["handoffs"]) for r in replays)
        counts["direct_paths"] = sum(p["paths"] for r in replays for p in r["handoffs"])
        counts["producer_exclusions"] = sum(p["excluded"] for r in replays for p in r["handoffs"])
    return counts


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "--out", type=Path, required=True, help="New directory for STEP and JSON evidence"
    )
    parser.add_argument(
        "--case", choices=CASES, action="append", help="Run one case, repeat for a set"
    )
    parser.add_argument("--kit-source", action="store_true", help="Use kit/src from this checkout")
    parser.add_argument(
        "--optics",
        action="store_true",
        help="Recompute optical launches with installed optical packages",
    )
    args = parser.parse_args()
    selected = args.case or CASES
    if len(set(selected)) != len(selected):
        parser.error("Each case can run once per output directory")
    out = args.out.resolve()
    if out == HERE or HERE in out.parents:
        parser.error("Keep generated evidence outside the fixture directory")
    if args.kit_source:
        kit = HERE.parents[1] / "kit" / "src"
        if not (kit / "os_mech_kit" / "__init__.py").is_file():
            parser.error("Cannot find kit/src in this checkout")
        sys.path.insert(0, str(kit))
    import os_mech_kit

    manifest_id = verify_inputs()
    dependencies = ["os-mech", "cadquery-ocp-novtk"]
    if args.optics:
        dependencies.extend(("os-optics", "os-optics-kit"))
    versions = {name: version(name) for name in dependencies}
    versions.update({"python": platform.python_version(), "os-mech-kit": os_mech_kit.__version__})
    if out.exists():
        parser.error("Choose a new output directory")
    out.mkdir(parents=True)
    cases, failures = {}, {}
    for key in selected:
        start = time.monotonic()
        try:
            record = run_case(key, out / key, args.optics)
        except Exception as exc:
            failures[key] = {"type": type(exc).__name__, "message": str(exc)}
            traceback.print_exc()
            continue
        cases[key] = {**record, "elapsed_s": round(time.monotonic() - start, 3)}
        print(json.dumps({"passed": key, "elapsed_s": cases[key]["elapsed_s"]}), flush=True)
    summary = totals(cases)
    status = "fail" if failures else "pass"
    write(
        out / "report.json",
        {
            "schema": "os-mech/optomechanical-flight/1",
            "status": status,
            "manifest_sha256": manifest_id,
            "versions": versions,
            "optical_replay": args.optics,
            "kit_source": args.kit_source,
            "selected": selected,
            "cases": cases,
            "failures": failures,
            "totals": summary,
        },
    )
    print(json.dumps({"status": status, "failures": failures, "totals": summary}), flush=True)
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
