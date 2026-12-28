"""Rebuild seven original mechanical assemblies and three independent follow-ups."""

import argparse
import hashlib
import importlib
import json
import math
import sys
import time
import traceback
from copy import deepcopy
from pathlib import Path

import os_mech as mech

HERE = Path(__file__).resolve().parent
ORIGINALS = {
    "reducer": ("gear_checks", "mesh_contact", "stack_checks"),
    "indexer": ("gear_checks", "operation_checks"),
    "toggle": ("flex_checks", "datum_checks", "operation_checks"),
    "carriage": ("drive_checks", "service_checks", "datum_checks", "station_checks"),
    "chassis": ("drive_checks", "service_checks", "stack_checks"),
    "valve": ("drive_checks", "flow_checks"),
    "snap": ("flex_checks", "station_checks", "release_checks"),
}
FOLLOW_UPS = {
    "indexer_robust": ("gear_checks",),
    "snap_robust": ("flex_checks", "release_checks"),
    "interlock": ("flex_checks", "station_checks", "release_checks"),
}
CASES = {**{k: ("land_checks", *v) for k, v in ORIGINALS.items()}, **FOLLOW_UPS}


def digest(data):
    canonical = json.dumps(
        data, sort_keys=True, ensure_ascii=False, separators=(",", ":"), allow_nan=False
    )
    return hashlib.sha256(canonical.encode()).hexdigest()


def _read(path):
    return mech.loads(path.read_text(encoding="utf-8"))


def manifest():
    doc = _read(HERE / "manifest.json")
    if doc["schema"] != "os-mech/machine-fixtures/1" or set(doc["cases"]) != set(CASES):
        raise ValueError("Incomplete machine manifest")
    for key, row in doc["cases"].items():
        if row["class"] != ("original" if key in ORIGINALS else "follow_up"):
            raise ValueError(f"Wrong case class for {key}")
    return doc


def load_case(key, entry):
    folder = HERE / "inputs" / key
    paths = {p.relative_to(folder).as_posix(): p for p in folder.rglob("*.json")}
    if paths.keys() != entry["sha256"].keys():
        raise ValueError(f"Fixture set changed for {key}")
    data = {}
    for name, path in paths.items():
        value = _read(path)
        if digest(value) != entry["sha256"][name]:
            raise ValueError(f"Changed fixture {key}/{name}")
        data[name] = value
    assembly = data["assembly.json"]
    ref = data["reference.json"]
    if (
        len(assembly["instances"]) != entry["occurrences"]
        or len(assembly["parts"]) != entry["definitions"]
        or len(ref["contacts"]) != entry["contacts"]
        or len(ref["bom"]) != entry["occurrences"]
    ):
        raise ValueError(f"Fixture dimensions changed for {key}")
    return data


def _write(path, data):
    text = json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)
    with path.open("x", encoding="utf-8", newline="\n") as file:
        file.write(text + "\n")


def run_case(key, entry, out):
    start = time.monotonic()
    print(f"{key}  rebuilding nominal assembly and STEP", flush=True)
    data = load_case(key, entry)
    used = set()

    def read(name):
        used.add(name)
        return deepcopy(data[name])

    out.mkdir()
    handoff = importlib.import_module("handoff")
    base = handoff.check(read("assembly.json"), read("reference.json"), out)
    _write(out / "handoff.json", base)
    checks = {}
    for module in CASES[key]:
        print(f"{key}  {module}", flush=True)
        helper = importlib.import_module(module)
        doc = read("assembly.json")
        result = helper.check(key, doc, read)
        if not isinstance(result, dict) or not result or result.get("status", "pass") != "pass":
            raise ValueError(f"{key} {module} did not confirm its controls")
        if doc != data["assembly.json"]:
            raise ValueError(f"{key} {module} modified the assembly")
        _write(out / f"{module}.json", result)
        checks[module] = digest(result)
    if used != data.keys():
        raise ValueError(f"Unmeasured {key} inputs {sorted(data.keys() - used)}")
    return dict(
        status="pass",
        classification=entry["class"],
        seconds=round(time.monotonic() - start, 2),
        input_files=len(data),
        checks=checks,
        **base,
    )


def totals(results):
    all_rows = [r for r in results.values() if r["status"] == "pass"]
    counts = {
        key: sum(r[key] for r in all_rows)
        for key in ("input_files", "occurrences", "definitions", "pairs", "contacts", "nearby_gaps")
    }
    return dict(
        passed=len(all_rows),
        failed=len(results) - len(all_rows),
        controls=sum(len(r["checks"]) for r in all_rows),
        **counts,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--out", required=True, type=Path, help="New directory for STEP and JSON")
    parser.add_argument(
        "--case", choices=tuple(CASES), action="append", help="Repeat to select a subset"
    )
    parser.add_argument("--kit-source", action="store_true", help="Use kit/src from this checkout")
    args = parser.parse_args()
    selected = args.case or list(CASES)
    if len(selected) != len(set(selected)):
        parser.error("Choose each case once")
    path = args.out.resolve()
    if path == HERE or HERE in path.parents or path.exists():
        parser.error("Use a fresh output directory outside the fixtures")
    if args.kit_source:
        kit = HERE.parents[1] / "kit" / "src"
        if not (kit / "os_mech_kit" / "__init__.py").is_file():
            parser.error("Cannot find kit/src in this checkout")
        sys.path.insert(0, str(kit))
    # Only the fixed module registry above selects Python code.
    sys.path.insert(0, str(HERE))
    import os_mech_kit

    info = manifest()
    path.mkdir(parents=True)
    results = {}
    for key in selected:
        try:
            results[key] = run_case(key, info["cases"][key], path / key)
        except Exception as exc:
            results[key] = dict(status="fail", message=str(exc), error=type(exc).__name__)
            traceback.print_exc()
    total = totals(results)
    full = set(selected) == set(CASES)
    if full and not total["failed"]:
        if total["pairs"] != sum(
            math.comb(row["occurrences"], 2) for row in info["cases"].values()
        ):
            raise ValueError("Incomplete pair coverage")
    report = {
        "schema": "os-mech/machine-flight/1",
        "units": "mm",
        "manifest_id": digest(info),
        "versions": mech.capabilities()["versions"],
        "kit": os_mech_kit.__version__,
        "kit_source": args.kit_source,
        "full_suite": full,
        "cases": results,
        "totals": total,
        "status": "fail" if total["failed"] else "pass",
    }
    _write(path / "report.json", report)
    print(json.dumps(total, allow_nan=False), flush=True)
    return int(bool(total["failed"]))


if __name__ == "__main__":
    raise SystemExit(main())
