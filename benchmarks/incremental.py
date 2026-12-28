"""Compare full and incremental plate builds against fixed analytic checks."""

import argparse
import json
import math
import platform
from pathlib import Path
from statistics import median
from time import perf_counter_ns

from os_mech import KernelError, capabilities, loads
from os_mech.cache import FeatureCache

SIZE = (120, 90, 6)
PITCH = (18, 14)
FIXED_RADIUS = 1.5
SHAFT_RADIUS = 10.5
MINIMUM = 0.5
CRITERIA = "sha256:ea9ba521ed88f0c4019d96548a06ad8f59f13093fa063c4b9a3b85e2eb5fa2e0"
CASES = (
    ("larger", 11.5),
    ("interference", 10.0),
    ("short_gap", 10.8),
    ("empty_cut", 100.0),
    ("recovery", 11.5),
    ("boundary", 11.0),
)


def _plate(grid: int) -> dict:
    width, depth, height = SIZE
    stock = {"id": "stock", "op": "box", "origin": [-width / 2, -depth / 2, 0], "size": SIZE}
    features = [stock]
    indices = range(-(grid // 2), grid // 2 + 1)
    holes = [(i * PITCH[0], j * PITCH[1]) for i in indices for j in indices if i or j]
    # Keep the variable cut last so the whole fixed pattern is reusable.
    for n, (x, y) in enumerate([*holes, (0, 0)]):
        center = n == len(holes)
        tool = {
            "id": "center" if center else f"drill{n}",
            "op": "cylinder",
            "origin": [x, y, -1],
            "height": height + 2,
            "radius": "$bore" if center else FIXED_RADIUS,
        }
        cut = {
            "id": "plate" if center else f"cut{n}",
            "op": "cut",
            "left": features[-1]["id"],
            "right": tool["id"],
        }
        features.extend([tool, cut])
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "parameters": {"bore": 11.0},
        "features": features,
        "result": "plate",
    }


def _analytic(grid: int, radius: float) -> dict:
    width, depth, height = SIZE
    if radius > math.hypot(width, depth) / 2:
        return {"status": "error", "code": "solid_count", "feature": "plate"}
    area = width * depth - math.pi * ((grid**2 - 1) * FIXED_RADIUS**2 + radius**2)
    gap = max(0, radius - SHAFT_RADIUS)
    overlap = height * math.pi * max(0, SHAFT_RADIUS**2 - radius**2)
    reason = "interference" if overlap else "insufficient_gap" if gap < MINIMUM else "clear"
    return {
        "status": "pass" if reason == "clear" else "fail",
        "reason": reason,
        "volume_mm3": height * area,
        "gap_mm": gap,
        "interference_mm3": overlap,
    }


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def _trial(cache, design, criteria, radius, expected, ids, hits, warm):
    start = perf_counter_ns()
    try:
        report, stats = cache.evaluate(design, overrides={"bore": radius}, requirements=criteria)
    except KernelError as exc:
        elapsed = perf_counter_ns() - start
        error = {"status": "error", "code": exc.code, "feature": exc.feature}
        _require(error == expected, f"Unexpected kernel failure at R{radius}: {error}")
        return elapsed, None, error
    elapsed = perf_counter_ns() - start

    label = f"{'warm' if warm else 'cold'} R{radius}"
    _require(expected["status"] != "error", f"{label} unexpectedly returned a solid")
    _require(report["requirements_id"] == CRITERIA, f"{label} changed the shaft criteria")
    _require(report["parameters"] == {"bore": radius}, f"{label} used the wrong radius")
    _require(report["result"] == "plate", f"{label} returned the wrong feature")
    (check,) = report["checks"]
    _require(check["minimum_mm"] == MINIMUM, f"{label} minimum")
    _require(report["status"] == check["status"] == expected["status"], f"{label} verdict")
    _require(check["reason"] == expected["reason"], f"{label} reason")
    measured = {
        "volume_mm3": report["volume_mm3"],
        "gap_mm": check["gap_mm"],
        "interference_mm3": check["interference_mm3"],
    }
    for key, value in measured.items():
        tolerance = 1e-8 if key == "gap_mm" else 1e-6
        _require(
            abs(value - expected[key]) <= tolerance, f"{label} {key}: {value} vs {expected[key]}"
        )
    if expected["interference_mm3"]:
        _require(check["nearest_mm"] is None, f"{label} unexpected nearest points")
    else:
        distance = math.dist(*check["nearest_mm"])
        _require(abs(distance - expected["gap_mm"]) <= 1e-8, f"{label} nearest points")
    _require(stats["reused"] == ids[:hits], f"{label} unexpected reuse")
    _require(stats["built"] == ids[hits:], f"{label} unexpected rebuild")
    _require(stats["entries"] == (len(ids) if warm else 0), f"{label} cache size")
    evidence = {
        "status": report["status"],
        "reason": check["reason"],
        **measured,
        "reused": len(stats["reused"]),
        "built": len(stats["built"]),
        "entries": stats["entries"],
    }
    return elapsed, report["design_id"], evidence


def _times(samples: list[int]) -> dict:
    return {
        "samples": len(samples),
        "total_ms": round(sum(samples) / 1e6, 3),
        "p50_ms": round(median(samples) / 1e6, 3),
        "p95_ms": round(sorted(samples)[math.ceil(0.95 * len(samples)) - 1] / 1e6, 3),
    }


def benchmark(grid: int, rounds: int) -> dict:
    _require(grid in (3, 5, 7) and rounds > 0, "Expected grid 3, 5 or 7 and positive rounds")
    design = _plate(grid)
    fixture = Path(__file__).resolve().parent / "m0" / "shaft.json"
    criteria = loads(fixture.read_text(encoding="utf-8"))
    ids = [f["id"] for f in design["features"]]
    modes = {"cold": FeatureCache(0), "warm": FeatureCache(len(ids))}
    timings = {mode: [] for mode in modes}
    by_case = {case: {mode: [] for mode in modes} for case, _ in CASES}
    identities, prime, cases = {}, {}, {}

    def run(mode, radius, hits):
        elapsed, identity, evidence = _trial(
            modes[mode],
            design,
            criteria,
            radius,
            _analytic(grid, radius),
            ids,
            hits if mode == "warm" else 0,
            mode == "warm",
        )
        _require(
            identity == identities.setdefault(radius, identity), f"Design ID drift at R{radius}"
        )
        return elapsed, evidence

    # First import and cache population are reported separately from steady-state calls.
    for mode in modes:
        elapsed, _ = run(mode, 11.0, 0)
        prime[mode] = round(elapsed / 1e6, 3)
    for index in range(rounds):
        for case, radius in CASES:
            expected = _analytic(grid, radius)
            row = cases.setdefault(case, {"radius_mm": radius, "expected": expected})
            hits = len(ids) if case == "recovery" else len(ids) - 2
            for mode in reversed(modes) if index % 2 else modes:
                elapsed, evidence = run(mode, radius, hits)
                by_case[case][mode].append(elapsed)
                row[mode] = evidence
                if expected["status"] != "error":
                    timings[mode].append(elapsed)
            row["design_id"] = identities[radius]
    for case, row in cases.items():
        for mode in modes:
            row[mode]["timing"] = _times(by_case[case][mode])
    _require(len(set(identities.values())) == len(identities), "Two radii share a design ID")
    return {
        "matched": True,
        "environment": {
            "python": platform.python_version(),
            "implementation": platform.python_implementation(),
            "system": platform.system(),
            "machine": platform.machine(),
            "versions": capabilities()["versions"],
        },
        "rounds": rounds,
        "plate": {
            "size_mm": SIZE,
            "pitch_mm": PITCH,
            "grid": grid,
            "fixed_holes": grid**2 - 1,
            "fixed_radius_mm": FIXED_RADIUS,
            "features": len(ids),
        },
        "requirements_id": CRITERIA,
        "prime_ms": prime,
        "completed_reports": {mode: _times(samples) for mode, samples in timings.items()},
        "cases": cases,
    }


def main() -> int:
    cli = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    cli.add_argument("--grid", type=int, choices=(3, 5, 7), default=7)
    cli.add_argument("--rounds", type=int, default=1)
    args = cli.parse_args()
    if args.rounds < 1:
        cli.error("--rounds must be positive")
    try:
        result = benchmark(args.grid, args.rounds)
    except (OSError, ValueError, KeyError, TypeError, KernelError) as exc:
        result = {"matched": False, "error": {"kind": type(exc).__name__, "message": str(exc)}}
    print(json.dumps(result, allow_nan=False))
    return 0 if result["matched"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
