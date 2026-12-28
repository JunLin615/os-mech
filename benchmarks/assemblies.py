"""Measure scaled scenes and assert cached, cold and geometric agreement.

Run from an installed wheel or a synced checkout. Wall times are evidence for
this run, never release gates.
"""

import argparse
import json
import math
import platform
from pathlib import Path
from statistics import median
from time import perf_counter

from os_mech import DesignSession, capabilities, evaluate, loads

ROOT = Path(__file__).resolve().parents[1]


def frame(x, y, z=0):
    return dict(origin=[x, y, z], x=[1, 0, 0], z=[0, 0, 1])


def lattice(n):
    k = math.ceil(math.sqrt(n))
    p = dict(
        schema="os-mech/design/1",
        units="mm",
        result="block",
        features=[dict(id="block", op="box", origin=[-1, -1, -1], size=[2, 2, 2])],
    )
    instances = [
        dict(id=f"unit-{i}", part="unit", frame=frame(6 * (i % k), 6 * (i // k))) for i in range(n)
    ]
    instances[0]["joint"] = {"type": "prismatic", "axis": [1, 0, 0], "limits": [0, 8], "value": 0}
    return dict(schema="os-mech/assembly/1", units="mm", parts={"unit": p}, instances=instances)


def nested(n):
    case = loads((ROOT / "examples/barrel.json").read_text(encoding="utf8"))
    original = case["instances"]
    case["instances"] = []
    k = math.ceil(math.sqrt(n))
    for i in range(n):
        for spec in original:
            node = dict(
                spec, id=spec["id"] + "-" + str(i), frame=frame(48 * (i % k), 48 * (i // k))
            )
            if i and spec["id"] == "ring":
                node.pop("joint")
                node["frame"]["origin"][2] = 8
            case["instances"].append(node)
    return case


def sample(document, joint, target, expected, state, count, session, repeats):
    check = dict(
        schema="os-mech/audit/1",
        units="mm",
        minimum_mm=0.25,
        paths=[dict(id="move", start={joint: state}, end={joint: target}, segments=4, refine=6)],
    )
    start = perf_counter()
    original = evaluate(document, check)
    cold = perf_counter() - start
    times = []
    for _ in range(repeats):
        start = perf_counter()
        cached, ev = session.evaluate(document, check)
        times.append(perf_counter() - start)
        if cached != original:
            raise AssertionError("Report differs after reuse")
    if original["status"] != expected:
        raise AssertionError((expected, original["status"]))
    static, path = original["checks"][:2]
    instances = len(document["instances"])
    for item in (static, path):
        if item["pair_count"] != instances * (instances - 1) // 2 or not item["complete"]:
            raise AssertionError(item)
    if path["stationary_pairs"] != count or path["moving_instances"] != 1:
        raise AssertionError(path)
    if expected == "fail" and not any(w.get("reason") == "interference" for w in path["witnesses"]):
        raise AssertionError("Missed the designed obstruction")
    return {
        "occurrences": instances,
        "status": original["status"],
        "subject_id": original["subject_id"],
        "policy_id": original["requirements_id"],
        "pairs": path["pair_count"],
        "static_exact": static["narrow_count"],
        "moving_exact": path["narrow_count"] - count,
        "stationary_exact": count,
        "path_culled": path["culled_count"],
        "feature_hits": ev["reused"],
        "published": ev["published"],
        "cold_s": cold,
        "session_s": times,
        "session_median_s": median(times),
    }


def plate_family(repeats):
    """Change one bore while all other variants and fixed features stay untouched."""
    parts, instances = {}, []
    for i in range(12):
        key = f"plate-{i}"
        part = loads((ROOT / "examples/plate.json").read_text(encoding="utf8"))
        part["parameters"]["bore"] = {"$": "opening"} if not i else 10 + i / 10
        parts[key] = part
        instances.append(dict(id=key, part=key, frame=frame(i * 75, 0)))
    project = dict(
        schema="os-mech/project/1",
        units="mm",
        parameters={"opening": 12},
        model=dict(schema="os-mech/assembly/1", units="mm", parts=parts, instances=instances),
    )
    policy = dict(
        schema="os-mech/audit/1", units="mm", minimum_mm=2, screen={"sample_walls": False}
    )
    session = DesignSession()
    session.evaluate(project, policy)
    full, warm = [], []
    for i in range(repeats):
        value = {"opening": 12 + 0.05 * (i + 1)}
        start = perf_counter()
        original = evaluate(project, policy, overrides=value)
        full.append(perf_counter() - start)
        start = perf_counter()
        cached, stats = session.evaluate(project, policy, overrides=value)
        warm.append(perf_counter() - start)
        if (
            original != cached
            or original["status"] != "pass"
            or stats["built"] != 6
            or stats["reused"] != 126
        ):
            raise AssertionError("Unchanged controls and dependent booleans must be distinguished")
    return {
        "definitions": len(parts),
        "cold_s": full,
        "session_s": warm,
        "feature_hits": stats["reused"],
        "feature_builds": stats["built"],
        "median_speedup": median(full) / median(warm),
    }


def benchmark(size, nested_count, repeats):
    if size < 2 or nested_count < 1 or repeats < 1:
        raise ValueError("Need at least two blocks, one nested pair and one repetition")
    blocks = lattice(size)
    units = nested(nested_count)
    # Warm the OCCT loader without contributing geometry to either cache.
    evaluate(lattice(2))
    rows = []
    for source, joint, rest, clear, blocked, stationary in [
        (blocks, "unit-0", 0, 2, 7, 0),
        (units, "ring-0", 8, -4, 24, nested_count - 1),
    ]:
        session = DesignSession()
        for target, expect in [(clear, "pass"), (blocked, "fail")]:
            rows.append(sample(source, joint, target, expect, rest, stationary, session, repeats))
    return {
        "versions": capabilities()["versions"],
        "python": platform.python_version(),
        "platform": platform.system(),
        "rows": rows,
        "plate_family": plate_family(repeats),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--size", type=int, default=2000)
    parser.add_argument("--nested", type=int, default=16)
    parser.add_argument("--repeats", type=int, default=2)
    args = parser.parse_args()
    print(json.dumps(benchmark(args.size, args.nested, args.repeats), allow_nan=False, indent=2))
