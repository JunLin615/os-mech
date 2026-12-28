"""Grade frozen OS Mech exports and seven targeted geometric controls offline."""

import argparse
import json
import sys
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

# Isolated Python omits the script directory. Load only the evaluator's modules.
HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import make_stock  # noqa: E402
import OCP  # noqa: E402
from oracle import enclosure, evidence, grip, optics, stock  # noqa: E402
from oracle.geometry import AREA, EPS, VOL, Invalid, Uncertain, bounds, read_step, volume  # noqa: E402
from oracle.rebuild import digest, document, order, read, side_files, verify_model  # noqa: E402
from oracle.report import Report  # noqa: E402

from os_mech import KernelError, ModelError  # noqa: E402


@dataclass(frozen=True)
class Case:
    count: int
    measure: Callable
    mutate: Callable
    target: tuple
    invariants: tuple
    sources: tuple = ()


CASES = {
    "offset-barrel": Case(
        3,
        optics.offset_barrel,
        optics.larger_ring,
        ("front_barrel",),
        ("front_window", "rear_blocked", "axially_uniform"),
    ),
    "fixture-bridge": Case(
        1,
        stock.fixture_bridge,
        stock.displaced_key,
        ("far_key_sides",),
        ("volume_mm3", "near_land", "far_land", "far_key_tip_mm"),
        ("near", "far"),
    ),
    "tilt-cell": Case(
        2,
        optics.tilt_cell,
        optics.smaller_deck,
        ("beam_fork_-15", "beam_fork_15", "fixed_beam_interval_mm"),
        ("beam_fork_0", "mechanical_interval_mm"),
    ),
    "gasket-case": Case(
        3,
        enclosure.gasket_case,
        enclosure.slot_in_base,
        ("inner_land_missing_mm3", "groove_floor_missing_mm3", "underseal_stock_mm3"),
        ("squeeze", "volume_change_mm3", "seal_to_lid"),
    ),
    "parallel-grip": Case(
        4,
        grip.parallel_grip,
        grip.unrelieved,
        ("right_sensor_stroke", "right_sensor_32"),
        ("right_sensor_44", "right_sensor_20", "left_sensor_stroke", "half_turn"),
    ),
    "duct-bracket": Case(
        1,
        enclosure.duct_bracket,
        enclosure.raised_port,
        ("run",),
        ("volume_mm3", "air", "rise", "bend"),
    ),
    "step-rework": Case(
        1,
        stock.step_rework,
        stock.reversed_recess,
        ("upper_recess", "recess_floor_mm2"),
        ("removed_mm3", "world_bounds_mm", "raised_boss_and_bore", "open_corner"),
        ("donor",),
    ),
}


def fixtures(r, root, names):
    bodies, hashes = {}, {}
    if not names:
        return bodies, hashes
    records = document(read(root / "evidence.json"))["files"]
    references = dict(make_stock.make_solids())
    for name in names:
        file = name + ".step"
        data = read(root / file)
        if records[file]["sha256"] != digest(data):
            raise Uncertain(f"Issue digest mismatch for {file}")
        make_stock.verify(file, data)
        (body,) = read_step(data, 1)
        if not r.same(name + "_issued_stock", body, references[file]):
            raise Uncertain(f"Issue material mismatch for {file}")
        bodies[name] = body
        hashes[name] = digest(data)
    return bodies, hashes


def control(case, data, fixtures, nominal):
    """Re-import separately and re-run exactly the same geometric checks.

    The mutation has to produce a fresh failure of each targeted physical
    criterion while preserving the specified distractions. A reader error,
    dimension mismatch alone or an already failing baseline earns no credit.
    """
    r = Report()
    result = {
        "mutation": case.mutate.__name__,
        "target": case.target,
        "invariants": case.invariants,
        "checks": r.checks,
        "rejected": False,
    }
    try:
        parts = case.mutate(order(read_step(data, case.count)))
        case.measure(r, parts, fixtures)
        result["rejected"] = (
            all(
                nominal.checks.get(k, {}).get("status") == "pass"
                for k in case.target + case.invariants
            )
            and all(r.checks.get(k, {}).get("status") == "fail" for k in case.target)
            and all(r.checks.get(k, {}).get("status") == "pass" for k in case.invariants)
        )
    except Exception as exc:
        r.record("measurement", None, reason=f"{type(exc).__name__}: {exc}")
    return result


def grade(name, root, stock_root):
    case = CASES[name]
    folder = root / name
    r = Report()
    item = {"checks": r.checks, "control": {"rejected": False}, "hashes": {}}
    phase = "stock"
    try:
        bodies, issued = fixtures(r, stock_root, case.sources)
        item["issued_sha256"] = issued
        phase = "neutral_import"
        data = read(folder / "result.step")
        item["hashes"]["result.step"] = digest(data)
        parts = order(read_step(data, case.count))
        r.record(
            phase,
            True,
            units="mm",
            solids=len(parts),
            bodies=[{"bounds_mm": bounds(b), "volume_mm3": volume(b)} for b in parts],
        )
        phase = "supporting_geometry"
        side_files(r, name, folder, parts, bodies)
        phase = "physical_checks"
        case.measure(r, parts, bodies)
        item["control"] = control(case, data, bodies, r)
        phase = "model"
        source = read(folder / "design.json")
        item["hashes"]["design.json"] = digest(source)
        verify_model(r, name, folder, document(source), parts, bodies)
        phase = "evidence"
        proof = read(folder / "evidence.json")
        item["hashes"]["evidence.json"] = digest(proof)
        evidence.review(r, name, parts, document(proof), issued, digest(data))
    except (Invalid, ModelError, KernelError, UnicodeError) as exc:
        r.record(
            phase + "_error",
            None if phase == "stock" else False,
            reason=f"{type(exc).__name__}: {exc}",
        )
    except Exception as exc:
        # A failed native measurement or absent evidence cannot certify fit.
        r.record(phase + "_error", None, reason=f"{type(exc).__name__}: {exc}")
    item["status"] = r.status
    return item


def evaluate(results, stock_root, ids):
    cases = {name: grade(name, results, stock_root) for name in ids}
    states = [item["status"] for item in cases.values()]
    detected = sum(item["control"]["rejected"] for item in cases.values())
    summary = dict(
        total=len(cases),
        passed=states.count("pass"),
        failed=states.count("fail"),
        unresolved=states.count("unresolved"),
        controls_rejected=detected,
        controls_total=len(cases),
    )
    return {
        "schema": "os-mech/agent-exam-report/1",
        "ocp": OCP.__version__,
        "passed": bool(cases) and summary["passed"] == detected == len(cases),
        "summary": summary,
        "cases": cases,
        "tolerances": {"mm": EPS, "mm2": AREA, "mm3": VOL, "rounded_evidence": 0.001},
        "scope": "Nominal geometry, editable replay, selected numerical claims and control sensitivity. Review the solver source and narrative separately.",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--results", type=Path, required=True, help="Parent of the seven case directories"
    )
    parser.add_argument(
        "--stock", type=Path, required=True, help="Custodian directory made with make_stock.py"
    )
    parser.add_argument("--out", type=Path, required=True, help="New JSON file")
    parser.add_argument(
        "--case",
        action="append",
        choices=CASES,
        help="Limit to one case. Repeat to select several.",
    )
    args = parser.parse_args()
    if args.out.exists() or args.out.is_symlink():
        parser.error("Choose a new output path")
    report = evaluate(args.results, args.stock, args.case or CASES)
    data = json.dumps(report, indent=2, ensure_ascii=True, allow_nan=False)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x", encoding="ascii", newline="\n") as stream:
        stream.write(data + "\n")
    print(json.dumps(report["summary"]))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
