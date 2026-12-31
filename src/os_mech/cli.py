"""The CLI writes exactly one JSON document to stdout for each operation."""

import argparse
import json
import sys
from pathlib import Path

from . import KernelError, ModelError, WorkerError, build, capabilities, loads
from .tasks import verdict

EXIT = {"pass": 0, "not_run": 0, "ok": 0, "empty": 0, "fail": 1, "error": 2, "unknown": 3}


class _UsageError(ValueError):
    pass


class _Parser(argparse.ArgumentParser):
    def error(self, message: str) -> None:
        raise _UsageError(message)


class _Once(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        if getattr(namespace, self.dest) is not None:
            raise _UsageError(f"Supply {option_string} only once")
        setattr(namespace, self.dest, values)


def _read(path: str) -> dict:
    data = sys.stdin.buffer.read() if path == "-" else Path(path).read_bytes()
    document = loads(data.decode("utf-8-sig"))
    if not isinstance(document, dict):
        raise _UsageError(f"{path} must contain a JSON object")
    return document


def _overrides(items: list[str], option: str = "--set") -> dict:
    values = {}
    for item in items:
        name, sep, value = item.rpartition("=")
        if not sep or not name or name in values:
            raise _UsageError(f"Use {option} NAME=NUMBER once per name")
        values[name] = loads(value)
    return values


def _parse(argv: list[str] | None) -> argparse.Namespace:
    parser = _Parser(
        prog="os-mech",
        description="Headless mechanical design and verification",
        epilog="Read the bundled agent skill with 'os-mech kit guide skill'.",
    )
    actions = parser.add_subparsers(dest="action", required=True)
    actions.add_parser("capabilities", help="List operations, units, versions and kit commands")
    actions.add_parser("kit", help="Use the bundled hardware and manufacturing tools")
    actions.add_parser("describe", help="Show a task or a feature recipe").add_argument("op")
    actions.add_parser("guide", help="Read a bundled guide").add_argument("topic")
    sample = actions.add_parser(
        "example", help="Print a feature design, runnable task or bundled JSON", allow_abbrev=False
    )
    sample.add_argument("name")
    transfer = actions.add_parser(
        "import", help="Import STEP or BREP as an editable document", allow_abbrev=False
    )
    transfer.add_argument("source", help="Binary source file, or - for stdin")
    transfer.add_argument("--format", choices=["step", "brep"], action=_Once)
    transfer.add_argument(
        "--units", action=_Once, help="Required for BREP, source assertion for STEP"
    )
    transfer.add_argument("--repair", action="store_true")
    transfer.add_argument("--timeout-s", type=float, action=_Once)
    task = actions.add_parser("task", help="Run a JSON task or workflow", allow_abbrev=False)
    task.add_argument("--timeout-s", type=float, action=_Once)
    task.add_argument("--max-output-bytes", type=int, action=_Once)
    task.add_argument("--in-process", action="store_true", help="Disable task subprocess limits")
    audit = actions.add_parser(
        "audit", help="Check nominal geometry against an independent audit", allow_abbrev=False
    )
    compile_action = actions.add_parser(
        "compile", help="Bind a parametric project", allow_abbrev=False
    )
    explain = actions.add_parser(
        "explain", help="List upstream drivers of a model", allow_abbrev=False
    )
    solve = actions.add_parser(
        "solve", help="Solve a constrained sketch or linkage", allow_abbrev=False
    )
    for command in (sample, transfer, task, audit, compile_action, explain, solve):
        command.add_argument("--out", type=Path, action=_Once, help="Write a new JSON file")
    run = actions.add_parser(
        "run", help="Build a design and optionally check or export it", allow_abbrev=False
    )
    inspect = actions.add_parser("inspect", help="Describe faces and bounds", allow_abbrev=False)
    diff = actions.add_parser("diff", help="Compare two revisions", allow_abbrev=False)
    assembly = actions.add_parser(
        "assembly", help="Place an assembly and check motion", allow_abbrev=False
    )
    for name, help_text in (
        ("paths", "Check finite paths against designated obstacles"),
        ("probes", "Measure world segments on selected occurrences"),
        ("gauges", "Check temporary solids against posed targets"),
        ("group-motion", "Check insertion or removal of a rigid group"),
        ("contacts", "Verify required pairs and local bearing patches"),
        ("intervals", "Measure directed material spans and gaps"),
        ("service", "Check a staged assembly or removal plan"),
        ("stations", "Measure named poses, follower shapes and tooling"),
        ("operating-envelope", "Cross drive coordinates with manufacturing deviations"),
    ):
        query = actions.add_parser(name, help=help_text, allow_abbrev=False)
        query.add_argument("design", help="Model JSON file, or - for stdin")
        query.add_argument("request", help="Query JSON file, or - for stdin")
        if name != "stations":
            query.add_argument("--position", action="append", metavar="INSTANCE=NUMBER", default=[])
        query.add_argument("--out", type=Path, action=_Once, help="Write a new JSON file")
        if name in ("probes", "paths", "gauges"):
            query.add_argument("--no-accelerate", action="store_true")
        if name == "operating-envelope":
            query.add_argument("--requirements", action=_Once, required=True, help="Fixed checks")
            query.add_argument("--set", action="append", metavar="NAME=NUMBER", default=[])
        if name == "probes":
            query.add_argument("--instance", action="append", help="Select a target by ID")
        if name == "paths":
            query.add_argument("--roles", action=_Once, required=True, help="Instance role map")
    batch = actions.add_parser("batch", help="Evaluate parameter candidates", allow_abbrev=False)
    batch.add_argument(
        "--out",
        type=Path,
        action=_Once,
        help="Write full reports to a new file and return a summary",
    )
    batch.add_argument(
        "--in-process", action="store_true", help="Run in this process without a watchdog"
    )
    capacity = batch.add_mutually_exclusive_group()
    capacity.add_argument("--max-features", type=int, action=_Once, help="Retained feature count")
    capacity.add_argument("--cold", action="store_true", help="Rebuild each candidate from scratch")
    batch.add_argument(
        "--timeout-s", type=float, action=_Once, help="Deadline per isolated candidate"
    )
    batch.add_argument(
        "--max-output-bytes", type=int, action=_Once, help="Worker reply budget per candidate"
    )
    observe = actions.add_parser(
        "observe", help="Tessellate a part or assembly pose", allow_abbrev=False
    )
    observe.add_argument("--deflection-mm", type=float, action=_Once)
    observe.add_argument("--angle-deg", type=float, action=_Once)
    observe.add_argument(
        "--out", type=Path, action=_Once, help="Write a new packet file and return a summary"
    )
    pick = actions.add_parser(
        "pick", help="Requery a mesh location on exact geometry", allow_abbrev=False
    )
    pick.add_argument("--instance", action=_Once, help="Instance ID for assembly picks")
    pick.add_argument(
        "--triangle", action=_Once, required=True, type=int, help="Zero-based triangle index"
    )
    pick.add_argument(
        "--weights", action=_Once, nargs=3, type=float, required=True, metavar=("A", "B", "C")
    )
    for command in (run, assembly, observe, pick, audit):
        command.add_argument("--position", action="append", metavar="INSTANCE=NUMBER", default=[])
    section = actions.add_parser("section", help="Cut a part with a plane", allow_abbrev=False)
    plane = section.add_mutually_exclusive_group(required=True)
    plane.add_argument("--z", action=_Once, type=float, help="Plane parallel to XY, at Z in mm")
    plane.add_argument("--plane", action=_Once, help="Plane frame JSON file, or - for stdin")
    section.add_argument("--deflection-mm", action=_Once, type=float)
    probe = actions.add_parser("probe", help="Trace material along a line", allow_abbrev=False)
    axial = actions.add_parser(
        "axial-profile", help="Cross-check a local Z probe with off-axis chords", allow_abbrev=False
    )
    axial.add_argument("--radius-mm", type=float, action=_Once)
    axial.add_argument("--out", type=Path, action=_Once, help="Write a new JSON file")
    for option in ("--start", "--end"):
        probe.add_argument(
            option, nargs=3, action=_Once, required=True, type=float, metavar=("X", "Y", "Z")
        )
    for command in (
        run,
        inspect,
        diff,
        assembly,
        section,
        probe,
        axial,
        batch,
        observe,
        pick,
        task,
        audit,
        compile_action,
        explain,
        solve,
    ):
        command.add_argument("design", help="Design JSON file, or - for stdin")
    batch.add_argument("candidates", help="Candidate batch JSON file, or - for stdin")
    pick.add_argument("packet", help="Observation JSON file, or - for stdin")
    for command in (
        run,
        inspect,
        diff,
        section,
        probe,
        axial,
        observe,
        pick,
        audit,
        compile_action,
        solve,
    ):
        command.add_argument("--set", action="append", metavar="NAME=NUMBER", default=[])
    for command in (run, diff, assembly, batch, audit):
        command.add_argument(
            "--requirements", action=_Once, help="Separate requirements JSON file, or - for stdin"
        )
    diff.add_argument("after", nargs="?", help="Candidate design, defaults to the original")
    for command in (run, assembly):
        command.add_argument(
            "--step", action=_Once, type=Path, help="Write built geometry to a new STEP file"
        )
    return parser.parse_args(argv)


def _observation(args, design) -> dict:
    from . import Assembly, instantiate, observe, pick

    subject = instantiate(design, overrides=_overrides(args.set))
    if isinstance(subject, Assembly):
        pose = _overrides(args.position, "--position")
    else:
        if args.position:
            raise _UsageError("A part has no joints. Use --set to change a part parameter")
        pose = None
    if args.action == "pick":
        return pick(
            subject,
            _read(args.packet),
            instance=args.instance,
            triangle=args.triangle,
            weights=args.weights,
            positions=pose,
        )
    controls = {
        k: getattr(args, k) for k in ("deflection_mm", "angle_deg") if getattr(args, k) is not None
    }
    packet = observe(subject, positions=pose, **controls)
    if args.out is None:
        return packet
    _write_json(args.out, packet)
    return {
        **packet,
        "schema": "os-mech/observation-summary/1",
        "status": "ok",
        "path": str(args.out),
        "instances": [
            {
                "id": item["id"],
                "design_id": item["design_id"],
                "faces": len(item["faces"]),
                "vertices": len(item["vertices_mm"]),
                "triangles": len(item["triangles"]),
            }
            for item in packet["instances"]
        ],
    }


def _write_json(path: Path, document: dict) -> None:
    text = json.dumps(document, allow_nan=False, separators=(",", ":"))
    with path.open("x", encoding="utf-8") as stream:
        stream.write(text)


def _save(args, result, *, document=False):
    if args.out is None:
        return result
    if document:
        _write_json(args.out, result["document"])
        return {
            **{k: v for k, v in result.items() if k != "document"},
            "path": str(args.out),
            "document_schema": result["document"]["schema"],
        }
    _write_json(args.out, result)
    return {
        "schema": "os-mech/saved/1",
        "status": verdict(result),
        "path": str(args.out),
        "result_schema": result.get("schema"),
        "result_status": result.get("status"),
        **({"error": result["error"]} if "error" in result else {}),
    }


def _transfer(args):
    from . import import_cad

    suffix = Path(args.source).suffix.lower()
    kind = args.format or {".stp": "step", ".step": "step", ".brep": "brep"}.get(suffix)
    if kind is None:
        raise _UsageError("Use --format step or --format brep for stdin or an unknown extension")
    data = sys.stdin.buffer.read() if args.source == "-" else Path(args.source).read_bytes()
    result = import_cad(
        data,
        format=kind,
        units=args.units,
        repair=args.repair,
        timeout_s=60 if args.timeout_s is None else args.timeout_s,
    )
    return _save(args, result, document=True)


def _task(args, design):
    from . import isolated_task, run_task

    controls = {
        k: getattr(args, k)
        for k in ("timeout_s", "max_output_bytes")
        if getattr(args, k) is not None
    }
    if args.in_process and controls:
        raise _UsageError("Task limits require a separate process")
    result = run_task(design) if args.in_process else isolated_task(design, **controls)
    return _save(args, result)


def _batch(args, design, requirements) -> dict:
    from . import evaluate_batch

    capacity = 256 if args.max_features is None else args.max_features
    report = evaluate_batch(
        design,
        _read(args.candidates),
        requirements=requirements,
        isolated=not args.in_process,
        max_features=0 if args.cold else capacity,
        timeout_s=args.timeout_s,
        max_output_bytes=args.max_output_bytes,
    )
    if args.out is None:
        return report
    _write_json(args.out, report)
    summary = []
    for row in report["results"]:
        if "report" not in row:
            summary.append(row)
            continue
        part = row["report"]
        summary.append(
            {
                "id": row["id"],
                "status": row["status"],
                "design_id": part["design_id"],
                "fail": [c["id"] for c in part["checks"] if c["status"] == "fail"],
                "unknown": [c["id"] for c in part["checks"] if c["status"] == "unknown"],
            }
        )
    return {
        **report,
        "schema": "os-mech/batch-summary/1",
        "path": str(args.out),
        "results": summary,
    }


def _assembly_query(args, design):
    from . import (
        analyze_intervals,
        check_contacts,
        check_gauges,
        check_group_motion,
        check_paths,
        check_service,
        probe_segments,
    )

    request = _read(args.request)
    pose = _overrides(args.position, "--position")
    if args.action == "group-motion":
        return check_group_motion(design, request, positions=pose)
    if args.action == "contacts":
        if set(request) != {"contacts"}:
            raise _UsageError("Expected a JSON object containing only 'contacts'")
        return check_contacts(design, request["contacts"], positions=pose)
    if args.action == "intervals":
        return analyze_intervals(design, request, positions=pose)
    if args.action == "service":
        return check_service(design, request, positions=pose)
    options = {"positions": pose, "accelerate": not args.no_accelerate}
    if args.action == "paths":
        return check_paths(design, request, _read(args.roles), **options)
    if args.action == "gauges":
        if set(request) != {"gauges"}:
            raise _UsageError("Expected a JSON object containing only 'gauges'")
        return check_gauges(design, request["gauges"], **options)
    if set(request) != {"segments"}:
        raise _UsageError("Expected a JSON object containing only 'segments'")
    return probe_segments(design, request["segments"], instances=args.instance, **options)


def _run(argv: list[str] | None) -> dict:
    args = _parse(argv)
    if args.action == "capabilities":
        return capabilities()
    if args.action == "describe":
        from . import describe_task

        return describe_task(args.op)
    if args.action == "guide":
        from . import guide

        return guide(args.topic)
    if args.action == "example":
        from .samples import example

        return _save(args, example(args.name))
    if args.action == "import":
        return _transfer(args)
    req_path, after_path = getattr(args, "requirements", None), getattr(args, "after", None)
    inputs = (
        "design",
        "requirements",
        "after",
        "plane",
        "candidates",
        "packet",
        "request",
        "roles",
    )
    if sum(getattr(args, k, None) == "-" for k in inputs) > 1:
        raise _UsageError("Only one input may use stdin")
    design = _read(args.design)
    requirements = _read(req_path) if req_path is not None else None
    if args.action == "task":
        return _task(args, design)
    if args.action == "explain":
        from . import explain

        return _save(args, explain(design))
    if args.action == "batch":
        return _batch(args, design, requirements)
    if args.action in ("observe", "pick"):
        return _observation(args, design)
    if args.action == "stations":
        from . import run_stations

        return _save(args, run_stations(design, _read(args.request)))
    if args.action == "operating-envelope":
        from . import operating_envelope

        return _save(
            args,
            operating_envelope(
                design,
                requirements,
                _read(args.request),
                overrides=_overrides(args.set),
                positions=_overrides(args.position, "--position"),
            ),
        )
    if args.action in (
        "paths",
        "probes",
        "group-motion",
        "gauges",
        "contacts",
        "intervals",
        "service",
    ):
        return _save(args, _assembly_query(args, design))
    if args.action == "assembly":
        from .assembly import Assembly

        scene = Assembly(design)
        pose = _overrides(args.position, "--position")
        report = scene.report(requirements, positions=pose)
        if args.step is not None:
            _write_step(report, args.step, scene.step_bytes(positions=pose))
        return report
    overrides = _overrides(args.set)
    if args.action == "compile":
        from . import compile_project

        return _save(args, compile_project(design, overrides=overrides), document=True)
    if args.action == "solve":
        from . import solve_linkage, solve_sketch

        method = solve_linkage if design.get("schema") == "os-mech/linkage/1" else solve_sketch
        return _save(args, method(design, overrides=overrides))
    if args.action == "audit":
        from . import audit

        return _save(
            args,
            audit(
                design,
                requirements,
                overrides=overrides,
                positions=_overrides(args.position, "--position"),
            ),
        )
    if args.action == "diff":
        from .revisions import compare

        after = _read(after_path) if after_path is not None else design
        return compare(build(design), build(after, overrides=overrides), requirements)
    if args.action == "run":
        from . import Assembly
        from .project import _evaluate_source

        positions = _overrides(args.position, "--position")
        obj, report = _evaluate_source(
            design, requirements, overrides=overrides, positions=positions
        )
        if args.step is not None:
            data = (
                obj.step_bytes(positions=positions)
                if isinstance(obj, Assembly)
                else obj.step_bytes()
            )
            _write_step(report, args.step, data)
        return report
    from .tasks import _part

    part = _part(design, overrides)
    if args.action == "inspect":
        return part.inspect()
    if args.action == "section":
        from . import Frame, sections

        frame = _read(args.plane) if args.plane is not None else Frame((0, 0, args.z))
        options = {} if args.deflection_mm is None else {"deflection_mm": args.deflection_mm}
        return sections.section(part, frame, **options)
    if args.action == "probe":
        from .sections import material_intervals

        return material_intervals(part, args.start, args.end)
    if args.action == "axial-profile":
        from .axial import axial_profile

        return _save(args, axial_profile(part, radius_mm=args.radius_mm))
    raise _UsageError("Unknown action")


def _write_step(report: dict, path: Path, data: bytes) -> None:
    with path.open("xb") as stream:
        stream.write(data)
    report["step"] = str(path)


def main(argv: list[str] | None = None) -> int:
    try:
        args = sys.argv[1:] if argv is None else argv
        if not args:
            raise _UsageError(
                "Choose an action. Run 'os-mech capabilities' to discover tools "
                "or 'os-mech kit guide skill' for the bundled hardware and manufacturing skill."
            )
        if args[0] == "kit":
            from os_mech_kit.cli import main as kit_main

            return kit_main(args[1:], prog="os-mech kit")
        result = _run(args)
    except ModelError as exc:
        result = {
            "status": "error",
            "error": {"code": exc.code, "path": exc.path, "message": str(exc)},
        }
    except KernelError as exc:
        result = {
            "status": "unknown",
            "error": {"code": exc.code, "feature": exc.feature, "message": str(exc)},
        }
    except WorkerError as exc:
        result = {"status": "unknown", "error": {"code": exc.code, "message": str(exc)}}
    except (_UsageError, OSError, UnicodeError) as exc:
        result = {"status": "error", "error": {"code": "input_output", "message": str(exc)}}
    except ImportError as exc:
        result = {"status": "unknown", "error": {"code": "backend_import", "message": str(exc)}}
    print(json.dumps(result, allow_nan=False, separators=(",", ":")))
    return EXIT[verdict(result)]
