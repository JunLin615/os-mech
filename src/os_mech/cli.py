"""The CLI writes exactly one JSON document to stdout for each operation."""

import argparse
import json
import sys
from pathlib import Path

from . import KernelError, ModelError, build, capabilities, loads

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


def _run(argv: list[str] | None) -> dict:
    parser = _Parser(prog="os-mech", description="Headless mechanical design and verification")
    actions = parser.add_subparsers(dest="action", required=True)
    actions.add_parser("capabilities", help="List operations, units and versions")
    run = actions.add_parser(
        "run", help="Build a design and optionally check or export it", allow_abbrev=False
    )
    inspect = actions.add_parser("inspect", help="Describe faces and bounds", allow_abbrev=False)
    diff = actions.add_parser("diff", help="Compare two revisions", allow_abbrev=False)
    assembly = actions.add_parser(
        "assembly", help="Place an assembly and check motion", allow_abbrev=False
    )
    assembly.add_argument("--position", action="append", metavar="INSTANCE=NUMBER", default=[])
    section = actions.add_parser("section", help="Cut a part with a plane", allow_abbrev=False)
    plane = section.add_mutually_exclusive_group(required=True)
    plane.add_argument("--z", action=_Once, type=float, help="Plane parallel to XY, at Z in mm")
    plane.add_argument("--plane", action=_Once, help="Plane frame JSON file, or - for stdin")
    section.add_argument("--deflection-mm", action=_Once, type=float)
    probe = actions.add_parser("probe", help="Trace material along a line", allow_abbrev=False)
    for option in ("--start", "--end"):
        probe.add_argument(
            option, nargs=3, action=_Once, required=True, type=float, metavar=("X", "Y", "Z")
        )
    for command in (run, inspect, diff, assembly, section, probe):
        command.add_argument("design", help="Design JSON file, or - for stdin")
    for command in (run, inspect, diff, section, probe):
        command.add_argument("--set", action="append", metavar="NAME=NUMBER", default=[])
    for command in (run, diff, assembly):
        command.add_argument(
            "--requirements", action=_Once, help="Separate requirements JSON file, or - for stdin"
        )
    diff.add_argument("after", nargs="?", help="Candidate design, defaults to the original")
    for command in (run, assembly):
        command.add_argument(
            "--step", action=_Once, type=Path, help="Write built geometry to a new STEP file"
        )
    args = parser.parse_args(argv)
    if args.action == "capabilities":
        return capabilities()
    req_path, after_path = getattr(args, "requirements", None), getattr(args, "after", None)
    if [args.design, req_path, after_path, getattr(args, "plane", None)].count("-") > 1:
        raise _UsageError("Only one input may use stdin")
    design = _read(args.design)
    requirements = _read(req_path) if req_path is not None else None
    if args.action == "assembly":
        from .assembly import Assembly

        scene = Assembly(design)
        pose = _overrides(args.position, "--position")
        report = scene.report(requirements, positions=pose)
        if args.step is not None:
            _write_step(report, args.step, scene.step_bytes(positions=pose))
        return report
    overrides = _overrides(args.set)
    if args.action == "diff":
        from .revisions import compare

        after = _read(after_path) if after_path is not None else design
        return compare(build(design), build(after, overrides=overrides), requirements)
    part = build(design, overrides=overrides)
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
    report = part.report(requirements)
    if args.step is not None:
        _write_step(report, args.step, part.step_bytes())
    return report


def _write_step(report: dict, path: Path, data: bytes) -> None:
    with path.open("xb") as stream:
        stream.write(data)
    report["step"] = str(path)


def main(argv: list[str] | None = None) -> int:
    try:
        result = _run(argv)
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
    except (_UsageError, OSError, UnicodeError) as exc:
        result = {"status": "error", "error": {"code": "input_output", "message": str(exc)}}
    except ImportError as exc:
        result = {"status": "unknown", "error": {"code": "backend_import", "message": str(exc)}}
    print(json.dumps(result, allow_nan=False, separators=(",", ":")))
    return EXIT[result["status"]] if "status" in result else 0
