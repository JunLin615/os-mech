"""The CLI writes exactly one JSON document to stdout for each operation."""

import argparse
import json
import sys
from pathlib import Path

from . import KernelError, ModelError, build, capabilities, loads

EXIT = {"pass": 0, "not_run": 0, "fail": 1, "error": 2, "unknown": 3}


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


def _overrides(items: list[str]) -> dict:
    values = {}
    for item in items:
        name, sep, value = item.partition("=")
        if not sep or not name or name in values:
            raise _UsageError("Use --set NAME=NUMBER once per parameter")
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
    for command in (run, inspect, diff):
        command.add_argument("design", help="Design JSON file, or - for stdin")
        command.add_argument("--set", action="append", metavar="NAME=NUMBER", default=[])
    for command in (run, diff):
        command.add_argument(
            "--requirements", action=_Once, help="Separate requirements JSON file, or - for stdin"
        )
    diff.add_argument("after", nargs="?", help="Candidate design, defaults to the original")
    run.add_argument(
        "--step", action=_Once, type=Path, help="Write the built solid to a new STEP file"
    )
    args = parser.parse_args(argv)
    if args.action == "capabilities":
        return capabilities()
    req_path, after_path = getattr(args, "requirements", None), getattr(args, "after", None)
    if [args.design, req_path, after_path].count("-") > 1:
        raise _UsageError("Only one input may use stdin")
    design = _read(args.design)
    requirements = _read(req_path) if req_path is not None else None
    overrides = _overrides(args.set)
    if args.action == "diff":
        from .revisions import compare

        after = _read(after_path) if after_path is not None else design
        return compare(build(design), build(after, overrides=overrides), requirements)
    part = build(design, overrides=overrides)
    if args.action == "inspect":
        return part.inspect()
    report = part.report(requirements)
    if args.step is not None:
        data = part.step_bytes()
        with args.step.open("xb") as stream:
            stream.write(data)
        report["step"] = str(args.step)
    return report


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
