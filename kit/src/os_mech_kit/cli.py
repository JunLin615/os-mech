"""os-mech-kit prints one strict JSON document unless help was requested."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from os_mech import KernelError, ModelError, loads

from ._data import catalog
from .api import capabilities, example, guide, run


class _Parser(argparse.ArgumentParser):
    def error(self, message):
        raise ModelError("invalid_arguments", "argv", message)


def _execute(argv, prog):
    parser = _Parser(
        prog=prog,
        allow_abbrev=False,
        description="Check hardware, fits and manufacturing access with the kit built into OS Mech.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            f"List operations: {prog} capabilities\n"
            f"Read the agent skill: {prog} guide skill\n"
            "Check a two-bolt fixture in a new directory:\n"
            f"  {prog} example fastener_group --out fixture.json\n"
            f"  {prog} run fixture.json"
        ),
    )
    parser.add_argument("command", choices=("catalog", "capabilities", "guide", "example", "run"))
    parser.add_argument(
        "request", nargs="?", help="Topic, operation, UTF-8 JSON file or - for stdin"
    )
    parser.add_argument("--out", type=Path, help="Save an example to a new JSON file")
    if argv is None:
        argv = sys.argv[1:]
    if not argv:
        parser.error(
            f"Choose a command. Run '{prog} capabilities' to list operations "
            f"or '{prog} guide skill' for the agent skill."
        )
    args = parser.parse_args(argv)
    if args.command == "example":
        if args.request is None:
            parser.error("Supply an operation from capabilities")
        request = example(args.request)
        if args.out is None:
            return request
        with args.out.open("x", encoding="utf-8") as stream:
            json.dump(request, stream, allow_nan=False, separators=(",", ":"))
        return {"schema": "os-mech-kit/saved/1", "path": str(args.out), "op": request["op"]}
    if args.out is not None:
        parser.error("Only example accepts --out")
    if args.command == "guide":
        return guide() if args.request is None else guide(args.request)
    if args.command != "run":
        if args.request is not None:
            parser.error(f"{args.command} takes no arguments")
        return catalog() if args.command == "catalog" else capabilities()
    if args.request is None:
        parser.error("Supply a request file or -")
    if args.request == "-":
        if hasattr(sys.stdin, "buffer"):
            text = sys.stdin.buffer.read().decode("utf-8-sig")
        else:
            text = sys.stdin.read().removeprefix("\ufeff")
    else:
        text = Path(args.request).read_text(encoding="utf-8-sig")
    return run(loads(text))


def main(argv=None, *, prog="os-mech-kit"):
    try:
        result = _execute(argv, prog)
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
    except (OSError, UnicodeError, ArithmeticError, RecursionError, ValueError) as exc:
        result = {"status": "error", "error": {"code": "input_error", "message": str(exc)}}
    print(json.dumps(result, sort_keys=True, separators=(",", ":"), allow_nan=False))
    return {"fail": 1, "error": 2, "unknown": 3}.get(result.get("status"), 0)
