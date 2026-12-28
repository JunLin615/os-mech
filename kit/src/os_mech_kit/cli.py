"""os-mech-kit prints one strict JSON document unless help was requested."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from os_mech import KernelError, ModelError, loads

from ._data import catalog
from .api import capabilities, run


class _Parser(argparse.ArgumentParser):
    def error(self, message):
        raise ModelError("invalid_arguments", "argv", message)


def _execute(argv):
    parser = _Parser(prog="os-mech-kit", allow_abbrev=False)
    parser.add_argument("command", choices=("catalog", "capabilities", "run"))
    parser.add_argument("request", nargs="?", help="UTF-8 JSON file for run, or - for stdin")
    args = parser.parse_args(argv)
    if args.command != "run":
        if args.request is not None:
            parser.error("Only run accepts a request")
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


def main(argv=None):
    try:
        result = _execute(argv)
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
