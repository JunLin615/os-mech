"""Count public text artifacts separately from optional caller-reported inference usage."""

import argparse
import json
from hashlib import sha256
from importlib.metadata import version
from pathlib import Path

HERE = Path(__file__).resolve().parent
FILES = ("brief.json", "solve.py", "SOLUTION.md")
COUNTERS = ("input_tokens", "output_tokens")


def _usage(log, names):
    if log is None:
        return None
    if not isinstance(log, dict) or set(log) != set(names):
        raise ValueError("Supply measured usage for every case in this run")
    for name, row in log.items():
        if (
            not isinstance(row, dict)
            or set(row) != set(COUNTERS)
            or any(type(n) is not int or n < 0 for n in row.values())
        ):
            raise ValueError(
                f"Expected nonnegative integer input_tokens and output_tokens for {name}"
            )
    return {
        "cases": log,
        "totals": {key: sum(row[key] for row in log.values()) for key in COUNTERS},
    }


def measure(encoder, tokenizer_version, submissions=HERE / "submissions", usage=None):
    tasks = json.loads((HERE / "tasks.json").read_bytes())["tasks"]
    cases = {}
    for task in tasks:
        name = task["id"]
        payload = {"brief.json": (json.dumps(task, ensure_ascii=False, indent=2) + "\n").encode()}
        for key in FILES[1:]:
            payload[key] = (submissions / name / key).read_bytes()
        cases[name] = {
            key: {
                "bytes": len(data),
                "sha256": sha256(data).hexdigest(),
                "tokens": len(encoder.encode_ordinary(data.decode("utf-8"))),
            }
            for key, data in payload.items()
        }
    return {
        "schema": "os-mech/exam-text/1",
        "encoding": encoder.name,
        "tiktoken": tokenizer_version,
        "cases": cases,
        "artifact_token_totals": {
            key: sum(row[key]["tokens"] for row in cases.values()) for key in FILES
        },
        "reported_inference_usage": _usage(usage, cases),
    }


def main():
    import tiktoken

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--submissions", type=Path, default=HERE / "submissions")
    parser.add_argument(
        "--usage", type=Path, help="Optional case-to-input/output token mapping from the caller"
    )
    parser.add_argument("--out", type=Path, help="New JSON report. Default prints JSON.")
    args = parser.parse_args()
    try:
        usage = json.loads(args.usage.read_bytes()) if args.usage else None
        if args.usage and usage is None:
            raise ValueError("Cannot report null usage as observed")
        report = measure(
            tiktoken.get_encoding("o200k_base"), version("tiktoken"), args.submissions, usage
        )
        data = json.dumps(report, indent=2, ensure_ascii=False) + "\n"
        if args.out is None:
            print(data, end="")
        else:
            with args.out.open("x", encoding="utf-8", newline="\n") as f:
                f.write(data)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
