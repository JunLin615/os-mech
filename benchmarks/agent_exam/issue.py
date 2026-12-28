"""Stage one minimal solver packet per brief. Keep the stdout manifest with the evaluator."""

import argparse
import json
from hashlib import sha256
from pathlib import Path

BRIEFS = Path(__file__).resolve().with_name("tasks.json")
SOURCES = {"fixture-bridge": ("near.step", "far.step"), "step-rework": ("donor.step",)}


def _read(path):
    if not path.is_file() or path.is_symlink():
        raise ValueError(f"Missing or linked custody file {path.name}")
    return path.read_bytes()


def identity(data):
    return {"bytes": len(data), "sha256": sha256(data).hexdigest()}


def issue(stock, out, tasks):
    if out.exists() or out.is_symlink():
        raise ValueError("Choose a new packet directory")
    records = json.loads(_read(stock / "evidence.json"))["files"]
    packets = {}
    for name, brief in tasks.items():
        if name != brief["id"] or not name.isascii() or not name.replace("-", "").isalnum():
            raise ValueError("Invalid task ID")
        packet = {"brief.json": (json.dumps(brief, ensure_ascii=False, indent=2) + "\n").encode()}
        for filename in SOURCES.get(name, ()):
            data = _read(stock / filename)
            if any(records[filename][key] != value for key, value in identity(data).items()):
                raise ValueError(f"Issue digest or byte count mismatch for {filename}")
            packet[filename] = data
        packets[name] = packet

    # Verify everything before creating the first packet. The bytes checked
    # above are exactly the bytes written, including the STEP line endings.
    out.mkdir(parents=True, exist_ok=False)
    manifest = {}
    for name, packet in packets.items():
        directory = out / name
        directory.mkdir()
        manifest[name] = {}
        for filename, data in packet.items():
            path = directory / filename
            with path.open("xb") as stream:
                stream.write(data)
            if path.read_bytes() != data:
                raise ValueError(f"Packet write mismatch for {filename}")
            manifest[name][filename] = identity(data)
    return {"schema": "os-mech/agent-exam-issue/1", "cases": manifest}


def main():
    tasks = json.loads(BRIEFS.read_bytes())["tasks"]
    briefs = {task["id"]: task for task in tasks}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--stock", type=Path, required=True, help="Verified stock and custody record"
    )
    parser.add_argument("--out", type=Path, required=True, help="New parent for case directories")
    parser.add_argument(
        "--case", action="append", choices=briefs, help="Select one case. Repeat to select several."
    )
    args = parser.parse_args()
    try:
        result = issue(args.stock, args.out, {key: briefs[key] for key in args.case or briefs})
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    print(json.dumps(result))


if __name__ == "__main__":
    main()
