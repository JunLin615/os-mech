"""Strict, file-backed evidence for developer flight checks."""

import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = ("lens", "published", "zoom", "spectrograph", "interferometer", "sheet")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def near(actual, expected, label, *, absolute=1e-6, relative=0):
    require(
        math.isfinite(actual)
        and math.isclose(actual, expected, abs_tol=absolute, rel_tol=relative),
        f"{label} measured {actual!r}, expected {expected!r}",
    )


def read(path):
    return json.loads(path.read_bytes())


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as f:
        json.dump(value, f, allow_nan=False, indent=2)
        f.write("\n")


def manifest():
    """Hash the checked-in text inputs, independent of checkout line endings."""
    inputs = [ROOT / "source.json", *(ROOT / "cases").rglob("*")]
    return "".join(
        hashlib.sha256(p.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
        + "  "
        + p.relative_to(ROOT).as_posix()
        + "\n"
        for p in sorted(inputs, key=lambda p: p.as_posix())
        if p.is_file()
    )


def verify_inputs():
    require(tuple(read(ROOT / "source.json")["cases"]) == CASES, "Unexpected corpus")
    expected = (ROOT / "MANIFEST.sha256").read_text(encoding="ascii")
    require(manifest() == expected, "Flight inputs differ from MANIFEST.sha256")
    return hashlib.sha256(expected.encode("ascii")).hexdigest()
