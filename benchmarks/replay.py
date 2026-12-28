"""Rebuild the frozen M0 inputs on an installed engine. Exit 1 on any drift."""

import json
import math
from copy import deepcopy
from pathlib import Path

from os_mech import KernelError, ModelError, build, capabilities, loads

M0 = "45522d55c5b7e1c643cfc90a11126feb671f26fc"
FIXTURES = Path(__file__).resolve().parent / "m0"
SHAFT = "sha256:ea9ba521ed88f0c4019d96548a06ad8f59f13093fa063c4b9a3b85e2eb5fa2e0"


def _cases():
    # The IDs come from M0. Compute the geometric targets from the drawing dimensions.
    for radius, reason, digest in (
        (10, "interference", "bf9f28998f8cc31bf662d0323181181886a08053be38a0670a1c4d9dae050e33"),
        (
            10.8,
            "insufficient_gap",
            "36eb7178a01aa80e3ab0f3f0d8e79db4e6edc721e948ae3fe8ce752c7faaa91e",
        ),
        (11, "clear", "59b734250ea2154f9f5a586cf535f4d4a0a4cdae535fd0ef780c751a4413784a"),
    ):
        yield (
            "plate",
            {"bore": radius},
            {
                "design_id": "sha256:" + digest,
                "result": "mount4",
                "volume_mm3": 6 * (64 * 40 - math.pi * (radius**2 + 4 * 1.7**2)),
                "status": "pass" if reason == "clear" else "fail",
                "reason": reason,
                "gap_mm": max(0.0, radius - 10.5),
                "interference_mm3": 6 * math.pi * max(0, 10.5**2 - radius**2),
            },
        )
    yield (
        "sleeve",
        {},
        {
            "design_id": "sha256:a6dcf850bbd6928bd624cfd3c2bad481b17cffb153e13615993a14715304e491",
            "result": "sleeve",
            "volume_mm3": math.pi
            * (2 * (16**2 - 11**2) + 6 * (16**2 - 11.5**2) + 4 * (16**2 - 14**2)),
            "status": "pass",
            "reason": "clear",
            "gap_mm": 0.5,
            "interference_mm3": 0.0,
        },
    )


def _probes(name: str, requirements: dict) -> dict:
    # Inspect all four mounting holes or the two larger steps inside the sleeve.
    locations = (
        [(x, y, -1, 1.2, 8) for x in (-26, 26) for y in (-14, 14)]
        if name == "plate"
        else [(0, 0, 3, 11, 4), (0, 0, 9, 13.5, 2)]
    )
    checks = []
    for x, y, z, radius, height in locations:
        probe = deepcopy(requirements["checks"][0])
        probe["id"] = f"probe({x},{y},{z})"
        probe["against"]["features"][0].update(origin=[x, y, z], radius=radius, height=height)
        checks.append(probe)
    return {**requirements, "checks": checks}


def _read(name: str) -> dict:
    return loads((FIXTURES / f"{name}.json").read_text(encoding="utf-8"))


def _matches(value, expected) -> bool:
    if isinstance(expected, float):
        return type(value) in (float, int) and math.isclose(
            value, expected, rel_tol=1e-9, abs_tol=1e-7
        )
    return value == expected


def replay() -> dict:
    rows = []
    for name, overrides, expected in _cases():
        row = {"sample": name, "overrides": overrides}
        try:
            part = build(_read(name), overrides=overrides)
            requirements = _read("shaft")
            report = part.report(requirements)
            check = report["checks"][0]
            expected.update(requirements_id=SHAFT, check_status=expected["status"])
            measured = {key: report.get(key) for key in expected}
            measured.update(
                {key: check.get(key) for key in ("reason", "gap_mm", "interference_mm3")}
            )
            measured["check_status"] = check["status"]
            probes = _probes(name, requirements)
            for probe in probes["checks"]:
                expected[probe["id"] + ".gap_mm"] = 0.5
            for probe in part.report(probes)["checks"]:
                measured[probe["id"] + ".gap_mm"] = (
                    probe.get("gap_mm") if probe["status"] == "pass" else None
                )
            row["measured"] = measured
            row["expected_on_mismatch"] = {
                key: value
                for key, value in expected.items()
                if not _matches(measured.get(key), value)
            }
            row["matched"] = not row["expected_on_mismatch"]
        except (OSError, ModelError, KernelError, KeyError, IndexError) as exc:
            row.update(matched=False, error=str(exc))
        rows.append(row)
    return {
        "baseline": M0,
        "versions": capabilities()["versions"],
        "matched": all(row["matched"] for row in rows),
        "cases": rows,
    }


if __name__ == "__main__":
    result = replay()
    print(json.dumps(result, allow_nan=False))
    raise SystemExit(0 if result["matched"] else 1)
