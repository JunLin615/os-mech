"""Select the smaller listed barrel that passes every measured manufacturing case."""

import json
import runpy
from pathlib import Path

from os_mech import Frame, loads
from os_mech.variation import robustness

HERE = Path(__file__).resolve().parent


def inputs():
    adapter = runpy.run_path(str(HERE / "beam_adapter.py"))
    measured = adapter["evaluate"](loads((HERE / "beam.json").read_text("utf-8")), bore=8.625)
    frame = Frame.from_dict(measured["frame"])
    envelope = adapter["_solid"](measured["envelope"]["profile_rz_mm"], frame)
    profile = [["$bore", -1], [15, -1], [15, 9], [13, 9], [13, 4], ["$bore", 4]]
    barrel = adapter["_solid"](profile, frame, bore=8.625)
    criteria = {
        "schema": "os-mech/requirements/1",
        "units": "mm",
        "checks": [{"id": "envelope", "kind": "clearance", "against": envelope, "minimum_mm": 0.5}],
    }
    return barrel, criteria, measured


def compare():
    barrel, criteria, measured = inputs()
    study = {
        "schema": "os-mech/variation/1",
        "units": "mm",
        "dimensions": {"bore": {"minus_mm": 0.05, "plus_mm": 0.05}},
        "distributions": {"bore": {"kind": "triangular"}},
        "seed": 7,
        "samples": 4,
    }
    reports = [
        robustness(barrel, criteria, study, overrides={"bore": radius}) for radius in (8.625, 8.68)
    ]
    passing = [r["overrides"]["bore"] for r in reports if r["status"] == "pass"]
    return {
        "schema": "os-mech/beam-variation-example/1",
        "units": "mm",
        "status": "pass" if passing else "unknown",
        "scope": "listed mechanical envelope and evaluated cases only",
        "source_evidence_id": measured["evidence_id"],
        "selected_bore_mm": min(passing, default=None),
        "study": study,
        "candidates": reports,
    }


if __name__ == "__main__":
    print(json.dumps(compare(), allow_nan=False))
