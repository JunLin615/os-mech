"""A wall edit can pass a process rule and still invalidate the lid fit."""

import json
from pathlib import Path

from os_mech import Assembly, Frame, loads, revision

HERE = Path(__file__).resolve().parent


def read(name):
    return loads((HERE / f"{name}.json").read_text(encoding="utf-8"))


def enclosure(wall, boss_radius, gauge=2):
    """Place a removable lid with 0.25 mm separation above the housing rim."""
    body, lid = read("housing"), read("lid")
    body["parameters"]["wall"] = wall
    lid["parameters"].update(boss_radius=boss_radius, gauge=gauge)
    return Assembly(
        {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"shell": body, "cover": lid},
            "instances": [
                {"id": "case", "part": "shell"},
                {
                    "id": "lid",
                    "part": "cover",
                    "frame": Frame((0, 0, 16.25)).to_dict(),
                    "joint": {
                        "type": "prismatic",
                        "axis": [0, 0, 1],
                        "limits": [0, 6],
                        "value": 0,
                    },
                },
            ],
        }
    )


def fit(scene):
    pair = {"left": "case", "right": "lid", "minimum_mm": 0.2}
    return scene.report(
        {
            "schema": "os-mech/assembly-requirements/1",
            "units": "mm",
            "checks": [
                {**pair, "id": "installed", "kind": "clearance"},
                {
                    **pair,
                    "id": "insert",
                    "kind": "path",
                    "start": {"lid": 6},
                    "end": {"lid": 0},
                    "segments": 2,
                    "refine": 6,
                },
            ],
        }
    )


def main():
    prototype, production = read("rules/prototype"), read("rules/production")
    base = revision(read("housing"), prototype)
    # A failed edit still exposes the last accepted part and its editable source.
    rejected = base.edit(overrides={"wall": 4})
    recovered = rejected.edit(overrides={"wall": 3})
    evidence = {
        "prototype": base.report,
        "same_part_production": base.part.report(production),
        "rejected": rejected.error,
        "recovered_production": recovered.part.report(production),
        "original_fit": fit(enclosure(2, 7.2)),
        "thick_wall": fit(enclosure(3, 7.2)),
        "smaller_boss": fit(enclosure(3, 6.5, gauge=2.5)),
    }
    print(json.dumps(evidence, allow_nan=False))


if __name__ == "__main__":
    main()
