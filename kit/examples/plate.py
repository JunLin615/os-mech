"""Build and independently check four machined features, mass and a dimension."""

from __future__ import annotations

import json
import math

from os_mech import Frame, catalog

from os_mech_kit import annotate, cut_hole, mass


def make_plate():
    design = {
        "schema": "os-mech/design/1",
        "units": "mm",
        "result": "blank",
        "features": [{"id": "blank", "op": "box", "origin": [-24, -17, -12], "size": [48, 34, 12]}],
    }
    results = []
    holes = [
        ("clearance", -12, -8, {}),
        ("tap", 12, -8, {"point_angle_deg": 118, "thread_depth_mm": 6}),
        ("counterbore", -12, 8, {}),
        ("countersink", 12, 8, {"angle_deg": 90, "mouth_mm": 12.4}),
    ]
    for kind, x, y, settings in holes:
        blind = kind == "tap"
        hole = {
            "kind": kind,
            "depth_mm": 9 if blind else 12,
            "designation": "M6",
            "frame": Frame(origin=(x, y, 0)).to_dict(),
            **settings,
        }
        cut = cut_hole(
            design,
            kind,
            hole,
            end="blind" if blind else "through",
            minimum_floor_mm=1 if blind else 0,
        )
        if cut["status"] != "pass":
            raise ValueError(cut["checks"])
        results.append({"kind": kind, "removed_mm3": cut["removed_mm3"]})
        design = cut["design"]
    return design, results


def report():
    design, holes = make_plate()
    weight = mass(design, "6061")
    if not math.isclose(weight["volume_mm3"], 17657.757129, abs_tol=1e-5):
        raise ValueError("Unexpected plate volume")
    refs = catalog(design)["references"]
    (top,) = [
        r
        for r in refs
        if r["kind"] == "face"
        and r["signature"].get("normal") == [0, 0, 1]
        and abs(r["signature"]["centroid_mm"][2]) < 1e-6
    ]
    (clearance,) = [
        r
        for r in refs
        if r["kind"] == "hole" and math.dist(r["signature"]["start_mm"][:2], [-12, -8]) < 1e-6
    ]
    rows = [
        {"id": "top", "kind": "datum", "label": "A", "target": top},
        {
            "id": "D1",
            "kind": "dimension",
            "measurement": "diameter",
            "target": clearance,
            "nominal": 6.6,
            "deviations": [-0.05, 0.1],
            "datums": ["A"],
        },
        {
            "id": "M1",
            "kind": "machining",
            "operation": "drill",
            "note": "Break both edges",
            "target": clearance,
            "datums": ["A"],
        },
    ]
    drawing = annotate(design, rows, source="Four-hole plate fixture", revision="A")
    return {"design": design, "holes": holes, "mass": weight, "drawing": drawing}


if __name__ == "__main__":
    print(json.dumps(report(), allow_nan=False, sort_keys=True))
