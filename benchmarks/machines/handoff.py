"""Compare current solids and a new STEP round trip with the independent submission baseline."""

import hashlib
import math
from collections import Counter
from copy import deepcopy

import os_mech as mech


def require(condition, message):
    if not condition:
        raise ValueError(message)


def _bounds(box, ref):
    return all(abs(x - y) <= 2e-5 for x, y in zip(box["min"] + box["max"], ref, strict=True))


def _inventory(bom, rows, *, exchange=False):
    require(Counter(r["id"] for r in rows) == Counter(bom.keys()), "Occurrence inventory differs")
    for row in rows:
        name = row["id"]
        expected = bom[name]
        if exchange:
            require(row["identity"] == "source", f"{name} lost its source identity")
        require(
            row["part"] == expected["part"] and expected["quantity"] == 1, f"{name} BOM mismatch"
        )
        for key, tol in (("origin", 1e-6), ("x", 1e-8), ("z", 1e-8)):
            require(
                math.dist(row["frame"][key], expected["frame"][key]) <= tol,
                f"{name} moved on {key}",
            )


def _native(scene, bom):
    summary = scene.summary()
    rows = summary["instances"]
    _inventory(bom, rows)
    parts = {p["part"] for p in bom.values()}
    require(set(scene.parts) == parts, "Native part list differs")
    require(len(summary["bom"]) == len(parts), "Wrong BOM size")
    for group in summary["bom"]:
        names = sorted(k for k, v in bom.items() if v["part"] == group["part"])
        require(
            sorted(group["instances"]) == names and group["quantity"] == len(names),
            f"Incorrect BOM rollup for {group['part']}",
        )
    for key, part in scene.parts.items():
        actual = part.inspect()
        for name, ref in bom.items():
            if ref["part"] != key:
                continue
            require(
                math.isclose(part.volume_mm3, ref["volume_mm3"], rel_tol=1e-5, abs_tol=1e-6),
                f"Native {name} volume changed",
            )
            require(
                _bounds(actual["bounds_mm"], ref["local_bounds_mm"]),
                f"Native {name} bounds changed",
            )
            if "design_id" in ref:
                require(part.design_id == ref["design_id"], f"Native {name} definition changed")
    return summary


def _ball_plane(scene, reference):
    """Recheck the world support and a displaced point at the local pole."""
    plate, foot = reference["pair"]
    frame = scene.frames()[foot]
    cx, cy, cz = reference["local_center_mm"]
    radius = reference["radius_mm"]
    center = frame.point([cx, cy, cz])
    pole = frame.point([cx, cy, cz - radius])
    level = reference["surface_z_mm"]
    require(abs(center[2] - radius - level) < 1e-8, "Sphere did not reach the coupon")
    require(abs(pole[2] - level - reference["displaced_pole_gap_mm"]) < 1e-8, "Local pole moved")
    lines = [
        dict(id=key, start_mm=[x, y, level - 0.01], end_mm=[x, y, level + 0.01])
        for key, (x, y, _) in zip(("support", "pole"), (center, pole), strict=True)
    ]
    report = scene.analyze_intervals(
        dict(
            schema="os-mech/interval-analysis/1",
            units="mm",
            segments=lines,
            instances=[plate, foot],
            checks=[dict(id="opening", metric="gap_mm", targets=[plate, foot])],
        ),
    )
    values = [s["value"] for s in report["checks"][0]["samples"]]
    require(
        report["complete"]
        and len(values) == 2
        and abs(values[0]) < 1e-8
        and abs(values[1] - reference["displaced_pole_gap_mm"]) < 1e-8,
        "Lost ball support or mistaken local pole for closest point",
    )
    return dict(center_mm=center, pole_mm=pole, support_gap_mm=values[0], pole_gap_mm=values[1])


def _exchange(scene, bom, out, spherical):
    blob = scene.step_bytes()
    with (out / "assembly.step").open("xb") as file:
        file.write(blob)
    record = mech.import_cad(blob, format="step", units="mm")
    source = record["source"]
    require(source["sha256"] == hashlib.sha256(blob).hexdigest(), "STEP digest changed on read")
    require(source["length_units"] == [{"unit": "mm", "scale_to_mm": 1.0}], "STEP units changed")
    require(not any(source["warnings"].values()), "STEP warnings")
    rows = record["occurrences"]
    _inventory(bom, rows, exchange=True)
    definitions = record["diagnostics"]
    require(
        Counter(x["part"] for x in definitions) == Counter(set(scene.parts)),
        "STEP part table differs",
    )
    for entry in definitions:
        part = entry["part"]
        detail = entry["after"]
        require(
            detail["type"] == "solid" and detail["valid"] and detail["closed"],
            f"Invalid STEP solid {part}",
        )
        require(
            math.isclose(
                detail["signed_volume_mm3"],
                scene.parts[part].volume_mm3,
                rel_tol=1e-5,
                abs_tol=1e-6,
            ),
            f"STEP {part} volume changed",
        )
        example = next(r for r in bom.values() if r["part"] == part)
        require(
            _bounds(detail["bounds_mm"], example["local_bounds_mm"]), f"STEP {part} bounds changed"
        )
    shifted = deepcopy(rows[0])
    shifted["frame"]["origin"][0] += 0.01
    faults = {
        "missing": rows[1:],
        "duplicate": rows + rows[:1],
        "wrong_definition": [{**rows[0], "part": "#wrong"}, *rows[1:]],
        "moved_10um": [shifted, *rows[1:]],
    }
    for kind, trial in faults.items():
        try:
            _inventory(bom, trial, exchange=True)
        except ValueError:
            continue
        raise ValueError(f"Accepted corrupt exchange inventory {kind}")
    result = {"source": source, "rejected_controls": list(faults)}
    if spherical:
        result["sphere"] = {
            "native": _ball_plane(scene, spherical),
            "step": _ball_plane(mech.Assembly(record["document"]), spherical),
        }
    return result


def _contacts(contacts, support):
    require(
        support["pair_count"] == len(support["pairs"]) == len(contacts),
        "Some contacts were omitted",
    )
    for rule, row in zip(contacts, support["pairs"], strict=True):
        pair = (rule["left"], rule["right"])
        measurement = row["measurement"]
        proximity = row["proximity"]
        require(
            (row["left"], row["right"]) == pair
            and (measurement["left"], measurement["right"]) == tuple(sorted(pair))
            and row["status"] == measurement["status"] == proximity["status"] == "pass"
            and row["reason"] == proximity["reason"] == "within_gap_limit"
            and measurement["interference_mm3"] == 0
            and 0
            <= measurement["gap_mm"]
            <= proximity["gap_mm"]
            <= row["maximum_gap_mm"]
            == rule["maximum_gap_mm"],
            f"Missing or inconsistent contact evidence at {pair}",
        )


def _static_contacts(static, support):
    # Each required contact lies within the padding of the broad-phase boxes.
    # A second direct measurement must never hide a skipped static screen.
    count = static["narrow_count"]
    require(
        len(support["pairs"]) <= count <= static["pair_count"]
        and count + static["culled_count"] == static["pair_count"],
        "Static narrow and culled counts disagree",
    )
    expected = [
        row["measurement"]
        for row in support["pairs"]
        if row["measurement"]["reason"] == "nominal_contact_allowed"
    ]

    def key(row):
        return row["left"], row["right"]

    require(
        sorted(static["witnesses"], key=key) == sorted(expected, key=key),
        "Static contact witnesses differ from the required pair measurements",
    )


def _audit(scene, reference):
    contacts = [
        dict(left=a, right=b, reason="independent nominal pair", required=True, maximum_gap_mm=2e-6)
        for a, b in reference["contacts"]
    ]
    nearby = reference["clearances"]
    checks = [
        dict(id=f"gap{i}", kind="clearance", left=r["pair"][0], right=r["pair"][1], minimum_mm=0)
        for i, r in enumerate(nearby)
    ]
    policy = dict(
        schema="os-mech/audit/1",
        units="mm",
        required=["contacts", "static_pairs", "solid_validity"],
        screen={"sample_walls": False},
        contacts=contacts,
        requirements=dict(schema="os-mech/assembly-requirements/1", units="mm", checks=checks),
    )
    if not nearby:
        del policy["requirements"]
    report = mech.audit(scene, policy)
    static = next(r for r in report["checks"] if r["kind"] == "static_pairs")
    support = next(r for r in report["checks"] if r["kind"] == "contacts")
    for item in (static, support):
        if item["status"] != "pass" or not item["complete"]:
            bad = [
                (r["left"], r["right"], r["reason"])
                for r in item.get("witnesses", item.get("pairs", []))
                if r["status"] != "pass"
            ]
            raise ValueError(f"{item['kind']} {item['status']} {bad[:8]}")
    require(report["status"] == "pass", f"Unresolved nominal audit {report['findings'][:4]}")
    require(static["pair_count"] == math.comb(len(reference["bom"]), 2), "Some pairs were omitted")
    _contacts(contacts, support)
    _static_contacts(static, support)
    actual = report["checks"][: len(nearby)]
    for expected, row in zip(nearby, actual, strict=True):
        pair = expected["pair"]
        require(
            row["status"] == "pass"
            and [row["left"], row["right"]] == pair
            and math.isclose(row["gap_mm"], expected["gap_mm"], abs_tol=2e-5, rel_tol=0),
            f"Nominal gap changed at {pair}",
        )
    return dict(
        pose_id=report["subject_id"],
        pairs=static["pair_count"],
        contacts=support["pair_count"],
        nearby_gaps=len(actual),
        coverage=report["coverage"],
    )


def check(document, reference, out):
    require(
        reference["schema"] == "os-mech/machine-reference/1" and reference["units"] == "mm",
        "Unknown reference",
    )
    scene = mech.Assembly(document)
    summary = _native(scene, reference["bom"])
    exchange = _exchange(scene, reference["bom"], out, reference.get("spherical_contact"))
    evidence = _audit(scene, reference)
    return dict(
        assembly_id=summary["assembly_id"],
        occurrences=len(summary["instances"]),
        definitions=len(scene.parts),
        exchange=exchange,
        **evidence,
    )
