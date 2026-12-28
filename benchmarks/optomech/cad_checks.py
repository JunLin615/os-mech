"""Rebuild the complete pair inventory and interrogate an actual STEP round trip."""

import math
from collections import Counter

from evidence import near, require, write

from os_mech import Assembly, audit, axial_profile, import_cad, material_intervals


def components(instances, contacts):
    neighbors = {i: set() for i in instances}
    for a, b in contacts:
        neighbors[a].add(b)
        neighbors[b].add(a)
    sizes = []
    unseen = set(neighbors)
    while unseen:
        queue = [unseen.pop()]
        count = 0
        while queue:
            item = queue.pop()
            count += 1
            new = neighbors[item] & unseen
            queue.extend(new)
            unseen.difference_update(new)
        sizes.append(count)
    return sorted(sizes, reverse=True)


def static_check(scene, ref, out):
    """Every unordered pair at rest must be checked, even across detached clusters."""
    policy = {
        "schema": "os-mech/audit/1",
        "units": "mm",
        "screen": {"sample_walls": False},
        "required": ["static_pairs"],
        "contacts": [
            dict(left=a, right=b, reason="declared_nominal_contact") for a, b in ref["contacts"]
        ],
    }
    report = audit(scene, policy)
    write(out / "static.json", report)
    row = next(x for x in report["checks"] if x["kind"] == "static_pairs")
    require(report["status"] == row["status"] == "pass" and row["complete"], "Static audit")
    n = len(scene.instances)
    require(
        row["pair_count"]
        == n * (n - 1) // 2
        == ref["pairs"]
        == row["culled_count"] + row["narrow_count"],
        "Static pair coverage",
    )
    found = []
    for result in row["witnesses"]:
        require(
            result["status"] == "pass" and result["reason"] == "nominal_contact_allowed",
            "Unexpected static witness",
        )
        found.append(sorted([result["left"], result["right"]]))
    require(sorted(found) == ref["contacts"], "Resting contact inventory")
    groups = components(scene.instances, found)
    require(groups == ref["contact_components"], "Resting contact components")
    return {"pairs": row["pair_count"], "contacts": len(found), "components": groups}


def readback(scene, ref, out):
    original = scene.summary()
    require(original["assembly_id"] == ref["assembly_id"], "Assembly revision")
    require(
        len(scene.instances) == ref["instances"] and len(scene.parts) == ref["products"],
        "BOM count",
    )
    step = scene.step_bytes()
    with (out / "assembly.step").open("xb") as stream:
        stream.write(step)
    restored = Assembly(import_cad(step, format="step")["document"])
    summary = restored.summary()
    write(out / "readback.json", summary)
    require(
        restored.parts.keys() == scene.parts.keys() == ref["volume_mm3"].keys(), "STEP products"
    )
    require(restored.instances.keys() == scene.instances.keys(), "STEP instances")
    for name, expected in ref["volume_mm3"].items():
        for title, s in (("model", scene), ("STEP", restored)):
            near(s.parts[name].volume_mm3, expected, f"{title} {name} volume", relative=1e-5)
    expected = {x["id"]: x for x in original["instances"]}
    for record in summary["instances"]:
        name = record["id"]
        source = expected[name]
        require(source["part"] == record["part"], f"{name} STEP reference")
        for field in ("origin", "x", "z"):
            error = math.dist(source["frame"][field], record["frame"][field])
            near(error, 0, f"{name} STEP frame {field}", absolute=1e-7)
    return restored


def axes(key, restored, ref, out):
    """A plane or sphere claim requires direct, reverse, held-out and world evidence."""
    results = {}
    poles = 0
    for name, expected in ref["axial_intervals_mm"].items():
        part = restored.parts[restored.instances[name]["part"]]
        profile = axial_profile(part)
        require(profile["status"] == profile["fit"]["status"] == "ok", f"{name} axial profile")
        require(
            Counter(r["role"] for r in profile["chords"]) == {"fit": 2, "holdout": 14},
            f"{name} independent chords",
        )
        fit = profile["fit"]
        for side, z in zip(fit["sides"], expected, strict=True):
            near(side["vertex_local_z_mm"], z, f"{name} fitted vertex")
            if side["type"] == "sphere":
                require(
                    side["max_radius_error_mm"] <= profile["limit_mm"],
                    f"{name} fitted radius",
                )
        near(fit["center_thickness_mm"], expected[1] - expected[0], f"{name} fitted thickness")
        forward = profile["center"]
        reverse = material_intervals(part, forward["end"], forward["start"])
        for direct, ends in ((forward, expected), (reverse, expected[::-1])):
            require(
                direct["status"] == "ok" and len(direct["intervals"]) == 1, f"{name} direct axis"
            )
            section = direct["intervals"][0]
            for point, z in zip(("entry_mm", "exit_mm"), ends, strict=True):
                near(section[point][2], z, f"{name} {point}")
        poles += sum(e.get("method") == "spherical_pole" for e in forward["events"])
        frame = restored.frames()[name]
        segment = {
            "id": "axis",
            "start_mm": list(frame.point(forward["start"])),
            "end_mm": list(frame.point(forward["end"])),
        }
        world = restored.probe_segments([segment], instances=[name], accelerate=False)
        require(world["status"] == "blocked", f"{name} world measurement")
        hit = world["paths"][0]["events"][0]
        require(hit["instance"] == name and len(hit["intervals"]) == 1, f"{name} attribution")
        near(hit["intervals"][0]["thickness_mm"], expected[1] - expected[0], f"{name} thickness")
        results[name] = {"profile": profile, "reverse": reverse, "world": world}
    if key == "sheet":
        # CYL has a valid central thickness and a non-axisymmetric surface.
        # Inferring a spherical profile from that one number would be wrong.
        control = axial_profile(restored.parts["CYL"])
        require(
            control["center"]["status"] == "ok" and control["status"] == "unknown",
            "Unexpected spherical fit for CYL",
        )
        write(out / "cylindrical-control.json", control)
    write(out / "axes.json", results)
    return {"axial_profiles": len(results), "pole_events": poles}


def check_cad(key, scene, ref, out):
    static = static_check(scene, ref, out)
    imported = readback(scene, ref, out)
    return {
        "assembly_id": ref["assembly_id"],
        "instances": len(imported.instances),
        "products": len(imported.parts),
        **static,
        **axes(key, imported, ref, out),
    }
