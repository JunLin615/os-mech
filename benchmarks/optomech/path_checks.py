"""A sparse clearance pass must survive targeted rays and discriminating controls."""

from copy import deepcopy

from evidence import near, read, require, write
from replay import compare, retrace

from os_mech import Assembly, check_paths


def fault(key, folder, source, original_roles):
    """Change a declared feature in memory, keeping the original assembly and samples."""
    doc, roles = deepcopy(source), original_roles.copy()
    parts = doc["parts"]
    if key == "lens":
        parts["retainerF"]["features"][0]["profile"]["start"][0] = 11.2
    elif key == "published":
        parts["front_cap"]["features"][0]["profile"][0][0] = 18.4
    elif key == "zoom":
        parts.update(read(folder / "initial-parts.json"))
    elif key == "spectrograph":
        feature = next(f for f in parts["bezel"]["features"] if f["id"] == "aperture")
        feature["radius"] = 4.2
    elif key == "interferometer":
        parts["insert"] = read(folder / "insert.json")
        doc["instances"].append({"id": "insert", "part": "insert"})
        roles["insert"] = "obstacle"
    elif key == "sheet":
        body = parts["housing"]["features"]
        i = next(i for i, f in enumerate(body) if f["id"] == "throat")
        body[i] = read(folder / "narrow-throat.json")
    else:
        raise ValueError(key)
    return Assembly(doc), roles


def sample(folder, state, name, live, packets):
    packet = read(folder / f"{name}.json")
    if not live:
        return packet, None
    actual = retrace(
        read(folder / "project.json"),
        read(folder / "launches.json"),
        state=state,
        targets=name == "targets",
        packets=packets,
    )
    summary = compare(actual, packet)
    # Retain historical IDs but use the new vertices for all downstream checks.
    packet["source"] = "replay/" + state + "/" + name
    packet["paths"] = [{"id": k, "vertices_mm": actual[k]} for k in packet["path_ids"]]
    return packet, summary


def screen(scene, roles, pose, packet, output, expected):
    report = check_paths(scene, packet, roles, positions=pose)
    write(output, report)
    require(report["status"] == ("blocked" if expected else "clear"), f"{output} verdict")
    rows = report["paths"]
    require([r["id"] for r in rows] == packet["path_ids"], f"{output} identity")
    require(
        report["by_path"]
        == {"blocked": len(expected), "clear": len(rows) - len(expected), "unknown": 0},
        f"{output} tally",
    )
    require(
        report["segments"] == sum(len(p["vertices_mm"]) - 1 for p in packet["paths"]),
        f"{output} segments",
    )
    total = report["segments"] * list(roles.values()).count("obstacle")
    pairs = report["pairs"]
    coverage = report["coverage"]
    require(
        coverage["convergence"] == coverage["continuous_region"] == "unchecked"
        and coverage["unresolved_pairs"] == pairs["unknown"],
        f"{output} finite coverage",
    )
    require(
        pairs["total"] == total == sum(pairs[k] for k in ("clear", "blocked", "unknown")),
        f"{output} pair coverage",
    )
    for row in rows:
        name = row["id"]
        want = expected.get(name, [])
        require(row["status"] == ("blocked" if want else "clear"), f"{output} {name} status")
        found = [
            (event["segment"], event["instance"], span["thickness_mm"])
            for event in row["events"]
            if event["status"] == "blocked"
            for span in event["intervals"]
        ]
        corrections = [(e["segment"], e["obstacle"], e["length_mm"]) for e in want]
        require(len(found) == len(corrections), f"{output} {name} crossing count")
        for a, b in zip(sorted(found), sorted(corrections), strict=True):
            require(a[:2] == b[:2], f"{output} {name} obstruction {a[:2]} vs {b[:2]}")
            near(a[2], b[2], f"{output} {name} depth {a[:2]}")
    return {
        "query_id": report["query_id"],
        "segments": report["segments"],
        "paths": len(rows),
        "by_path": report["by_path"],
        "pairs": pairs,
    }


def check_light(key, folder, out, scene, doc, reference, live):
    roles = read(folder / "roles.json")
    old, old_roles = fault(key, folder, doc, roles)
    trials = {}
    for pose, ref in reference["poses"].items():
        state = key + "/" + pose
        positions = ref["positions"]
        for name in ("paths", "targets") if key == "zoom" else ("paths",):
            packets = []
            packet, replay = sample(folder / "poses" / pose, state, name, live, packets)
            dst = out / "light" / pose
            if live:
                write(dst / (name + "-replayed.json"), packet)
                # Exercise the literal producer output as well. A historical
                # record may represent two coincident polarization branches.
                require(packets, "No optical handoff")
                replay["handoffs"] = []
                for i, raw in enumerate(packets):
                    evidence = dst / f"{name}-handoff-{i}.json"
                    write(dst / f"{name}-producer-{i}.json", raw)
                    result = screen(scene, roles, positions, raw, evidence, {})
                    result["excluded"] = len(raw["metadata"]["excluded"])
                    replay["handoffs"].append(result)
            good = screen(scene, roles, positions, packet, dst / (name + ".json"), {})
            # The original zoom cells passed every sparse launch at all three
            # stations. Eleven addressed records discriminate the revisions.
            expected = {} if key == "zoom" and name == "paths" else ref["blocked"]
            bad = screen(
                old, old_roles, positions, packet, dst / (name + "-control.json"), expected
            )
            if name == "paths":
                require(
                    (good["paths"], good["segments"]) == (ref["records"], ref["segments"]),
                    f"missing paths in {state}",
                )
            else:
                require(len(expected) == good["paths"], "undetected targeted obstruction")
            trials[pose + "/" + name] = {"design": good, "control": bad, "replay": replay}
    return trials
