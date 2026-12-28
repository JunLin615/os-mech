"""Check one released mesh and two forced overlaps on the reducer's actual gear shafts."""

from math import cos, dist, isfinite, radians

from os_mech import Assembly, analyze_intervals, audit, check_contacts, material_intervals

PAIR = ["pinion", "wheel"]
START = [14.884538204808736, 0.3172286750982407, 15.0]
END = [15.089750290803805, -0.24658689737348238, 15.0]
ALLOW = dict(left="pinion", right="wheel", reason="Diagnostic flank contact")
OPENING = 0.0001


def _require(condition, message):
    if not condition:
        raise ValueError(f"gear mesh: {message}")


def _mid(a, b):
    return [(x + y) / 2 for x, y in zip(a, b, strict=True)]


def _xyz(scene, pose, point, inside):
    """Recut each local solid through the world point with exterior endpoints."""
    margins = {}
    for gear, frame in scene.frames(pose).items():
        local = frame.inverse()
        axes = margins[gear] = []
        for axis in range(3):
            a, b = list(point), list(point)
            a[axis] -= 100
            b[axis] += 100
            cut = material_intervals(scene.parts[gear], local.point(a), local.point(b))
            _require(
                cut["status"] == ("ok" if cut["intervals"] else "empty")
                and abs(cut["length_mm"] - 200) < 1e-8,
                f"{gear} axis {axis} unresolved",
            )
            margin = max(
                (min(100 - s["start_mm"], s["end_mm"] - 100) for s in cut["intervals"]),
                default=None,
            )
            valid = margin is None or margin < -1e-6
            if inside:
                valid = margin is not None and margin > 1e-6
            _require(valid, f"{gear} axis {axis} contradicts point {point}")
            axes.append(margin)
    return dict(point_mm=point, inside_both=inside, xyz_margins_mm=margins)


def _sections(scene, pose, expected):
    segments = [
        dict(id="normal", start_mm=START, end_mm=END),
        dict(id="reverse", start_mm=END, end_mm=START),
    ]
    checks = [dict(id="shared", metric="common_mm", targets=PAIR, maximum=0)]
    for row, order in zip(segments, (PAIR, PAIR[::-1]), strict=True):
        checks.append(
            dict(id=row["id"], metric="gap_mm", targets=order, segments=[row["id"]], minimum=0)
        )
    request = {
        "schema": "os-mech/interval-analysis/1",
        "units": "mm",
        "segments": segments,
        "checks": checks,
    }
    r = analyze_intervals(scene, request, positions=pose)
    verdict = "pass" if expected > 0 else "fail"
    _require(
        r["complete"] and r["status"] == verdict and r["positions"] == pose, "interval verdict"
    )
    common, forward, reverse = r["checks"]
    for check in r["checks"]:
        _require(check["status"] == verdict, f"wrong {check['id']} criterion at {pose}")
    _require(
        [c["samples"][0]["segment"] for c in (forward, reverse)] == ["normal", "reverse"],
        "line identity",
    )
    gaps = [c["samples"][0]["value"] for c in (forward, reverse)]
    lengths = [s["value"] for s in common["samples"]]
    _require(len(lengths) == 2 and abs(gaps[0] - gaps[1]) < 1e-8, "reversal mismatch")
    for gap, length in zip(gaps, lengths, strict=True):
        _require(
            abs(gap - expected) < 1e-6 and abs(length - max(0, -gap)) < 1e-8, f"line at {pose}"
        )
    (a, b), (c, d) = [line["sequence"] for line in r["segments"]]
    _require([s["instance"] for s in (a, b, c, d)] == PAIR + PAIR[::-1], "flank order")
    _require(
        dist(a["exit_mm"], d["entry_mm"]) < 1e-8 and dist(b["entry_mm"], c["exit_mm"]) < 1e-8,
        "reversed faces",
    )
    center = _xyz(scene, pose, _mid(a["exit_mm"], b["entry_mm"]), expected < 0)
    return dict(
        pose_id=r["pose_id"],
        query_id=r["query_id"],
        gaps_mm=gaps,
        common_mm=lengths,
        midpoint=center,
    )


def _case(scene, pose, shift):
    # The flank displacement on the 20 degree line of action uses the 37.5 mm pitch radius.
    expected = -37.5 * radians(shift) * cos(radians(20))
    lines = _sections(scene, pose, expected)
    checks = [
        dict(id=a, kind="clearance", left=a, right=b, minimum_mm=0) for a, b in (PAIR, PAIR[::-1])
    ]
    raw = scene.report(
        {"schema": "os-mech/assembly-requirements/1", "units": "mm", "checks": checks},
        positions=pose,
    )
    policy = {
        "schema": "os-mech/audit/1",
        "units": "mm",
        "screen": {"sample_walls": False},
        "required": ["static_pairs"],
        "contacts": [ALLOW],
        "minimum_mm": 0,
    }
    allowed = audit(scene, policy, positions=pose)
    (static,) = [c for c in allowed["checks"] if c["kind"] == "static_pairs"]
    patch = dict(
        normal=[(b - a) / dist(START, END) for a, b in zip(START, END, strict=True)],
        stations_mm=[_mid(START, END)],
        depth_mm=0.3,
        location_tolerance_mm=1e-6,
    )
    contact = check_contacts(
        scene, [dict(**ALLOW, maximum_gap_mm=OPENING, patches=[patch])], positions=pose
    )
    _require(
        lines["pose_id"] == raw["pose_id"] == allowed["subject_id"] == contact["pose_id"],
        "mixed poses",
    )
    (pair,) = contact["pairs"]
    (sample,) = pair["patches"][0]["stations"]
    reason = "missing_contact" if shift < 0 else "common_material"
    whole = "missing_contact" if shift < 0 else pair["measurement"]["reason"]
    _require(pair["reason"] == pair["proximity"]["reason"] == whole, "wrong proximity diagnosis")
    _require(
        contact["complete"] and contact["status"] == pair["status"] == sample["status"] == "fail",
        "required contact verdict",
    )
    _require(
        sample["reason"] == reason
        and abs(sample["signed_gap_mm"] - expected) < 1e-6
        and abs(sample["common_mm"] - lines["common_mm"][0]) < 1e-8,
        "wrong local obligation",
    )
    verdict = "pass" if shift < 0 else "fail"
    _require(
        static["complete"] and static["narrow_count"] == static["pair_count"] == 1, "audit scope"
    )
    _require(
        raw["status"] == static["status"] == allowed["status"] == verdict,
        "permission masked overlap",
    )
    _require(len(static["witnesses"]) == int(shift > 0), "unexpected audit witnesses")
    for row in [*static["witnesses"], pair["measurement"]]:
        _require(row["allows_contact"] == ALLOW["reason"], "contact permission omitted")
    _require(
        [[q["left"], q["right"]] for q in raw["checks"]] == [PAIR, PAIR[::-1]], "operand order"
    )
    proofs = {}
    for row in [*raw["checks"], *static["witnesses"], pair["measurement"]]:
        _require(
            {row["left"], row["right"]} == set(PAIR) and row["status"] == verdict, "wrong pair"
        )
        volume, gap = row["interference_mm3"], row["gap_mm"]
        if shift < 0:
            _require(
                row["reason"] == "clear" and volume == 0 and abs(gap - expected) < 1e-6, "release"
            )
        elif volume > 0:
            _require(row["reason"] == "interference" and isfinite(volume) and gap == 0, "Boolean")
            if shift == 0.010:
                _require(abs(volume - 0.01736146) < 0.001, "deep interference volume")
        else:
            _require(
                shift == 0.002
                and volume == 0
                and 0 <= gap <= 1e-6
                and row["reason"] == "common_interior",
                "missing proof",
            )
            ev = row["contact_evidence"]
            _require(
                ev["method"] == "common_interior"
                and len(ev["boundary_distances_mm"]) == 2
                and all(
                    isfinite(v) and v > ev["guard_mm"] >= 1e-6 for v in ev["boundary_distances_mm"]
                ),
                "boundary ambiguity",
            )
            key = tuple(ev["point_mm"])
            if key not in proofs:
                proofs[key] = _xyz(scene, pose, ev["point_mm"], True)
            for gear, radius in zip(
                (row["left"], row["right"]), ev["boundary_distances_mm"], strict=True
            ):
                _require(
                    radius <= min(proofs[key]["xyz_margins_mm"][gear]) + 1e-6,
                    "inconsistent shell distance",
                )
    return dict(
        positions=pose,
        shift_deg=shift,
        sections=lines,
        ordinary=raw["checks"],
        allowed=static["status"],
        allowed_witnesses=static["witnesses"],
        required=pair["reason"],
        contact_query_id=contact["query_id"],
        station=sample,
        proofs=list(proofs.values()),
    )


def check(name, assembly_doc, read_fixture):
    """Derive only the two native gear instances. No additional fixture is needed."""
    _require(
        name == "reducer" and len(assembly_doc["instances"]) == 11, "expected original reducer"
    )
    full = Assembly(assembly_doc)
    rows = [r for r in assembly_doc["instances"] if r["id"] in PAIR]
    parts = {k: assembly_doc["parts"][k] for k in PAIR}
    scene = Assembly({**assembly_doc, "parts": parts, "instances": rows})
    for key in PAIR:
        _require(
            scene.instances[key] == full.instances[key] and scene.instances[key]["part"] == key,
            "instance",
        )
        _require(scene.parts[key].design_id == full.parts[key].design_id, "changed shaft")
    cases = {}
    for label, shift in (("release", -0.002), ("shallow", 0.002), ("deep", 0.010)):
        pose = {"pinion": 4.5, "wheel": 1.6777690037054245 - shift}
        _require(scene.frames(pose) == {k: full.frames(pose)[k] for k in PAIR}, "changed placement")
        cases[label] = _case(scene, pose, shift)
    return dict(
        status="pass",
        source_assembly_id=full.summary()["assembly_id"],
        assembly_id=scene.summary()["assembly_id"],
        maximum_gap_mm=OPENING,
        cases=cases,
        scope="Three prescribed gear poses, one pressure line and local XYZ sections only.",
    )
