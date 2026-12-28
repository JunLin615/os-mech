"""Installation, service access and temporary gauges on the unscaled designs."""

from copy import deepcopy

from evidence import near, read, require, write

from os_mech import Assembly


def cover(doc, folder, out):
    study = read(folder / "cover.json")
    annotated = deepcopy(doc)
    for product, datums in study["supplement"].items():
        annotated["parts"][product].setdefault("datums", {}).update(datums)
    scene = Assembly(annotated)
    request = study["request"]
    pairs = len(request["moving"]) * len(request["fixed"])
    seats = len(request["seats"])
    for direction in ("assembly", "removal"):
        report = scene.check_group_motion({**request, "direction": direction})
        write(out / f"cover-{direction}.json", report)
        require(report["status"] == "pass" and report["pair_count"] == pairs, f"{direction} travel")
        proofs = [r for r in report["pairs"] if "seat" in r]
        require(
            len(proofs) == seats
            and all(
                r["path"]["status"] == "unknown" and r["seat"]["status"] == "pass" for r in proofs
            ),
            f"{direction} seat proofs",
        )
    no_seats = scene.check_group_motion({k: v for k, v in request.items() if k != "seats"})
    write(out / "without-seats.json", no_seats)
    require(no_seats["status"] == "unknown", "Implicit contact authorization")
    return {"pairs_per_direction": pairs, "seats_per_direction": seats}


def lift(scene, doc, ref, out):
    # G4 translates as one rigid group. The rail is removed only for the
    # inter-group test. With its rail present the contact stays unresolved.
    trials = {}
    for station, deck, wanted in (
        ("Wide", False, "pass"),
        ("Wide", True, "unknown"),
        ("Tele", False, "fail"),
    ):
        removed = ["Hood", "G4_l1", "G4_r1"] + ([] if deck else ["Deck"])
        fixed = [
            n["id"]
            for n in doc["instances"]
            if n["id"] not in [*removed, "G4"] and n.get("parent") != "G4"
        ]
        request = dict(
            moving=["G4"],
            descendants=True,
            fixed=fixed,
            removed=removed,
            approach=[0, 20, 0],
            direction="removal",
            segments=2,
            refine=5,
        )
        name = station + ("-with-rail" if deck else "")
        report = scene.check_group_motion(request, positions=ref["poses"][station]["positions"])
        write(out / f"lift-{name}.json", report)
        require(
            report["status"] == wanted
            and report["pair_count"] == len(report["moving"]) * len(fixed),
            f"{name} rigid removal",
        )
        if station == "Tele":
            witness = next(
                x for x in report["pairs"] if x["moving"] == "L6_1" and x["fixed"] == "L5_2"
            )
            require(
                witness["status"] == "fail" and witness["path"]["witness"]["interference_mm3"] > 0,
                "Missing telephoto group interference",
            )
        trials[name] = {"pairs": report["pair_count"], "status": report["status"]}
    return trials


def doublet(scene, out):
    # Isolate the path through the bare barrel for the bonded pair.
    moving = ["L2", "L3"]
    request = dict(
        moving=moving,
        fixed=["barrel"],
        removed=sorted(set(scene.instances) - {*moving, "barrel"}),
        approach=[0, 0, 40],
        segments=4,
        refine=1,
    )
    report = scene.check_group_motion(request)
    write(out / "doublet.json", report)
    require(report["status"] == "fail", "Doublet insertion from the wrong end")
    row = next(p for p in report["pairs"] if p["moving"] == "L3")
    hit = row["path"]["witness"]
    near(hit["t"], 0.75, "Intermediate doublet hit")
    first = report["first_obstruction"]
    require(
        0 <= first["possible_from_t"] <= first["witness_t"] <= hit["t"]
        and first["fixed"] == "barrel",
        "Missing doublet travel interval",
    )
    near(hit["interference_mm3"], 155.369, "Doublet interference", absolute=0.001)
    return hit["interference_mm3"]


DRIVER_CONTROLS = {
    "tie0": {
        "shallow": {"insertion_mm": 0.3},
        "clocked": {"angle_deg": 30},
        "unresolved": {"refine": 0},
        "undersize": {"driver": {"bit_af_mm": 1.6}},
        "offset": {"offset_mm": [0.002, 0]},
    },
    "front_bolt0": {"oversize": {"driver": {"bit_af_mm": 2.65}}},
    "input_bolt0": {
        "oversize": {"driver": {"bit_af_mm": 2.42}},
        "bottomed": {"insertion_mm": 1.22},
    },
    "foot0": {"short": {"driver": {"reach_mm": 42}}},
}


def drivers(scene, folder, out):
    from os_mech_kit import driver_access

    results = {}
    for request in read(folder / "drivers.json"):
        target = request["target"]
        for trial, change in {"nominal": {}, **DRIVER_CONTROLS[target]}.items():
            options = {
                **request,
                **change,
                "driver": {**request["driver"], **change.get("driver", {})},
            }
            report = driver_access(scene, **options)
            name = f"{target}-{trial}"
            write(out / "drivers" / f"{name}.json", report)
            expect = {"nominal": "pass", "unresolved": "unknown"}.get(trial, "fail")
            require(report["status"] == expect, f"{name} expected {expect}")
            rows = report["access"]["pairs"]
            pairs = {r["instance"]: r for r in rows}
            require(
                pairs.keys() == scene.instances.keys() and len(rows) == len(pairs), f"{name} scope"
            )
            if trial == "shallow":
                require(
                    report["access"]["status"] == "pass"
                    and report["engagement"]["status"] == "fail",
                    "Shallow insertion must fail despite straight access",
                )
            elif target == "front_bolt0":
                if trial == "nominal":
                    near(report["endpoint"]["gap_mm"], 0.020, "M3 positive gap")
                else:
                    near(report["endpoint"]["interference_mm3"], 0.86970601175, "M3 interference")
            elif trial == "short":
                require(
                    pairs[target]["status"] == "pass" and pairs["cover0"]["status"] == "fail",
                    "Holder collision missing",
                )
                near(pairs["cover0"]["witness"]["interference_mm3"], 48.556776312, "Holder volume")
            results[name] = report["status"]
    return results


def slit(scene, doc, out):
    design = {
        "schema": "os-mech/design/1",
        "units": "mm",
        "result": "probe",
        "features": [
            {
                "id": "probe",
                "op": "box",
                "origin": [-0.018655, -0.15, -0.05],
                "size": [0.03731, 0.30, 0.10],
            }
        ],
    }
    shifts = (0, 0.010, 0.040)
    gauges = [
        {
            "id": f"beam-{i}",
            "design": design,
            "minimum_mm": 0.0008,
            "frame": {"origin": [-148, y, 24], "x": [0, 1, 0], "z": [1, 0, 0]},
        }
        for i, y in enumerate(shifts)
    ]
    signature = scene.summary()
    fast = scene.check_gauges(gauges)
    exact = scene.check_gauges(gauges, accelerate=False)
    write(out / "slit-batch.json", fast)
    write(out / "slit-exact.json", exact)
    require(signature == scene.summary(), "Gauges changed the assembly")
    require(
        fast["complete"]
        and exact["complete"]
        and fast["pair_count"] == exact["narrow_count"] == 243,
        "Missing slit probe pairs",
    )
    require(
        fast["culled_count"] > 0 and fast["requirements_id"] == exact["requirements_id"],
        "Gauge acceleration did not compare the same requirements",
    )
    require([c["status"] for c in fast["checks"]] == ["pass", "fail", "fail"], "Slit offsets")
    for a, b in zip(fast["checks"], exact["checks"], strict=True):
        for x, y in zip(a["instances"], b["instances"], strict=True):
            require(
                (x["instance"], x["status"]) == (y["instance"], y["status"]), "Gauge discrepancy"
            )
            if x["method"] == "aabb":
                require(x["lower_bound_mm"] <= y["gap_mm"] + 1e-9, "Unsafe gauge bound")
    # Shift the foil instead, keeping the temporary gauge fixed in space.
    target = dict(gauges[0], instances=["slit_foil"])
    for i, shift in enumerate(shifts):
        moved = deepcopy(doc)
        foil = next(n for n in moved["instances"] if n["id"] == "slit_foil")
        foil["frame"]["origin"][1] += shift
        report = Assembly(moved).check_gauges([target])
        write(out / f"foil-{i}.json", report)
        pair = report["checks"][0]["instances"][0]
        require(report["status"] == ("fail" if i else "pass"), "Foil alignment")
        if i:
            near(
                pair["interference_mm3"],
                [0, 0.0000499125, 0.0002749125][i],
                "Foil volume",
                absolute=1e-10,
            )
        else:
            near(pair["gap_mm"], 0.003345, "Slit clearance", absolute=1e-9)
    return {
        "pairs": fast["pair_count"],
        "exact": fast["narrow_count"],
        "culled": fast["culled_count"],
    }


def check_operations(key, folder, out, scene, doc, ref):
    results = {}
    if key in ("spectrograph", "sheet", "interferometer"):
        results["cover"] = cover(doc, folder, out)
    if key == "zoom":
        results["lift"] = lift(scene, doc, ref, out)
    if key == "lens":
        results["doublet_hit_mm3"] = doublet(scene, out)
    if key in ("lens", "published", "interferometer"):
        results["drivers"] = drivers(scene, folder, out)
    if key == "spectrograph":
        results["slit"] = slit(scene, doc, out)
    return results
