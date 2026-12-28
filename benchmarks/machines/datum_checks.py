"""Public-API bearing checks from the delivered toggle and carriage definitions."""

from copy import deepcopy
from math import isclose

from os_mech import Assembly, audit, check_group_motion


def _require(ok, message):
    if not ok:
        raise ValueError(message)


def _ears(doc):
    parts = {key: deepcopy(doc["parts"][key]) for key in ("bed", "pin")}
    instances = [i for i in doc["instances"] if i["id"] in ("bed", "pin_A")]
    body = parts["bed"]
    base = dict(type="cylinder", point=[-42, 0, 23], axis=[0, 1, 0], radius=4.03, side="inner")
    body["datums"] = {
        "left": {**base, "axial_range_mm": [-10, -7]},
        "right": {**base, "axial_range_mm": [7, 10]},
    }
    scene = Assembly({**doc, "parts": parts, "instances": instances})
    policy = {
        "schema": "os-mech/audit/1",
        "units": "mm",
        "screen": {"sample_walls": False},
        "mates": [
            dict(
                id=label,
                relation="axes",
                left=dict(instance="bed", datum=label),
                right=dict(instance="pin_A", datum="journal"),
                stations_mm=[[-42, y, 23]],
                maximum_mm=1e-5,
                trim_mm=1e-5,
                tolerance_deg=1e-5,
                diametral_mm=[0.059, 0.061],
            )
            for label, y in (("left", -8.4), ("right", 8.4))
        ],
    }
    result = audit(scene, policy)
    fits = [c for c in result["checks"] if c["kind"] == "mate"]
    _require(result["status"] == "pass" and len(fits) == 2, "Both ears must engage pin_A")
    for fit in fits:
        _require(
            fit["status"] == "pass" and isclose(fit["diametral_clearance_mm"], 0.06, abs_tol=1e-7),
            "Wrong diametral clearance",
        )
    policy["mates"][0]["stations_mm"][0][1] = 8.4
    wrong = next(c for c in audit(scene, policy)["checks"] if c.get("id") == "left")
    missed = wrong["measurements"][0]["trim_distances_mm"][0]
    _require(
        wrong["status"] == "fail" and isclose(missed, 14.8, abs_tol=1e-7), "Other ear accepted"
    )
    body["datums"] = {
        "plain": base,
        "wide": {**base, "axial_range_mm": [-9, 9]},
        "gap": {**base, "axial_range_mm": [-2, 2]},
    }
    negative = Assembly({**doc, "parts": parts, "instances": instances}).parts["bed"].report()
    bindings = {k: v["status"] for k, v in negative["datums"].items()}
    _require(
        bindings == {"plain": "ambiguous", "wide": "ambiguous", "gap": "not_found"},
        "Unsupported choice of a coaxial wall",
    )
    return {
        "assembly_id": scene.summary()["assembly_id"],
        "fits": fits,
        "wrong_station": wrong,
        "controls": bindings,
    }


def _rails(doc):
    tray = deepcopy(doc["parts"]["trough"])
    top = dict(type="plane", point=[0, 0, 14], normal=[0, 0, 1])
    tray["datums"] = {
        "near": {**top, "interior_point_mm": [45, 62, 14]},
        "far": {**top, "interior_point_mm": [45, 78, 14]},
    }
    bar = {
        "schema": "os-mech/design/1",
        "units": "mm",
        "result": "bar",
        "features": [dict(id="bar", op="box", origin=[40, 61, 14], size=[40, 18, 3])],
        "datums": {"sole": {**top, "normal": [0, 0, -1]}},
    }
    nodes = [next(i for i in doc["instances"] if i["id"] == "tray"), dict(id="bar", part="bar")]
    scene = Assembly({**doc, "parts": dict(trough=tray, bar=bar), "instances": nodes})
    seat = dict(
        id="rails",
        moving=dict(instance="bar", datum="sole"),
        fixed=dict(instance="tray", station_datums=["near", "far"]),
        stations_mm=[[50, 62, 14], [70, 78, 14]],
    )
    request = dict(
        moving=["bar"], fixed=["tray"], approach=[0, 0, 4], segments=1, refine=2, seats=[seat]
    )
    results = {}
    for direction, extra in (("assembly", {}), ("removal", {"proof": "straight"})):
        report = check_group_motion(scene, {**request, "direction": direction, **extra})
        pair = report["pairs"][0]
        _require(
            report["status"] == "pass" and pair["coverage"] == "complete", "Rail seating unresolved"
        )
        evidence = pair["seat"]
        lands = evidence["support"]["fixed"]["lands"]
        _require(
            set(lands) == {"near", "far"} and all(v["interior"] == [True] for v in lands.values()),
            "Missing rail interior",
        )
        _require(evidence["support"]["plane_coordinate_mm"] == 14, "Wrong bearing height")
        results[direction] = {
            "status": report["status"],
            "request_id": report["request_id"],
            "reason": pair["reason"],
            "lands": lands,
        }
    seat["stations_mm"][1][1] = 70
    gap = check_group_motion(scene, {**request, "proof": "straight"})
    _require(gap["status"] == "fail" and gap["reason"] == "seat_mate", "Slot counted as bearing")
    missed = gap["pairs"][0]["seat"]["mate"]["land_checks"][1]["measurements"][0][
        "trim_distances_mm"
    ][0]
    _require(isclose(missed, 5.7, abs_tol=1e-7), "Wrong distance from slot to far rail")
    return {
        "assembly_id": gap["assembly_id"],
        **results,
        "slot": {"status": gap["status"], "trim_mm": missed, "request_id": gap["request_id"]},
    }


def check(name, assembly_doc, read_fixture):
    """Use only the original assembly, with one added inspection bar for the carriage."""
    if name == "toggle":
        return {"coaxial_ears": _ears(assembly_doc)}
    if name == "carriage":
        return {"bearing_lands": _rails(assembly_doc)}
    raise ValueError(f"Unknown bearing case {name!r}")
