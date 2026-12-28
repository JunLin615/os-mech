"""Service checks on full delivered assemblies and independent endpoint controls."""

from copy import deepcopy
from math import cos, isclose, sin

from os_mech import Assembly, Frame, check_service


def _expect(condition, label):
    if not condition:
        raise ValueError(f"Service check failed for {label}")


def _near(a, b):
    return isclose(a, b, abs_tol=1e-5, rel_tol=1e-8)


def _step(request, key, direction="removal", **conditions):
    # Derive all fixed obstacles from the live inventory at this step.
    spec = {k: v for k, v in request.items() if k not in ("fixed", "removed")}
    return dict(spec, id=key, direction=direction, proof="straight", requires=conditions)


def _run(scene, steps, removed=(), target=()):
    plan = dict(
        schema="os-mech/service/1",
        units="mm",
        removed=sorted(removed),
        target_removed=sorted(target),
        steps=steps,
    )
    result = check_service(scene, plan)
    _expect(result["initial_removed"] == sorted(removed), "initial inventory")
    if result["status"] == "pass":
        _expect(result["completed_steps"] == len(steps), "completed steps")
        _expect(result["final_removed"] == sorted(target), "target inventory")
        _expect(result["first_problem"] is None, "unobstructed path")
    else:
        _expect(result["completed_steps"] == 0, "no completed moves after initial failure")
        _expect(result["final_removed"] == sorted(removed), "inventory frozen on failure")
    for entry in result["steps"]:
        if "motion" not in entry:
            continue
        motion = entry["motion"]
        _expect(motion["proof"] == "straight", "straight motion enabled")
        active = set(entry["moving"])
        fixed = set(scene.instances) - set(entry["removed_before"]) - active
        pairs = {(p["moving"], p["fixed"]) for p in motion["pairs"]}
        _expect(pairs == {(a, b) for a in active for b in fixed}, "full external inventory")
        _expect(len(pairs) == len(motion["pairs"]) == motion["pair_count"], "unique pairs")
        if entry["status"] == "pass":
            _expect(
                all(p["status"] == "pass" and p["coverage"] == "complete" for p in motion["pairs"]),
                "complete motion coverage",
            )
    return result


def _summary(result):
    return {
        k: result[k]
        for k in (
            "query_id",
            "status",
            "reason",
            "pair_count",
            "completed_steps",
            "initial_removed",
            "final_removed",
        )
    }


def _seat_checks():
    """Two cutter starts, plane roundoff, trims and physical crossing controls."""
    cases = [
        # id, height, cutter start, skirt X, normal tilt, vertical shift, expected reason
        ("binary", 2, -1, None, 0, 0, None),
        ("top", 1.7, 0, None, 0, 0, None),
        ("under", 1.7, -1, None, 0, 0, None),
        ("small_tilt", 1.7, 0, None, 7.5e-17, 0, None),
        ("overhang", 2, -1, 10, 0, 0, None),
        ("split_face", 2, -1, 9, 0, 0, None),
        ("intrusion", 2, -1, 6.5, 0, 0, "interference"),
        ("raised", 2, -1, None, 0, 0.05, "missing_contact"),
        ("small_interference", 2, -1, None, 0, -0.0001, "interference"),
    ]

    def part(features, z, sign):
        plane = dict(type="plane", point=[0, 0, z], normal=[0, 0, sign])
        return dict(
            schema="os-mech/design/1",
            units="mm",
            features=features,
            result=features[-1]["id"],
            datums=dict(land=plane),
        )

    rows = {}
    for name, h, drill, skirt, tilt, shift, error in cases:
        base = part(
            [
                dict(id="body", op="cylinder", origin=[0, 0, 0], radius=8, height=h),
                dict(
                    id="pilot",
                    op="cylinder",
                    origin=[0, 0, drill],
                    radius=2.5,
                    height=h - drill + 1,
                ),
                dict(id="washer", op="cut", left="body", right="pilot"),
            ],
            h,
            1,
        )
        lid = [dict(id="sheet", op="box", origin=[-11, -10, 0], size=[22, 20, 2])]
        if skirt is not None:
            lid.extend(
                [
                    dict(id="leg", op="box", origin=[skirt, -10, -1.35], size=[1, 20, 1.5]),
                    dict(id="bent", op="fuse", left="sheet", right="leg"),
                ]
            )
        frame = Frame([0, 0, h + shift], [1, 0, 0], [0, sin(tilt), cos(tilt)])
        scene = Assembly(
            dict(
                schema="os-mech/assembly/1",
                units="mm",
                parts=dict(base=base, lid=part(lid, 0, -1)),
                instances=[
                    dict(id="base", part="base"),
                    dict(id="lid", part="lid", frame=frame.to_dict()),
                ],
            )
        )
        seat = dict(
            id="land",
            fixed=dict(instance="base", datum="land"),
            moving=dict(instance="lid", datum="land"),
            stations_mm=[[4, 0, h], [0, 4, h], [-4, 0, h]],
        )
        request = dict(moving=["lid"], approach=[0, 0, 4], segments=1, refine=3, seats=[seat])
        for direction in ("assembly", "removal"):
            key = f"{name}_{direction}"
            before, after = (["lid"], []) if direction == "assembly" else ([], ["lid"])
            check = _run(scene, [_step(request, key, direction)], before, after)
            (pair,) = check["steps"][0]["motion"]["pairs"]
            row = rows[key] = dict(status=check["status"], reason=pair["reason"])
            _expect(row["status"] == ("fail" if error else "pass"), key)
            _expect(row["reason"] == (error or "nominal_seating_only"), key)
            if not error:
                support = pair["seat"]["support"]
                _expect(_near(support["plane_coordinate_mm"], h), key)
                row["plane_mm"] = support["plane_coordinate_mm"]
                if skirt is not None:
                    _expect(support["lateral_limit"]["lower_bound_mm"] > 0, key)
            elif error == "interference":
                row["overlap_mm3"] = pair["path"]["witness"]["interference_mm3"]
                _expect(row["overlap_mm3"] > 0, key)
            else:
                _expect(check["first_problem"]["obstruction"] is None, key)
    return rows


def _chassis(doc, read_fixture):
    scene = Assembly(doc)
    request = read_fixture("native_hood_motion.json")["request"]
    caps = {f"cap{i}" for i in range(1, 5)}
    _expect(set(request["removed"]) == caps and request["moving"] == ["hood"], "hood scope")
    _expect(request["approach"] == [0, 0, 80], "hood stroke")
    lift = _step(request, "lift")
    replace = _step(request, "replace", "assembly", completed=["lift"], removed=sorted(caps))
    result = _run(scene, [lift, replace], caps, caps)
    _expect(result["status"] == "pass", "released hood")
    a, b = [s["motion"] for s in result["steps"]]
    _expect(
        a["end_frames"] == b["start_frames"] and b["end_frames"] == a["start_frames"],
        "reversed hood frames",
    )
    limits = {}
    for motion in (a, b):
        _expect(set(motion["fixed"]) == set(request["fixed"]), "hood fixed set")
        seats = {p["fixed"]: p["seat"] for p in motion["pairs"] if "seat" in p}
        _expect(set(seats) == {f"tie{i}" for i in range(1, 5)}, "all four supports")
        clearance = {}
        for tie, seat in seats.items():
            support = seat["support"]
            _expect(_near(support["plane_coordinate_mm"], 62), tie)
            clearance[tie] = support["lateral_limit"]["lower_bound_mm"]
            _expect(clearance[tie] > 0, tie)
        limits[motion["direction"]] = clearance

    # Leave the screw in the actual collision inventory in both directions.
    retained = caps - {"cap1"}
    blocked = {}
    for direction in ("removal", "assembly"):
        if direction == "removal":
            bad = _run(scene, [lift, replace], retained, retained)
            next_step = bad["steps"][1]
            _expect(
                next_step["status"] == "not_run" and next_step["blocked_by"] == "lift",
                "blocked replacement",
            )
        else:
            bad = _run(scene, [_step(request, "replace", direction)], retained | {"hood"}, retained)
        _expect(bad["status"] == "fail" and bad["reason"] == "interference", direction)
        hit = bad["first_problem"]["obstruction"]
        _expect((hit["moving"], hit["fixed"]) == ("hood", "cap1"), direction)
        _expect(0 <= hit["possible_from_t"] <= hit["witness_t"] <= 1, "hood hit bracket")
        pairs = bad["steps"][0]["motion"]["pairs"]
        witness = next(p for p in pairs if p["fixed"] == "cap1")["path"]["witness"]
        _expect(
            witness["interference_mm3"] > 0 and _near(witness["t"], hit["witness_t"]), direction
        )
        blocked[direction] = dict(**_summary(bad), hit=hit, overlap_mm3=witness["interference_mm3"])
    return dict(
        hood_cycle=_summary(result),
        lateral_bounds_mm=limits,
        retained_cap1=blocked,
        seat_stability=_seat_checks(),
    )


def _carriage(doc, read_fixture):
    home = Assembly(doc)
    wire = read_fixture("evidence/wire_lift.json")["request"]
    head = read_fixture("evidence/head_lift.json")["request"]
    screws = {key for key in home.instances if key.startswith("board_")}
    _expect(len(screws) == 4 and set(head["removed"]) == screws | {"ribbon"}, "board screws")
    _expect(wire["moving"] == ["ribbon"] and wire["approach"] == [0, 0, 50], "ribbon stroke")
    _expect(head["moving"] == ["reader"] and head["approach"] == [0, 0, 35], "reader stroke")
    _expect(home.positions()["slide"] == 0, "carriage parked at centre")

    # Simulate the real, fully connected pose before touching the ribbon.
    # The travel check uses zero minimum so an initial touch cannot masquerade
    # as the positive volume overlap reached during the lift.
    lift = dict(moving=["ribbon"], approach=[0, 0, 0.1], segments=1, refine=0)
    early = _run(home, [_step(lift, "premature")], target=["ribbon"])
    _expect(early["status"] == "fail" and early["reason"] == "interference", "premature lift")
    pairs = early["steps"][0]["motion"]["pairs"]
    hits = {p["fixed"]: p["path"]["witness"] for p in pairs if p["status"] == "fail"}
    _expect(set(hits) == {"reader", "terminal"}, "both ribbon sockets")
    overlaps = {}
    for name, hit in hits.items():
        # Both sockets cover a 6 by 10 mm strip. The sampled rise is 0.1 * t.
        dz = 0.1 * hit["t"]
        volume = hit["interference_mm3"]
        _expect(0 < dz <= 0.1 and volume > 0 and _near(volume, 6 * 10 * dz), name)
        overlaps[name] = dict(lift_mm=dz, overlap_mm3=volume)

    absent = screws | {"ribbon"}
    premature = _step(head, "reader_first", removed=sorted(absent))
    rejected = _run(home, [premature], screws, screws | {"reader"})
    _expect(
        rejected["status"] == "fail"
        and rejected["reason"] == "unmet_preconditions"
        and rejected["pair_count"] == 0,
        "ribbon removal prerequisite",
    )
    _expect(rejected["steps"][0]["missing"]["removed"] == ["ribbon"], "missing ribbon removal")

    # This fixture starts after unlatching, unplugging and the first 0.1 mm
    # of separation. No service step claims to prove how it reached this pose.
    unplugged = deepcopy(doc)
    ribbon = next(item for item in unplugged["instances"] if item["id"] == "ribbon")
    _expect(home.frames()["ribbon"] == Frame(), "original ribbon pose")
    origin = [26, 0, 0.1]
    ribbon["frame"] = Frame(origin).to_dict()
    scene = Assembly(unplugged)
    _expect(scene.frames()["ribbon"] == Frame(origin), "unplugged ribbon pose")
    remove = _step(wire, "wire", present=["reader"])
    standalone = _run(scene, [remove], target=["ribbon"])
    _expect(standalone["status"] == "pass", "ribbon with all board screws installed")
    motion = standalone["steps"][0]["motion"]
    _expect(set(motion["fixed"]) == set(wire["fixed"]), "ribbon fixed set")
    _expect(motion["start_frames"]["ribbon"]["origin"] == origin, "ribbon lift start")
    _expect(_near(motion["end_frames"]["ribbon"]["origin"][2], 50.1), "ribbon lift end")
    lower = min(p["path"]["lower_bound_mm"] for p in motion["pairs"])
    _expect(lower >= wire["minimum_mm"] and _near(wire["minimum_mm"], 0.02), "wire clearance")

    # The two-step plan starts with just the four board screws already removed.
    remove_reader = _step(head, "reader", removed=sorted(absent), completed=["wire"])
    plan = _run(scene, [remove, remove_reader], screws, absent | {"reader"})
    _expect(plan["status"] == "pass" and plan["pose_id"] != early["pose_id"], "staged removal")
    first, second = plan["steps"]
    _expect(set(first["removed_after"]) == set(second["removed_before"]) == absent, "handoff")
    _expect(set(second["motion"]["fixed"]) == set(head["fixed"]), "reader fixed set")
    (support,) = [p for p in second["motion"]["pairs"] if "seat" in p]
    _expect(support["fixed"] == "slide" and support["seat"]["status"] == "pass", "reader deck")
    _expect(_near(support["seat"]["support"]["plane_coordinate_mm"], 30), "deck station")
    return dict(
        unplugged_origin_mm=origin,
        assumption="Ribbon unplugged and separated before the checked lift",
        wire_with_screws=dict(**_summary(standalone), lower_bound_mm=lower),
        wire_then_reader=dict(
            **_summary(plan), step_pairs=[s["motion"]["pair_count"] for s in plan["steps"]]
        ),
        reader_first=_summary(rejected),
        premature_lift=dict(
            **_summary(early),
            sockets=overlaps,
            unresolved=[p["fixed"] for p in pairs if p["status"] == "unknown"],
        ),
    )


def check(name, assembly_doc, read_fixture):
    """Read only the input request of each fixture relative to its result directory."""
    if name == "chassis":
        _expect(len(assembly_doc["instances"]) == 51, "complete chassis assembly")
        return _chassis(assembly_doc, read_fixture)
    if name == "carriage":
        _expect(len(assembly_doc["instances"]) == 59, "complete carriage assembly")
        return _carriage(assembly_doc, read_fixture)
    raise ValueError(f"Unknown service case {name!r}")
