"""Physical trim selection on coaxial ears and separated bearing lands."""

import json
import math
from copy import deepcopy

import pytest

from os_mech import (
    Assembly,
    FeatureCache,
    Frame,
    IsolatedWorker,
    ModelError,
    _evidence,
    audit,
    build,
    check_group_motion,
    interfaces,
    isolation,
    model,
)


def box(name, origin, size):
    return dict(id=name, op="box", origin=origin, size=size)


def part(*features, **datums):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": list(features),
        "result": features[-1]["id"],
        "datums": datums,
    }


def bracket(frame, split=False):
    stock = box("stock", [-4, -4, 0], [8, 8, 10])
    shelf = box("shelf", [-3, -5, 2], [9, 10, 6])
    bore = dict(id="bore", op="cylinder", origin=[0, 0, -1], radius=2, height=12)
    tools = [shelf, bore]
    if split:
        tools.append(box("interrupt", [-0.25, -3, -1], [0.5, 6, 12]))
    for feature in [stock, *tools]:
        feature["frame"] = frame.to_dict()
    cut = dict(id="fork", op="combine", mode="cut", source="stock", tools=[t["id"] for t in tools])
    selector = dict(type="cylinder", point=frame.origin, axis=frame.z, radius=2, side="inner")
    return part(stock, *tools, cut, ear=selector)


def requirement(datum, expected, **kwargs):
    check = dict(
        id="check",
        kind="interface",
        datum=datum,
        expect=expected,
        tolerance_mm=1e-5,
        tolerance_deg=1e-5,
    )
    return {"schema": "os-mech/requirements/1", "units": "mm", "checks": [{**check, **kwargs}]}


@pytest.mark.parametrize("frame", [Frame.identity(), Frame([3, -7, 2], [1, 0, 0], [0, 0.6, 0.8])])
def test_signed_axial_span_uses_the_native_cylinder_and_a_local_anchor(frame):
    design = bracket(frame)
    datums = design["datums"]
    base = datums["ear"]
    datums.update(
        lower={**base, "axial_range_mm": [0.25, 1.75]},
        upper={**base, "axial_range_mm": [8, 10]},
        reversed={
            **base,
            "axis": [-c for c in frame.z],
            "point": frame.point([0, 0, 5]),
            "axial_range_mm": [3.25, 4.75],
        },
        gap={**base, "axial_range_mm": [3, 6]},
        broad={**base, "axial_range_mm": [1, 9]},
        short={**base, "axial_range_mm": [1, 3]},
        tiny={**base, "axial_range_mm": [1, 1 + 1e-9]},
    )
    solid = build(design)
    data = solid.report()["datums"]
    assert {k: v["status"] for k, v in data.items()} == {
        "ear": "ambiguous",
        "lower": "resolved",
        "upper": "resolved",
        "reversed": "resolved",
        "gap": "not_found",
        "broad": "ambiguous",
        "short": "not_found",
        "tiny": "unknown",
    }
    assert data["lower"]["candidates"] == data["reversed"]["candidates"]
    assert data["upper"]["candidates"] != data["lower"]["candidates"]
    assert len(data["broad"]["candidates"]) == 2
    assert "trim_measurements" not in data["ear"]
    spans = sorted(r["axial_span_mm"] for r in data["lower"]["trim_measurements"])
    for span, target in zip(spans, ([0, 2], [8, 10]), strict=True):
        assert span == pytest.approx(target)
    # The witness cannot rescue an ambiguous selector or reach a different ear.
    point = frame.point([2, 0, 1])
    for label, expected in [
        ("ear", "unknown"),
        ("lower", "pass"),
        ("upper", "fail"),
        ("gap", "fail"),
    ]:
        check = solid.report(requirement(label, base, surface_points=[point]))["checks"][0]
        assert check["status"] == expected
        if label == "upper":
            assert check["surface_distances_mm"] == pytest.approx([7])


def test_no_shoulder_or_partial_angle_tie_break():
    design = bracket(Frame.identity())
    selector = design["datums"]["ear"]
    selector["axial_range_mm"] = [2, 8]
    assert build(design).report()["datums"]["ear"]["status"] == "not_found"
    split = bracket(Frame.identity(), split=True)
    split["datums"]["ear"]["axial_range_mm"] = [0.25, 1.75]
    result = build(split).report()["datums"]["ear"]
    assert result["status"] == "ambiguous" and len(result["candidates"]) >= 2


@pytest.mark.parametrize("side", ["inner", "outer"])
@pytest.mark.parametrize("frame", [Frame.identity(), Frame.axis_angle([1, 3, 2], 41, [1, 4, -7])])
def test_oblique_end_uses_actual_trim_extremes_in_the_requested_axis(side, frame):
    # The clipped radius-2 cylinder ends at z = 5 - x, with maximum z = 7.
    rod = dict(
        id="rod", op="cylinder", radius=2, origin=[0, 0, 0], height=11, frame=frame.to_dict()
    )
    features = [rod]
    if side == "inner":
        features += [
            {**rod, "id": "stock", "radius": 3, "origin": [0, 0, 0.1], "height": 10},
            dict(id="ring", op="cut", left="stock", right="rod"),
        ]
    cutter = box("cutter", [-12, -12, 0], [24, 24, 24])
    cutter["frame"] = frame.compose(Frame.axis_angle([0, 1, 0], 45, [0, 0, 5])).to_dict()
    cut = dict(id="end", op="cut", left=features[-1]["id"], right="cutter")
    selector = dict(type="cylinder", point=frame.origin, axis=frame.z, radius=2, side=side)
    design = part(
        *features,
        cutter,
        cut,
        beyond={**selector, "axial_range_mm": [7.05, 7.1]},
        reverse={**selector, "axis": [-c for c in frame.z], "axial_range_mm": [-7.1, -7.05]},
        valid={**selector, "axial_range_mm": [6.7, 6.9]},
    )
    report = build(design).report(requirement("beyond", selector))
    datums = report["datums"]
    assert datums["valid"]["status"] == "resolved"
    assert datums["beyond"]["status"] == datums["reverse"]["status"] == "not_found"
    assert datums["beyond"]["trim_measurements"][0]["axial_span_mm"][1] == pytest.approx(7)
    assert datums["reverse"]["trim_measurements"][0]["axial_span_mm"][0] == pytest.approx(-7)
    assert report["status"] == "fail"
    assert _evidence.consistent(
        report, model.resolve(design), model.resolve_requirements(requirement("beyond", selector))
    )


def test_unconfirmed_axial_extremes_remain_unknown(monkeypatch):
    from os_mech import _surfaces

    class NoDistance:
        def IsDone(self):
            return False

    doc = bracket(Frame.identity())
    doc["datums"]["ear"]["axial_range_mm"] = [0.2, 1.8]
    solid = build(doc)
    monkeypatch.setattr(_surfaces, "BRepExtrema_DistShapeShape", lambda *_: NoDistance())
    datum = solid.report()["datums"]["ear"]
    assert datum["status"] == "unknown" and datum["error"]["code"] == "datum_trim_failed"


def plane(x=None):
    result = dict(type="plane", normal=[0, 0, 1], point=[0, 0, 2])
    if x is not None:
        result["interior_point_mm"] = [x, 0, 2]
    return result


def rails():
    return part(
        box("base", [-5, -4, 0], [10, 8, 2]),
        box("slot", [-1, -5, 1], [2, 10, 2]),
        dict(id="tray", op="cut", left="base", right="slot"),
        west=plane(-3),
        east=plane(3),
    )


def test_pick_requires_a_strict_interior_outside_holes_and_edges():
    spec = rails()
    spec["features"] += [
        dict(id="hole", op="cylinder", origin=[-2, 0, -1], radius=0.5, height=5),
        dict(id="drilled", op="cut", left="tray", right="hole"),
    ]
    spec["result"] = "drilled"
    spec["datums"].update(
        plain=plane(),
        hole=plane(-2),
        rim=plane(-1.5),
        slot=plane(0),
        edge=plane(1),
        off={**plane(), "interior_point_mm": [3, 0, 2.001]},
    )
    solid = build(spec)
    data = solid.report()["datums"]
    assert data["west"]["status"] == data["east"]["status"] == "resolved"
    assert data["west"]["candidates"] != data["east"]["candidates"]
    assert data["plain"]["status"] == "ambiguous"
    assert data["rim"]["status"] == data["edge"]["status"] == "unknown"
    assert data["hole"]["status"] == data["slot"]["status"] == data["off"]["status"] == "not_found"
    assert solid.report(requirement("rim", plane()))["status"] == "unknown"
    # An independent witness remains tied to the selected eastern face.
    check = requirement("east", plane(), surface_points=[[-3, 0, 2]])
    assert solid.report(check)["checks"][0]["surface_distances_mm"] == pytest.approx([4])


@pytest.mark.parametrize(
    "change",
    [
        dict(axial_range_mm=[1, 1]),
        dict(axial_range_mm=[2, 1]),
        dict(axial_range_mm=[1]),
        dict(axial_range_mm=[False, 1]),
        dict(axial_range_mm=[0, math.inf]),
        dict(interior_point_mm=[2, 0, 1]),
    ],
)
def test_cylinder_qualifiers_are_closed(change):
    spec = bracket(Frame.identity())
    spec["datums"]["ear"].update(change)
    with pytest.raises(ModelError):
        build(spec)


def test_parameters_round_trip_and_requirements_reject_selector_only_fields():
    bore = bracket(Frame.identity())["datums"]["ear"]
    selectors = {
        "ear": {**bore, "axial_range_mm": ["$lo", "$hi"]},
        "rail": {**plane(), "interior_point_mm": ["$lo", 0, 2]},
    }
    resolved = interfaces.resolve_datums(selectors, "datums", {"lo": 1, "hi": 1.8})
    assert interfaces.resolve_datums(resolved, "datums", {}) == resolved
    assert resolved["ear"]["axial_range_mm"] == [1, 1.8]
    for name, selector in resolved.items():
        with pytest.raises(ModelError):
            model.resolve_requirements(requirement(name, selector))
    for fields in (dict(axial_range_mm=[1, 2]), dict(interior_point_mm=[1, 2])):
        with pytest.raises(ModelError):
            interfaces.resolve_datums({"flat": {**plane(), **fields}}, "datums", {})


def test_cached_features_keep_bindings_specific_to_the_current_design():
    cache = FeatureCache()
    doc = bracket(Frame.identity())
    selector = doc["datums"]["ear"]
    unqualified, _ = cache.evaluate(doc)
    selector["axial_range_mm"] = [0.2, 1.8]
    lower, first = cache.evaluate(doc)
    selector["axial_range_mm"] = [8.2, 9.8]
    upper, second = cache.evaluate(doc)
    del selector["axial_range_mm"]
    original, third = cache.evaluate(doc)
    # The ambiguous starting design cannot publish a cache entry.
    assert (
        first["built"] == second["reused"] == third["reused"] == ["stock", "shelf", "bore", "fork"]
    )
    assert lower["datums"]["ear"]["candidates"] != upper["datums"]["ear"]["candidates"]
    assert len({r["design_id"] for r in (unqualified, lower, upper)}) == 3
    assert original == unqualified and original["datums"]["ear"]["status"] == "ambiguous"


def test_isolated_worker_and_replayed_trim_decision():
    doc = bracket(Frame.identity())
    expected = doc["datums"]["ear"].copy()
    doc["datums"]["ear"]["axial_range_mm"] = [0.2, 1.8]
    req = requirement("ear", expected)
    rail_req = requirement("east", plane())
    with IsolatedWorker(timeout_s=30) as worker:
        evidence, _ = worker.evaluate(doc, requirements=req)
        rail_report, _ = worker.evaluate(rails(), requirements=rail_req)
        edge = rails()
        edge["datums"]["east"] = plane(1)
        boundary, _ = worker.evaluate(edge, requirements=rail_req)
        assert boundary["status"] == "unknown"
        assert boundary["datums"]["east"]["error"]["code"] == "datum_boundary"
    assert evidence["status"] == rail_report["status"] == "pass"
    for report, design, datum, checks in (
        (evidence, doc, "ear", req),
        (rail_report, rails(), "east", rail_req),
    ):
        criteria = model.resolve_requirements(checks)
        assert _evidence.consistent(report, model.resolve(design), criteria)
        changed = deepcopy(report)
        info = changed["datums"][datum]
        for record in info["trim_measurements"]:
            if datum == "ear":
                record["axial_span_mm"] = [7, 8]
            else:
                record["interior"] = False
        assert not _evidence.consistent(changed, model.resolve(design), criteria)


@pytest.mark.parametrize("surface", ["plane", "cylinder"])
def test_worker_rejects_stale_trim_evidence_even_with_the_new_selector_and_ids(surface):
    if surface == "plane":
        doc, label = rails(), "east"
        req = requirement(label, plane(), surface_points=[[-3, 0, 2]])
        doc["datums"][label] = plane(-3)
        new = plane(3)
    else:
        doc, label = bracket(Frame.identity()), "ear"
        selector = doc["datums"][label]
        req = requirement(label, selector.copy(), surface_points=[[2, 0, 1]])
        selector["axial_range_mm"] = [0.25, 1.75]
        new = {**selector, "point": [0, 0, 8]}
    cache = FeatureCache()
    old, _ = cache.evaluate(doc, requirements=req)
    doc["datums"][label] = new
    current, stats = cache.evaluate(doc, requirements=req)
    assert old["status"] == "pass" and current["status"] == "fail"
    if surface == "cylinder":
        assert current["checks"][0]["surface_distances_mm"] == pytest.approx([7])
    request = dict(id=1, design=doc, overrides=None, requirements=req)

    def decode():
        reply = dict(id=1, report=current, stats=stats)
        return isolation._decode(json.dumps(reply).encode(), request, 256)

    assert decode()[0]["status"] == "fail"
    for key in ("checks", "status"):
        current[key] = old[key]
    for key in ("candidates", "trim_measurements"):
        current["datums"][label][key] = old["datums"][label][key]
    with pytest.raises(isolation.WorkerError, match="Malformed worker result"):
        decode()


def test_a_pick_over_a_hole_cannot_reuse_a_pass_inside_the_same_face_bounds():
    doc = bracket(Frame.identity())
    surface = dict(type="plane", point=[0, 0, 10], normal=[0, 0, 1])
    doc["datums"] = dict(roof={**surface, "interior_point_mm": [3, 0, 10]})
    criteria = requirement("roof", surface, surface_points=[[3, 0, 10]])
    cache = FeatureCache()
    old, _ = cache.evaluate(doc, requirements=criteria)
    doc["datums"]["roof"]["interior_point_mm"] = [0, 0, 10]
    current, stats = cache.evaluate(doc, requirements=criteria)
    assert old["status"] == "pass" and current["status"] == "fail"
    for key in ("status", "checks"):
        current[key] = old[key]
    for key in ("status", "candidates", "trim_measurements"):
        current["datums"]["roof"][key] = old["datums"]["roof"][key]
    request = dict(id=1, design=doc, overrides=None, requirements=criteria)
    assert not isolation._matches_input(current, stats, request)
    # Even a fresh copy of the requested pick must agree with the
    # measured point on the finite trimmed surface.
    for record in current["datums"]["roof"]["trim_measurements"]:
        record["sample_point_mm"] = [0, 0, 10]
    assert not isolation._matches_input(current, stats, request)


def test_axial_endpoint_is_required_even_with_a_plausible_enclosing_box():
    frame = Frame.axis_angle([1, 3, 2], 41, origin=[1, 4, -7])
    doc = bracket(frame)
    doc["datums"]["ear"]["axial_range_mm"] = [0.25, 1.75]
    report, stats = FeatureCache().evaluate(doc)
    request = dict(id=1, design=doc, overrides=None, requirements=None)
    assert isolation._matches_input(report, stats, request)
    record = report["datums"]["ear"]["trim_measurements"][0]
    record["axial_endpoints_mm"].reverse()
    assert not isolation._matches_input(report, stats, request)


@pytest.mark.parametrize("change", ["reversed", "short", "boolean", "distance"])
def test_worker_checks_each_trim_box_and_plane_distance(change):
    doc = rails()
    # A small normal offset is valid when the true projection lies inside.
    doc["datums"]["east"]["interior_point_mm"][2] += 5e-8
    report, stats = FeatureCache().evaluate(doc)
    request = dict(id=1, design=doc, overrides=None, requirements=None)
    assert isolation._matches_input(report, stats, request)
    datum = report["datums"]["east"]
    selected = next(r for r in datum["trim_measurements"] if r["interior"])
    if change == "distance":
        selected["plane_distance_mm"] = 0
    else:
        for row in (selected, datum["candidates"][0]):
            row["bounds_mm"]["min"] = {
                "reversed": [6, -4, 2],
                "short": [1, -4],
                "boolean": [True, -4, 2],
            }[change]
    assert not isolation._matches_input(report, stats, request)


def bridge():
    bar = part(box("bar", [-4, -2, 2], [8, 4, 1]), sole={**plane(), "normal": [0, 0, -1]})
    doc = {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {"tray": rails(), "bar": bar},
        "instances": [dict(id="bar", part="bar"), dict(id="tray", part="tray")],
    }
    seat = dict(
        id="contact",
        moving=dict(instance="bar", datum="sole"),
        fixed=dict(instance="tray", station_datums=["west", "east"]),
        stations_mm=[[-2, -1, 2], [2, 1, 2]],
    )
    return doc, dict(
        moving=["bar"], fixed=["tray"], approach=[0, 0, 4], seats=[seat], segments=1, refine=2
    )


def mate(doc, request, gap=0.00001):
    seat = request["seats"][0]
    rule = dict(
        id="both",
        relation="seats",
        left=seat["fixed"],
        right=seat["moving"],
        gap_mm=[-gap, gap],
        tolerance_deg=1e-5,
        trim_mm=1e-5,
        stations_mm=seat["stations_mm"],
    )
    policy = {
        "schema": "os-mech/audit/1",
        "units": "mm",
        "screen": {"sample_walls": False},
        "mates": [rule],
    }
    return next(c for c in audit(doc, policy)["checks"] if c["kind"] == "mate")


@pytest.mark.parametrize("direction", ["assembly", "removal"])
@pytest.mark.parametrize("extra", [{}, {"proof": "straight"}])
def test_two_bearing_lands_keep_one_motion_proof(direction, extra):
    doc, request = bridge()
    request.update(extra, direction=direction)
    scene = Assembly(doc)
    report = scene.check_group_motion(request)
    pair = report["pairs"][0]
    assert report["status"] == "pass" and pair["coverage"] == "complete"
    assert pair["path"]["status"] == "unknown"
    support = pair["seat"]["support"]
    assert support["plane_coordinate_mm"] == 2
    west, east = (support["fixed"]["lands"][name] for name in ("west", "east"))
    assert west["station_indices"] == [0] and east["station_indices"] == [1]
    assert west["interior"] == east["interior"] == [True]
    if extra:
        assert support["method"] == "opposed_faces"
        assert west["face"] != east["face"]
    assert mate(doc, request)["status"] == "pass"
    json.dumps(report, allow_nan=False)
    seat = request["seats"][0]
    seat["stations_mm"].reverse()
    swapped = scene.check_group_motion(request)
    assert swapped["status"] == "fail"
    assert swapped["request_id"] != report["request_id"]
    seat["fixed"]["station_datums"].reverse()
    assert scene.check_group_motion(request)["status"] == "pass"


def test_repeated_stations_on_two_sides_of_one_shared_definition():
    doc, request = bridge()
    doc["instances"][0].update(
        part="tray",
        frame=dict(origin=[0, 0, 4], x=[1, 0, 0], z=[0, 0, -1]),
    )
    del doc["parts"]["bar"]
    seat = request["seats"][0]
    seat["fixed"]["station_datums"].append("east")
    seat["moving"] = dict(instance="bar", station_datums=["west", "east", "east"])
    seat["stations_mm"].append([2, -1, 2])
    result = check_group_motion(doc, dict(request, proof="straight"))
    assert result["status"] == "pass"
    support = result["pairs"][0]["seat"]["support"]
    assert support["moving"]["lands"]["east"]["station_indices"] == [1, 2]
    assert support["fixed"]["lands"]["east"]["interior"] == [True, True]


def opposed(shift=0, x_sign=-1):
    doc, request = bridge()
    doc["instances"][0].update(
        part="tray", frame=dict(origin=[shift, 0, 4], x=[x_sign, 0, 0], z=[0, 0, -1])
    )
    del doc["parts"]["bar"]
    doc["parts"]["tray"]["datums"]["rail"] = plane()
    request["proof"] = "straight"
    request["seats"][0].update(
        moving=dict(instance="bar", datum="rail"),
        fixed=dict(instance="tray", datum="rail"),
        stations_mm=[[2, 1, 2]],
    )
    return doc, request


@pytest.mark.parametrize("direction", ["assembly", "removal"])
def test_straight_seat_selects_the_same_datum_in_each_occurrence_frame(direction):
    doc, request = opposed()
    request["direction"] = direction
    scene = Assembly(doc)
    report = scene.check_group_motion(request)
    assert report["status"] == "pass"
    result = report["pairs"][0]["seat"]
    for side in ("fixed", "moving"):
        assert result["trim_selection"][side] == dict(candidate_count=2, interior_matches=1)
    assert result["mate"]["measurements"][0]["trim_distances_mm"] == [0, 0]
    assert result["support"]["fixed"]["face"] != result["support"]["moving"]["face"]
    # The same world station lies on opposite rails in part coordinates.
    seat = request["seats"][0]
    seat["moving"]["datum"] = "west"
    seat["fixed"]["datum"] = "east"
    explicit = scene.check_group_motion(request)
    assert explicit["status"] == "pass"
    assert explicit["pairs"][0]["seat"]["mate"]["measurements"] == result["mate"]["measurements"]


@pytest.mark.parametrize(
    "shift,xs,bindings",
    [
        (2, [2], ["resolved", "ambiguous"]),  # moving slot
        (-2, [0], ["ambiguous", "resolved"]),  # fixed slot
        (-1, [1], ["ambiguous", "resolved"]),  # only the fixed edge
        (0, [2, -2], ["ambiguous", "ambiguous"]),  # spans both rails
    ],
)
def test_straight_seat_cannot_borrow_the_other_occurrences_choice(shift, xs, bindings):
    doc, request = opposed(shift)
    request["seats"][0]["stations_mm"] = [[x, 1, 2] for x in xs]
    report = check_group_motion(doc, request)
    assert report["status"] == "unknown" and report["reason"] == "seat_mate"
    assert report["pairs"][0]["seat"]["mate"]["binding"] == bindings


def test_multiple_interior_matches_on_one_side_prevent_a_pass(monkeypatch):
    from os_mech import _swept_faces

    doc, request = opposed(x_sign=1)
    inside = _swept_faces.interior

    def ambiguous_moving(face, inverse, stations):
        # Inject an inconclusive trim query only on the upside-down occurrence.
        if inverse.point(stations[0])[1] < 0:
            return [True] * len(stations)
        return inside(face, inverse, stations)

    monkeypatch.setattr(_swept_faces, "interior", ambiguous_moving)
    report = check_group_motion(doc, request)
    assert report["status"] == "unknown"
    result = report["pairs"][0]["seat"]
    assert result["trim_selection"]["moving"]["interior_matches"] == 2
    assert result["mate"]["binding"] == ["resolved", "ambiguous"]


def test_two_simultaneous_seats_can_select_different_rails_on_one_occurrence():
    doc, request = opposed(x_sign=1)
    doc["instances"].pop()
    request.update(fixed=[], seats=[])
    for name, x in (("left", -6), ("right", 6)):
        frame = dict(origin=[x, 0, 0], x=[1, 0, 0], z=[0, 0, 1])
        doc["instances"].append(dict(id=name, part="tray", frame=frame))
        request["fixed"].append(name)
        request["seats"].append(
            dict(
                id=name,
                moving=dict(instance="bar", datum="rail"),
                fixed=dict(instance=name, datum="rail"),
                stations_mm=[[x / 2, 1, 2]],
            )
        )
    report = check_group_motion(doc, request)
    assert report["status"] == "pass"
    left, right = (pair["seat"]["support"] for pair in report["pairs"])
    assert left["moving"]["face"] != right["moving"]["face"]
    assert left["moving"]["face"] == right["fixed"]["face"]
    assert right["moving"]["face"] == left["fixed"]["face"]


def test_legacy_straight_single_face_selection_never_overrides_an_explicit_pick():
    doc, request = bridge()
    seat = request["seats"][0]
    seat["fixed"] = dict(instance="tray", datum="west")
    seat["stations_mm"] = [[2, 1, 2]]
    request["proof"] = "straight"
    miss = check_group_motion(doc, request)
    assert miss["status"] == "fail" and miss["reason"] == "seat_mate"
    # An unqualified plane retains its ordinary single-face behavior.
    doc["parts"]["tray"]["datums"]["west"] = plane()
    ordinary = check_group_motion(doc, request)
    assert ordinary["status"] == "pass"
    selection = ordinary["pairs"][0]["seat"]["trim_selection"]["fixed"]
    assert selection == dict(candidate_count=2, interior_matches=1)
    seat["stations_mm"].append([-2, -1, 2])
    assert check_group_motion(doc, request)["status"] == "unknown"


@pytest.mark.parametrize(
    "change",
    ["merged", "erased", "missing", "ambiguous", "edge", "gap", "raised", "intruding", "step"],
)
def test_incomplete_or_unsafe_support_never_passes(change):
    doc, request = bridge()
    tray = doc["parts"]["tray"]
    seat = request["seats"][0]
    if change == "merged":
        tray["features"] = tray["features"][:1]
        tray["result"] = "base"
    elif change == "erased":
        tray["features"][1]["size"][0] = 8
    elif change == "missing":
        del tray["datums"]["east"]
    elif change == "ambiguous":
        tray["datums"]["east"] = plane()
    elif change in ("edge", "gap"):
        seat["stations_mm"][1][0] = 1 if change == "edge" else 0
    elif change == "step":
        tray["features"] += [
            box("skim", [0, -5, 1.95], [6, 10, 2]),
            dict(id="stepped", op="cut", left="tray", right="skim"),
        ]
        tray["result"] = "stepped"
        tray["datums"]["east"].update(point=[0, 0, 1.95], interior_point_mm=[3, 0, 1.95])
    else:
        doc["parts"]["bar"]["features"][0]["origin"][2] += 0.05 if change == "raised" else -0.05
    for options in ({}, {"proof": "straight"}):
        result = check_group_motion(doc, {**request, **options})
        assert result["status"] != "pass"
        if change == "intruding":
            assert result["reason"] == "interference"
            assert result["pairs"][0]["path"]["witness"]["interference_mm3"] == pytest.approx(1.2)
        if change == "raised":
            assert result["reason"] == "missing_contact"
    if change in ("merged", "step"):
        check = mate(doc, request, gap=0.1)
        assert check["status"] == "fail"
        assert check["land_checks"][1]["reason"] == (
            "duplicate_land" if change == "merged" else "noncoplanar_lands"
        )


@pytest.mark.parametrize("defect", ["none", "step", "anchor"])
def test_one_contact_cannot_mask_a_sub_witness_step_or_misplaced_anchor(defect):
    doc, request = bridge()
    tray = doc["parts"]["tray"]
    # Separate solids preserve the small step that a shallow cut might discard.
    height = 1.5 - (1e-12 if defect == "step" else 0)
    tray["features"] = [
        box("base", [-5, -4, 0], [10, 8, 1]),
        box("left", [-5, -4, 0.5], [4, 8, 1.5]),
        box("right", [1, -4, 0.5], [4, 8, height]),
        dict(id="tray", op="combine", mode="fuse", source="base", tools=["left", "right"]),
    ]
    if defect == "anchor":
        tray["datums"]["east"]["point"][2] += 1e-12
    for options in ({}, {"proof": "straight"}):
        result = check_group_motion(doc, {**request, **options})
        if defect == "none":
            assert result["status"] == "pass"
        elif defect == "step":
            assert result["status"] == "fail"
            row = result["pairs"][0]["seat"]["mate"]["land_checks"][1]
            assert row["reason"] == "noncoplanar_lands"
            assert 0 < row["measurements"][0]["signed_gap_mm"] < 1e-10
        else:
            assert result["status"] == "unknown" and result["reason"] == "datum_off_plane"


@pytest.mark.parametrize("angle", [30, 45])
@pytest.mark.parametrize("step", [0, 1e-12, 9e-8])
def test_coplanarity_is_preserved_in_oblique_part_coordinates(angle, step):
    doc, request = bridge()
    frame = Frame.axis_angle([0, 1, 0], angle)
    tray = doc["parts"]["tray"]
    tray["features"] = [
        box("base", [-5, -4, 0], [10, 8, 1]),
        box("left", [-5, -4, 0.5], [4, 8, 1.5]),
        box("right", [1, -4, 0.5], [4, 8, 1.5 - step]),
        dict(id="tray", op="combine", mode="fuse", source="base", tools=["left", "right"]),
    ]
    for feature in tray["features"][:3]:
        feature["frame"] = frame.to_dict()
    for name, datum in tray["datums"].items():
        datum["normal"] = frame.z
        for field in ("point", "interior_point_mm"):
            if name == "east":
                datum[field][2] -= step
            datum[field] = frame.point(datum[field])
    doc["instances"][1]["frame"] = frame.inverse().to_dict()
    audit_result = mate(doc, request)
    if step:
        assert audit_result["status"] == "fail"
        assert audit_result["land_checks"][1]["reason"] == "noncoplanar_lands"
    else:
        assert audit_result["status"] == "pass"


def test_unclassified_pick_cannot_hide_an_independently_observed_miss():
    doc, request = bridge()
    doc["parts"]["tray"]["datums"]["west"] = plane(-1)
    request["seats"][0]["stations_mm"][1][0] = 0
    check = mate(doc, request)
    assert check["status"] == "fail"
    unknown, failure = check["land_checks"]
    assert unknown["status"] == "unknown" and unknown["error"]["code"] == "datum_boundary"
    assert failure["status"] == "fail"


@pytest.mark.parametrize("lip,expected", [(4.25, "pass"), (4, "unknown"), (3.95, "fail")])
def test_an_unselected_overhang_still_limits_the_entire_stroke(lip, expected):
    doc, request = bridge()
    tray = doc["parts"]["tray"]
    tray["features"] += [
        box("post", [4.5, -0.5, 1], [0.5, 1, 6]),
        box("hook", [lip, -0.5, 5.125], [5 - lip, 1, 0.05]),
        dict(id="stop", op="combine", mode="fuse", source="tray", tools=["post", "hook"]),
    ]
    tray["result"] = "stop"
    for direction in ("assembly", "removal"):
        result = check_group_motion(doc, dict(request, proof="straight", direction=direction))
        assert result["status"] == expected
        if expected == "pass":
            assert result["pairs"][0]["seat"]["support"]["lateral_pairs"] > 0


@pytest.mark.parametrize(
    "names", [[], ["west"], ["west", "west"], ["west", "east", "west"], [False, "east"]]
)
def test_malformed_land_assignments_are_input_errors(names):
    doc, request = bridge()
    endpoint = request["seats"][0]["fixed"]
    endpoint["station_datums"] = names
    with pytest.raises(ModelError):
        check_group_motion(doc, request)
    endpoint.update(datum="west", station_datums=["west", "east"])
    with pytest.raises(ModelError):
        check_group_motion(doc, request)


def test_worker_rejects_a_stale_distance_on_a_fresh_band_and_off_surface_endpoints():
    doc = bracket(Frame.identity())
    selector = doc["datums"]["ear"]
    criteria = requirement("ear", selector.copy(), surface_points=[[2, 0, 1]])
    cache = FeatureCache()
    selector["axial_range_mm"] = [0.25, 1.75]
    old, _ = cache.evaluate(doc, requirements=criteria)
    selector["axial_range_mm"] = [8.25, 9.75]
    current, stats = cache.evaluate(doc, requirements=criteria)
    request = dict(id=1, design=doc, overrides=None, requirements=criteria)
    assert old["status"] == "pass" and current["status"] == "fail"
    assert isolation._matches_input(current, stats, request)
    stale = deepcopy(current)
    for key in ("surface_distances_mm", "status", "reason"):
        stale["checks"][0][key] = old["checks"][0][key]
    stale["status"] = "pass"
    assert not isolation._matches_input(stale, stats, request)
    datum = current["datums"]["ear"]
    for record in datum["trim_measurements"]:
        for point in record["axial_endpoints_mm"]:
            point[:2] = [0, 0]
    assert not isolation._matches_input(current, stats, request)


@pytest.mark.parametrize("angle", [15, 45, 60])
@pytest.mark.parametrize("reverse", [False, True])
def test_worker_checks_trim_distances_in_the_selector_frame(angle, reverse):
    frame = Frame.axis_angle([0, 1, 0], angle, [13, -8, 2])
    doc = bracket(frame)
    doc["features"][1]["size"][2] = 0.2
    selector = doc["datums"]["ear"]
    criteria = requirement("ear", selector.copy(), surface_points=[frame.point([0, 2, 1.9])])
    if reverse:
        selector.update(point=frame.point([0, 0, 4]), axis=[-v for v in frame.z])
    cache = FeatureCache()
    selector["axial_range_mm"] = [2.25, 3.75] if reverse else [0.25, 1.75]
    old, _ = cache.evaluate(doc, requirements=criteria)
    selector["axial_range_mm"] = [0.25, 1.75] if reverse else [2.25, 3.75]
    current, stats = cache.evaluate(doc, requirements=criteria)
    request = dict(id=1, design=doc, overrides=None, requirements=criteria)
    assert old["status"] == "pass" and current["status"] == "fail"
    assert current["checks"][0]["surface_distances_mm"] == pytest.approx([0.3])
    assert isolation._matches_input(current, stats, request)
    for field in ("surface_distances_mm", "status", "reason"):
        current["checks"][0][field] = old["checks"][0][field]
    current["status"] = "pass"
    assert not isolation._matches_input(current, stats, request)
