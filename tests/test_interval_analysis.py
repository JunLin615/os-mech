"""Directed finite interval algebra, explicit acceptance and incomplete evidence."""

import json
import math
from copy import deepcopy
from decimal import Decimal, localcontext
from random import Random

import pytest

from os_mech import Assembly, Frame, ModelError, example, probe_segments
from os_mech._interval_precision import refine_paths
from os_mech._interval_reduce import _common, _union, reduce_report
from os_mech.intervals import LIMITS, analyze_intervals


def _segment(name, x0=-20, x1=20, y=0, z=9):
    return {"id": name, "start_mm": [x0, y, z], "end_mm": [x1, y, z]}


def _request(*segments, **fields):
    return {
        "schema": "os-mech/interval-analysis/1",
        "units": "mm",
        "segments": list(segments) or [_segment("cross")],
        **fields,
    }


def _check(name, metric, *targets, **fields):
    return {"id": name, "metric": metric, "targets": list(targets), **fields}


def _part(**feature):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": [{"id": "stock", **feature}],
        "result": "stock",
    }


def _box(x0, x1, y0=-2, y1=2):
    return _part(op="box", origin=[x0, y0, 8], size=[x1 - x0, y1 - y0, 2])


def _round_stock(kind, radius):
    if kind == "sphere":
        return _part(op=kind, radius=radius, center=[0, 0, 9])
    return _part(op=kind, radius=radius, origin=[0, 0, 8], height=2)


def _cone(radius, slope=1):
    return _part(
        op="revolve",
        profile=[[0, -2], [radius - 2 * slope, -2], [radius + 2 * slope, 2], [0, 2]],
    )


def _torus():
    return _part(
        op="revolve",
        profile={
            "start": [6, 9],
            "segments": [
                {"arc": {"through": [8, 11], "to": [10, 9]}},
                {"arc": {"through": [8, 7], "to": [6, 9]}},
            ],
        },
    )


def _scene(**parts):
    return Assembly(
        {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": parts,
            "instances": [{"id": name, "part": name} for name in parts],
        }
    )


def _checks(report):
    assert json.loads(json.dumps(report, allow_nan=False)) == report
    return {check["id"]: check for check in report["checks"]}


def _values(check):
    return [sample["value"] for sample in check["samples"]]


def _pairs(spans):
    return [(span["start_mm"], span["end_mm"]) for span in spans]


def test_example_preserves_raw_probe_and_binds_assembly_pose_scope_and_criteria():
    scene = Assembly(example("barrel.json"))
    request = _request(
        _segment("ring-wall"),
        source="rev3",
        instances=["ring"],
        checks=[_check("two-walls", "span_count", "ring", minimum=2, maximum=2)],
    )
    before = deepcopy(request)
    report = analyze_intervals(scene, request)
    assert report["schema"] == "os-mech/interval-report/1"
    assert report["complete"] and report["status"] == "pass" and before == request
    probe = probe_segments(scene, request["segments"], instances=["ring"])
    assert probe == report["probe"] and probe["status"] == "blocked"
    evidence = refine_paths(scene, probe, {})
    assert report == reduce_report(probe, request, omissions={}, refined=evidence)
    assert report["assembly_id"] == scene.report()["assembly_id"]
    assert report["pose_id"] == scene.report()["pose_id"]
    assert report["probe_id"] == probe["query_id"]
    moved = analyze_intervals(scene, request, positions={"ring": 20})
    assert moved["status"] == "fail" and _values(moved["checks"][0]) == [0]
    assert moved["pose_id"] != report["pose_id"] and moved["query_id"] != report["query_id"]
    assert moved["assembly_id"] == report["assembly_id"]
    assert moved["request_id"] == report["request_id"]
    assert analyze_intervals(scene, request) == report
    request["source"] = "rev4"
    changed = analyze_intervals(scene, request)
    assert changed["request_id"] != report["request_id"] and report["source"] == "rev3"
    request["checks"][0]["minimum"] = 1
    relaxed = analyze_intervals(scene, request)
    assert relaxed["query_id"] != changed["query_id"] and changed["checks"][0]["minimum"] == 2
    assert relaxed["probe"] == changed["probe"] == probe


def test_two_walls_and_three_way_common_length_are_not_envelopes_or_sums_of_engagement():
    ring = example("barrel.json")["parts"]["retainer"]
    # The free retainer's Z range is 0..2. Shift its profile to match both boxes.
    for point in ring["features"][0]["profile"]:
        point[1] += 8
    scene = _scene(ring=ring, core=_box(-8, 8), pad=_box(-7.75, 7.5))
    report = analyze_intervals(
        scene,
        _request(
            _segment("forward"),
            _segment("reverse", 20, -20),
            groups={"fill": ["core", "pad"]},
            checks=[
                _check("through", "total_mm", "ring", minimum=4),
                _check("one", "continuous_mm", "ring", minimum=3),
                _check("gap", "gap_mm", {"id": "ring", "span": 0}, {"id": "ring", "span": 1}),
                _check("sum", "common_mm", "ring", "fill", minimum=2),
                _check("connected", "common_continuous_mm", "ring", "fill", minimum=1.5),
                _check("all", "common_mm", "ring", "core", "pad"),
                _check("joined", "union_mm", "ring", "core", "pad"),
                _check("joint", "union_continuous_mm", "fill", "ring"),
            ],
        ),
    )
    assert report["status"] == "fail" and report["complete"]
    checks = _checks(report)
    assert {k: _values(v) for k, v in checks.items()} == {
        "through": [4, 4],
        "one": [2, 2],
        "gap": [14, 14],
        "sum": [2, 2],
        "connected": [1, 1],
        "all": [1.25, 1.25],
        "joined": [18, 18],
        "joint": [18, 18],
    }
    assert checks["sum"]["status"] == "pass"
    assert checks["connected"]["worst"]["margin"] == -0.5
    forward, reverse = report["segments"]
    assert _pairs(forward["common"]["spans"]) == [(12.25, 13), (27, 27.5)]
    assert _pairs(reverse["common"]["spans"]) == [(12.5, 13), (27, 27.75)]
    assert forward["common"]["shortest_mm"] == reverse["common"]["shortest_mm"] == 0.5
    assert _pairs(forward["union"]["spans"]) == [(11, 29)]
    assert forward["layers"]["fill"]["total_mm"] == 16
    assert forward["layers"]["ring"]["gaps_mm"] == [14]
    assert [s["instance"] for s in forward["sequence"]] == ["ring", "core", "pad", "ring"]
    assert forward["sequence"][-1]["span_index"] == 1
    assert forward["sequence"][-1]["event_index"] == forward["sequence"][0]["event_index"]
    assert forward["common"]["spans"][0]["entry_mm"] == reverse["common"]["spans"][-1]["exit_mm"]


def test_directed_order_and_gap_check_every_layer_including_missing_extra_and_reversed():
    scene = _scene(
        front=_box(0, 2), mid=_box(2, 4, -0.5, 2), back=_box(6, 8), shim=_box(4.5, 5.5, 0.5, 2)
    )
    request = _request(
        _segment("normal"),
        _segment("reverse", 20, -20),
        _segment("missing", y=-1),
        _segment("extra", y=1),
        groups={"pair": ["front", "mid"]},
        checks=[
            _check("stack", "ordered", "front", "mid", "back"),
            _check("backwards", "ordered", "back", "pair", segments=["reverse"]),
            _check("gap", "gap_mm", "mid", "back", minimum=0),
            _check("swap", "gap_mm", "back", "mid", minimum=2, maximum=2, segments=["reverse"]),
            _check("additional", "span_count", "shim", maximum=0),
        ],
    )
    report = analyze_intervals(scene, request)
    checks = _checks(report)
    normal, reverse, missing, extra = checks["stack"]["samples"]
    assert normal["status"] == "pass" and normal["gaps_mm"] == [0, 2]
    assert reverse["reason"] == "wrong_order"
    assert missing["reason"] == "missing_layer" and missing["missing"] == ["mid"]
    assert extra["reason"] == "extra_layer" and extra["extra"] == ["shim"]
    assert checks["backwards"]["status"] == checks["swap"]["status"] == "pass"
    assert _values(checks["gap"]) == [2, -6, None, 2]
    assert checks["gap"]["samples"][2]["reason"] == "missing_layer"
    assert checks["gap"]["worst"]["segment"] == "reverse"
    assert not checks["gap"]["extrema"]["complete"]
    assert checks["additional"]["worst"]["segment"] == "extra"
    assert report["segments"][0]["layers"]["pair"]["continuous_mm"] == 4
    assert report["segments"][0]["gaps_mm"] == [0, 2]
    assert report["segments"][0]["common"]["span_count"] == 0


@pytest.mark.parametrize("delta", (-1e-7, 0, 1e-7))
def test_no_tolerance_bridges_a_real_gap_or_erases_a_measured_overlap(delta):
    scene = _scene(a=_box(0, 2), b=_box(2 + delta, 4))
    report = analyze_intervals(
        scene,
        _request(
            checks=[
                _check("order", "ordered", "a", "b"),
                _check("distance", "gap_mm", "a", "b", minimum=0),
            ]
        ),
    )
    row = report["segments"][0]
    assert row["union"]["span_count"] == (2 if delta > 0 else 1)
    assert row["common"]["total_mm"] == pytest.approx(max(0, -delta), abs=1e-12)
    assert row["gaps_mm"] == pytest.approx([delta], abs=1e-12)
    assert report["status"] == ("fail" if delta < 0 else "pass")
    if delta < 0:
        assert report["checks"][0]["worst"]["reason"] == "overlapping_layers"


def _both(a, b, **fields):
    return _request(
        {"id": "go", "start_mm": a, "end_mm": b},
        {"id": "back", "start_mm": b, "end_mm": a},
        checks=[
            _check("joined", "union_continuous_mm", "a", "b", minimum=3),
            _check("clear", "common_mm", "a", "b", maximum=0),
            _check("order", "ordered", "a", "b", segments=["go"]),
            _check("distance", "gap_mm", "b", "a", minimum=0, segments=["back"]),
        ],
        **fields,
    )


def _assert_join(report, sign):
    assert report["complete"] and report["status"] == ("pass" if sign == 0 else "fail")
    checks = _checks(report)
    for name, check in checks.items():
        failed = sign > 0 if name == "joined" else sign < 0
        expected = "fail" if failed else "pass"
        assert all(sample["status"] == expected for sample in check["samples"])
    go, back = report["segments"]
    assert go["gaps_mm"] == back["gaps_mm"] == _values(checks["distance"])
    for row in (go, back):
        assert row["union"]["span_count"] == (2 if sign > 0 else 1)
        assert row["common"]["total_mm"] == max(0, -row["gaps_mm"][0])


@pytest.mark.parametrize(
    "far,delta", [(1e8, 5e-9), (1e8, -5e-9), (1e8, 0), (20, 1e-15), (20, -1e-15)]
)
@pytest.mark.parametrize("slope", [0, 0.2])
def test_separation_smaller_than_one_station_ulp_survives_reversal(far, delta, slope):
    scene = _scene(a=_box(0, 2), b=_box(2 + delta, 4 + delta))
    request = _both([-far, -far * slope, 9], [8, 8 * slope, 9], groups={"stack": ["a", "b"]})
    report = analyze_intervals(scene, request)
    assert report["probe"] == probe_segments(scene, request["segments"])
    _assert_join(report, delta)
    forward, reverse = report["segments"]
    expected = (2 + delta - 2) * math.hypot(1, slope)
    assert forward["gaps_mm"] == pytest.approx([expected], abs=1e-28)
    assert forward["layers"]["stack"] == forward["union"]
    assert forward["sequence"][1]["entry_mm"] == reverse["sequence"][0]["exit_mm"]
    assert forward["sequence"][1]["entry_mm"][0] == 2 + delta


def test_rounded_station_cannot_hide_a_negative_acceptance_margin():
    scene = _scene(b=_box(2 + 5e-9, 4))
    request = _request(
        _segment("go", -1e8, 8),
        checks=[_check("first", "start_mm", "b", maximum=1e8 + 2)],
    )
    check = _checks(analyze_intervals(scene, request))["first"]
    assert check["worst"]["value"] == check["maximum"]
    assert check["status"] == "fail" and check["worst"]["margin"] == 2 - (2 + 5e-9)


def test_oblique_length_is_not_rounded_before_applying_station_and_thickness_limits():
    scene = _scene(a=_box(2, 4))
    a, b = [-1e8, -1, 9], [8, 0, 9]
    request = _request(
        {"id": "go", "start_mm": a, "end_mm": b},
        {"id": "back", "start_mm": b, "end_mm": a},
        checks=[
            _check("entry", "start_mm", "a", segments=["go"], maximum=100000002),
            _check("width", "total_mm", "a", maximum=2),
            _check("minimum", "shortest_mm", "a", minimum=2),
        ],
    )
    report = analyze_intervals(scene, request)
    assert report["complete"] and report["status"] == "fail"
    checks = _checks(report)
    with localcontext() as ctx:
        ctx.prec = 80
        excess = (1 + Decimal(1) / 100000008**2).sqrt() - 1
        for key, distance in (("entry", 100000002), ("width", 2)):
            for sample in checks[key]["samples"]:
                assert sample["status"] == "fail" and sample["value"] == distance
                assert sample["margin"] == float(-distance * excess)
    assert checks["minimum"]["status"] == "pass"
    assert checks["minimum"]["worst"]["margin"] == -checks["width"]["worst"]["margin"]


def test_unresolved_irrational_limit_does_not_certify_a_rounded_equality():
    scene = _scene(a=_box(2, 4))
    request = _request(
        {"id": "s", "start_mm": [-1e8, -1e-32, 9], "end_mm": [8, 0, 9]},
        checks=[
            _check("tight", "start_mm", "a", maximum=100000002),
            _check("loose", "start_mm", "a", maximum=100000003),
        ],
    )
    report = analyze_intervals(scene, request)
    assert report["status"] == "unknown" and not report["complete"]
    checks = _checks(report)
    assert checks["tight"]["worst"]["reason"] == "station_precision"
    assert checks["tight"]["worst"]["margin"] is None and not checks["tight"]["extrema"]["complete"]
    assert checks["loose"]["status"] == "pass"


@pytest.mark.parametrize("far,delta", [(1e8, 5e-9), (1e8, -5e-9), (20, -1e-15), (20, 0)])
def test_clipping_does_not_promote_nearby_face_to_finite_limit(far, delta):
    scene = _scene(stock=_box(0, 2 + delta))
    request = _request(
        _segment("go", -far, 2),
        _segment("back", 2, -far),
        checks=[_check("length", "total_mm", "stock", minimum=2)],
    )
    report = analyze_intervals(scene, request)
    assert report["complete"]
    check = _checks(report)["length"]
    assert _values(check) == [min(2, 2 + delta)] * 2
    assert all(row["status"] == ("fail" if delta < 0 else "pass") for row in check["samples"])
    go, back = report["segments"]
    assert go["sequence"][0]["at_end"] == back["sequence"][0]["at_start"] == (delta >= 0)


@pytest.mark.parametrize(
    "angle,delta", [(1, 0), (10, 0), (42, 0), (70, 0), (42, 5e-9), (42, -5e-9)]
)
def test_exact_composed_contact_of_rotated_repeated_parts(angle, delta):
    frame = Frame.axis_angle((1, 2, 3), angle, origin=(21, 51, 2))
    next_frame = frame.compose(Frame(origin=(2 + delta, 0, 0)))
    scene = {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {"pad": _box(0, 2)},
        "instances": [
            {"id": "a", "part": "pad", "frame": frame.to_dict()},
            {"id": "b", "part": "pad", "frame": next_frame.to_dict()},
        ],
    }
    request = _both(frame.point((-10, 0, 9)), frame.point((10, 0, 9)))
    report = analyze_intervals(scene, request)
    _assert_join(report, delta)
    assert report["segments"][0]["gaps_mm"] == pytest.approx([delta], abs=1e-13)


@pytest.mark.parametrize("kind", ["sphere", "cylinder"])
@pytest.mark.parametrize("delta,y", [(5e-9, 0), (-5e-9, 0), (0, 0), (5e-9, 0.25), (-5e-9, 0.25)])
def test_round_surfaces_on_a_long_line_use_locally_confirmed_crossings(kind, delta, y):
    def part(x):
        if kind == "sphere":
            return _part(op=kind, center=[x, 0, 9], radius=1)
        return _part(op=kind, origin=[x, 0, 8], radius=1, height=2)

    width = 2 * math.sqrt(1 - y * y)
    scene = _scene(a=part(1), b=part(1 + width + delta))
    report = analyze_intervals(scene, _both([-1e4, y, 9], [8, y, 9]))
    _assert_join(report, delta)
    assert report["segments"][0]["gaps_mm"] == pytest.approx([delta], abs=1e-13)


@pytest.mark.parametrize("kind", ["sphere", "cylinder"])
def test_oblique_diameter_keeps_exact_width_despite_irrational_stations(kind):
    scene = _scene(a=_round_stock(kind, 1))
    request = _request(
        {"id": "go", "start_mm": [-5, -5, 9], "end_mm": [5, 5, 9]},
        {"id": "back", "start_mm": [5, 5, 9], "end_mm": [-5, -5, 9]},
        checks=[_check("width", "continuous_mm", "a", minimum=2, maximum=2)],
    )
    report = analyze_intervals(scene, request)
    assert report["status"] == "pass" and _values(_checks(report)["width"]) == [2, 2]


@pytest.mark.parametrize("kind", ["sphere", "cylinder"])
@pytest.mark.parametrize("x", [0.0046904156316733515, 0.004690415631732884])
def test_shallow_chord_resolves_both_sides_of_a_nearby_plane_in_either_direction(kind, x):
    y = 9.9999989
    with localcontext() as ctx:
        ctx.prec = 80
        half_chord = (100 - Decimal(y) ** 2).sqrt()
        gap = float(Decimal(x) - half_chord)
    scene = _scene(a=_round_stock(kind, 10), b=_box(x, x + 2, y - 2, y + 2))
    request = _both([-12, y, 9], [12, y, 9])
    request["checks"][0]["minimum"] = 2.005
    request["checks"].append(_check("chord", "total_mm", "a", minimum=2 * float(half_chord)))
    report = analyze_intervals(scene, request)
    assert report["probe"] == probe_segments(scene, request["segments"])
    assert report["complete"] and report["status"] == "fail"
    checks = _checks(report)
    assert checks["joined"]["status"] == ("fail" if gap > 0 else "pass")
    assert checks["clear"]["status"] == ("pass" if gap > 0 else "fail")
    assert checks["order"]["status"] == checks["distance"]["status"] == checks["clear"]["status"]
    assert checks["chord"]["status"] == "fail" and checks["chord"]["worst"]["margin"] < 0
    for row in report["segments"]:
        assert row["gaps_mm"] == [gap]
        assert row["common"]["total_mm"] == max(0, -gap)
    go, back = report["segments"]
    point = go["sequence"][0]["exit_mm"]
    assert point == back["sequence"][1]["entry_mm"] == [float(half_chord), y, 9]


@pytest.mark.parametrize("kind", ["sphere", "cylinder"])
@pytest.mark.parametrize("n,x", [(2000, 1.93011), (3000, 2.363876)])
@pytest.mark.parametrize("clip", [False, True])
def test_large_radius_crossing_disagreement_cannot_certify_continuity_or_clips(kind, n, x, clip):
    radius = 1000000
    y = radius - n * 2**-30
    part = _round_stock(kind, radius)
    with localcontext() as ctx:
        ctx.prec = 80
        half_chord = (radius**2 - Decimal(y) ** 2).sqrt()
        gap = Decimal(x) > half_chord
        assert gap == (n == 2000)
    if clip:
        scene = _scene(a=part)
        start, end = 0, x
        bounds = {"minimum": 1.930105} if gap else {"maximum": 2.363874}
        check = _check("length", "total_mm", "a", **bounds)
    else:
        scene = _scene(a=part, b=_box(x, x + 2, y - 2, y + 2))
        start, end = -radius - 2, radius + 2
        check = (
            _check("joined", "union_continuous_mm", "a", "b", minimum=5)
            if gap
            else _check("clear", "common_mm", "a", "b", maximum=0)
        )
    request = _request(
        _segment("go", start, end, y), _segment("back", end, start, y), checks=[check]
    )
    report = analyze_intervals(scene, request)
    assert report["probe"] == probe_segments(scene, request["segments"])
    for sample in _checks(report)[check["id"]]["samples"]:
        # A kernel that resolves the crossing may reject the limit directly.
        if sample["status"] == "unknown":
            assert sample["issues"][0]["reason"] == "station_precision"
            assert sample["value"] is None and sample["margin"] is None
        else:
            assert sample["status"] == "fail" and sample["margin"] < 0


@pytest.mark.parametrize("x", [0.20248452231273598, 0.20248453710752658])
def test_nearly_tangent_cone_resolves_a_small_gap_or_overlap_in_both_directions(x):
    radius, y = 10000, 9999.99999795
    with localcontext() as ctx:
        ctx.prec = 80
        gap = float(Decimal(x) - (radius**2 - Decimal(y) ** 2).sqrt())
    scene = _scene(a=_cone(radius), b=_part(op="box", origin=[x, y - 2, -1], size=[2, 4, 2]))
    request = _both([-10004, y, 0], [10004, y, 0])
    request["checks"][0]["minimum"] = 2.2
    report = analyze_intervals(scene, request)
    assert report["probe"] == probe_segments(scene, request["segments"])
    _assert_join(report, gap)
    for row in report["segments"]:
        assert row["gaps_mm"] == [gap]


@pytest.mark.parametrize("slope", [-1, 1])
@pytest.mark.parametrize("dx,dz", [(2, 1), (1, 1.5)])
def test_oblique_cone_crossing_matches_the_halfway_point_for_both_tapers(slope, dx, dz):
    a, b = [10 - dx, 0, -slope * dz], [10 + dx, 0, slope * dz]
    scene = _scene(a=_cone(10, slope))
    request = _request(
        {"id": "go", "start_mm": a, "end_mm": b},
        {"id": "back", "start_mm": b, "end_mm": a},
        checks=[_check("length", "total_mm", "a", minimum=1.8, maximum=2.3)],
    )
    report = analyze_intervals(scene, request)
    assert report["status"] == "pass" and report["complete"]
    widths = _values(_checks(report)["length"])
    assert widths[0] == widths[1] == pytest.approx(math.hypot(dx, dz), abs=1e-13)


def test_unresolved_cone_angle_cannot_promote_a_nearby_plane_to_a_join():
    y, x = 9.9999989, 0.004690415632222607
    scene = _scene(a=_cone(10), b=_part(op="box", origin=[x, y - 2, -1], size=[2, 4, 2]))
    request = _request(
        _segment("go", -14, 14, y, 0),
        _segment("back", 14, -14, y, 0),
        checks=[_check("joined", "union_continuous_mm", "a", "b", minimum=2.005)],
    )
    report = analyze_intervals(scene, request)
    assert report["status"] == "unknown" and not report["complete"]
    for row in report["segments"]:
        assert row["issues"][0]["reason"] == "station_precision"
        assert row["layers"]["b"]["status"] == "ok" and row["union"]["spans"] is None


def test_bracketed_torus_can_resolve_loose_bounds_but_not_a_limit_inside_the_bracket():
    scene = _scene(ring=_torus())
    width = 2 * math.sqrt((8 + math.sqrt(4 - 0.5**2)) ** 2 - 7.5**2)
    request = _request(
        _segment("go", -14, 14, 7.5, 9.5),
        _segment("back", 14, -14, 7.5, 9.5),
        checks=[
            _check("broad", "total_mm", "ring", minimum=13, maximum=14),
            _check("tight", "continuous_mm", "ring", minimum=width, maximum=width),
        ],
    )
    report = analyze_intervals(scene, request)
    checks = _checks(report)
    assert checks["broad"]["status"] == "pass"
    assert _values(checks["broad"]) == pytest.approx([width, width], abs=1e-12)
    assert checks["tight"]["status"] == "unknown"
    assert checks["tight"]["worst"]["reason"] == "station_precision"
    assert _values(checks["tight"]) == [None, None]


@pytest.mark.parametrize("side", [-1, 1])
def test_unresolved_torus_neighbour_cannot_set_the_first_or_last_union_station(side):
    x = side * (math.sqrt((8 + math.sqrt(4 - 0.5**2)) ** 2 - 7.5**2) + 1e-8)
    scene = _scene(ring=_torus(), block=_box(x, x + 2, 5.5, 9.5))
    request = _request(
        _segment("go", -14, 14, 7.5, 9.5),
        _segment("back", 14, -14, 7.5, 9.5),
        checks=[
            _check("all", "union_continuous_mm", "ring", "block", minimum=13),
            _check("block", "total_mm", "block", minimum=1.9),
        ],
    )
    report = analyze_intervals(scene, request)
    checks = _checks(report)
    assert report["status"] == checks["all"]["status"] == "unknown"
    assert checks["block"]["status"] == "pass"
    for row in report["segments"]:
        assert row["issues"][0]["reason"] == "station_precision"
        assert row["issues"][0]["instance"] == "ring"


def test_shallow_or_clipped_torus_needs_strict_crossing_evidence():
    scene = _scene(ring=_torus())
    end = math.sqrt((8 + math.sqrt(4 - 0.5**2)) ** 2 - 7.5**2) + 1e-8
    request = _request(
        _segment("shallow", -14, 14, 0.5, 10.99),
        _segment("clip", -14, end, 7.5, 9.5),
        checks=[_check("count", "span_count", "ring", minimum=1)],
    )
    report = analyze_intervals(scene, request)
    assert report["status"] == "unknown" and not report["complete"]
    assert report["probe"]["pairs"]["blocked"] == 2
    for row in report["segments"]:
        assert row["issues"][0]["reason"] == "station_precision"


def test_ambiguous_local_crossings_remain_unknown_without_hiding_other_layers():
    def pin(x):
        return _part(op="cylinder", origin=[x, 0, 8], radius=1, height=2)

    y = 0.25
    scene = _scene(a=pin(1), b=pin(1 + 2 * math.sqrt(1 - y * y)), base=_box(5, 7))
    request = _both([-20, y, 9], [8, y, 9])
    request["checks"].append(_check("other", "total_mm", "base", minimum=2))
    report = analyze_intervals(scene, request)
    assert report["status"] == "unknown" and not report["complete"]
    assert report["probe"] == probe_segments(scene, request["segments"])
    assert report["probe"]["coverage"]["unresolved_pairs"] == 0
    assert report["coverage"]["unresolved_pairs"] == 4
    for row in report["segments"]:
        assert {i["instance"] for i in row["issues"]} == {"a", "b"}
        assert {i["reason"] for i in row["issues"]} == {"station_precision"}
        assert row["gaps_mm"] is None and row["union"]["total_mm"] is None
    checks = _checks(report)
    assert checks.pop("other")["status"] == "pass"
    assert all(check["status"] == "unknown" for check in checks.values())


def test_endpoint_limits_clip_both_walls_and_never_count_extension_as_material():
    report = analyze_intervals(
        example("barrel.json"),
        _request(
            _segment("one", 8, 20),
            _segment("reversed", 20, 8),
            _segment("two", -8, 8),
            _segment("interior", 7.5, 8.5),
            _segment("touch", -20, -9),
            instances=["ring"],
            checks=[
                _check("two", "ordered", "ring", "ring", segments=["two"]),
                _check(
                    "valid", "shortest_mm", "ring", minimum=1, segments=["one", "two", "interior"]
                ),
                _check("first", "start_mm", "ring", segments=["reversed"]),
                _check("last", "end_mm", {"id": "ring", "span": 1}, segments=["two"]),
                _check(
                    "absent", "start_mm", {"id": "ring", "span": 1}, maximum=120, segments=["one"]
                ),
            ],
        ),
    )
    one, reverse, two, interior, touch = report["segments"]
    assert one["sequence"][0]["at_start"] and reverse["sequence"][0]["at_end"]
    assert _pairs(two["layers"]["ring"]["spans"]) == [(0, 1), (15, 16)]
    assert interior["sequence"][0]["at_start"] and interior["sequence"][0]["at_end"]
    assert interior["union"]["total_mm"] == 1
    assert touch["status"] == "unknown" and touch["issues"][0]["reason"] == "endpoint_not_outside"
    checks = _checks(report)
    assert checks["valid"]["status"] == checks["two"]["status"] == "pass"
    assert _values(checks["first"]) == [11] and _values(checks["last"]) == [16]
    assert checks["absent"]["worst"]["reason"] == "missing_span"
    assert report["status"] == "fail" and not report["complete"]


@pytest.mark.parametrize("end", [7.0, 7.000001, 7.000002])
def test_confirmed_wall_does_not_hide_an_unresolved_clip_on_same_occurrence(end):
    doc = example("barrel.json")
    request = _request(
        _segment("forward", -20, end),
        _segment("reverse", end, -20),
        instances=["ring"],
        checks=[_check("count", "span_count", "ring", maximum=1)],
    )
    raw = probe_segments(doc, request["segments"], instances=["ring"])
    assert raw["status"] == "blocked" and raw["coverage"]["unresolved_pairs"] == 0
    report = analyze_intervals(doc, request)
    assert report["probe"] == raw
    assert report["coverage"]["unresolved_pairs"] == 2
    assert report["status"] == "unknown" and not report["complete"]
    assert _values(report["checks"][0]) == [None, None]
    for row in report["segments"]:
        assert len(row["sequence"]) == 1 and row["layers"]["ring"]["total_mm"] is None
        (issue,) = row["issues"]
        assert issue["reason"] == "incomplete_intervals" and issue["event_index"] == 0
        (miss,) = issue["omitted"]
        assert miss["end_mm"] - miss["start_mm"] == pytest.approx(end - 7, abs=1e-12)


def test_placement_uncertainty_can_hide_a_thin_complete_wall_from_the_raw_blockage_report():
    part = _box(-10, 10)
    part["features"].extend(
        [
            {"id": "tool", "op": "box", "origin": [-8, -1, 7], "size": [18 - 2.001e-6, 2, 4]},
            {"id": "cut", "op": "cut", "left": "stock", "right": "tool"},
        ]
    )
    part["result"] = "cut"
    doc = {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {"bracket": part},
        "instances": [{"id": "ears", "part": "bracket"}],
    }
    near = analyze_intervals(doc, _request())
    assert near["segments"][0]["layers"]["ears"]["span_count"] == 2
    doc["instances"][0]["frame"] = Frame((1e6, 0, 0)).to_dict()
    far = analyze_intervals(
        doc,
        _request(
            _segment("there", 1e6 - 20, 1e6 + 20),
            _segment("back", 1e6 + 20, 1e6 - 20),
            checks=[_check("one", "span_count", "ears", maximum=1)],
        ),
    )
    assert far["probe"]["pairs"]["blocked"] == 2 and far["status"] == "unknown"
    for row in far["segments"]:
        assert row["issues"][0]["reason"] == "incomplete_intervals"
        assert row["layers"]["ears"]["span_count"] is None
        assert len(row["sequence"]) == 1


def test_tangent_pair_is_unresolved_even_when_another_solid_blocks_that_segment():
    scene = _scene(
        stock=_box(-6, -4), pin=_part(op="cylinder", origin=[0, 0, 8], radius=1, height=2)
    )
    request = _request(
        _segment("inside", y=0.9),
        _segment("tangent", y=1),
        _segment("beside", y=1.1),
        groups={"both": ["pin", "stock"]},
        accelerate=False,
        checks=[
            _check("stock", "total_mm", "stock", minimum=2),
            _check("pin", "continuous_mm", "pin", maximum=2),
            _check("full", "total_mm", "both"),
            _check("order", "ordered", "stock", segments=["tangent"]),
        ],
    )
    report = analyze_intervals(scene, request)
    assert report["status"] == "unknown" and not report["complete"]
    assert report["probe"]["paths"][1]["status"] == "blocked"
    row = report["segments"][1]
    assert report["coverage"]["unresolved_pairs"] == 1
    assert row["issues"] == [{"instance": "pin", "event_index": 0, "reason": "tangent_probe"}]
    assert row["sequence"][0]["event_index"] == 1
    assert row["gaps_mm"] is None and row["common"]["total_mm"] is None
    assert row["layers"]["both"]["spans"] is None and row["union"]["span_count"] is None
    checks = _checks(report)
    assert checks["stock"]["status"] == "pass"
    assert checks["order"]["status"] == checks["full"]["status"] == "unknown"
    assert checks["pin"]["worst"]["issues"] == row["issues"]
    assert checks["pin"]["extrema"]["minimum"]["segment"] == "beside"
    assert not checks["pin"]["extrema"]["complete"]
    request["checks"][1]["minimum"] = 0.1
    failed = analyze_intervals(scene, request)
    assert failed["status"] == "fail" and not failed["complete"]
    assert failed["checks"][1]["worst"]["segment"] == "beside"


def test_extrema_and_worst_margin_retain_segment_and_world_witness():
    scene = _scene(pin=_part(op="cylinder", origin=[0, 0, 8], radius=5, height=2))
    request = _request(
        _segment("eight", y=3),
        _segment("ten"),
        _segment("six", y=4),
        checks=[
            _check("pass", "total_mm", "pin", minimum=5, maximum=10.25),
            _check("fail", "continuous_mm", "pin", minimum=7, maximum=9.5),
        ],
    )
    checks = _checks(analyze_intervals(scene, request))
    assert _values(checks["pass"]) == pytest.approx([8, 10, 6])
    assert checks["pass"]["worst"]["segment"] == "ten"
    assert checks["pass"]["worst"]["limiting"] == "maximum"
    assert checks["pass"]["worst"]["margin"] == pytest.approx(0.25)
    assert checks["fail"]["extrema"]["minimum"]["segment"] == "six"
    assert checks["fail"]["extrema"]["maximum"]["segment"] == "ten"
    assert checks["fail"]["worst"]["margin"] == pytest.approx(-1)
    assert checks["fail"]["worst"]["spans"][0]["entry_mm"] == pytest.approx([-3, 4, 9])


def test_common_and_union_match_discrete_reference_on_disconnected_integer_spans():
    rng = Random(121)
    for _ in range(120):
        cells = [{i for i in range(40) if rng.choice([False, True])} for _ in range(4)]
        layers = [
            _union(
                [
                    [
                        dict(start_mm=i, end_mm=i + 1, entry_mm=[i, 0, 0], exit_mm=[i + 1, 0, 0])
                        for i in member
                    ]
                ]
            )
            for member in cells
        ]
        for operation, oracle in ((_common, set.intersection), (_union, set.union)):
            actual = operation(layers)
            assert {i for a, b in _pairs(actual) for i in range(a, b)} == oracle(*cells)
            assert all(
                a["end_mm"] < b["start_mm"] for a, b in zip(actual, actual[1:], strict=False)
            )


def test_parent_transform_repeated_part_and_clipped_world_witnesses_follow_the_pose():
    frame = Frame.axis_angle((2, 1, 3), 53, origin=(23, -41, 16))
    scene = Assembly(
        {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"pad": _box(0, 2)},
            "instances": [
                {"id": "fixed", "part": "pad", "frame": frame.to_dict()},
                {
                    "id": "moving",
                    "part": "pad",
                    "parent": "fixed",
                    "joint": {
                        "type": "prismatic",
                        "axis": [1, 0, 0],
                        "limits": [0, 10],
                        "value": 4,
                    },
                },
            ],
        }
    )
    a, b = frame.point((1, 0, 9)), frame.point((5, 0, 9))
    request = _request(
        {"id": "go", "start_mm": a, "end_mm": b},
        {"id": "back", "start_mm": b, "end_mm": a},
        groups={"pads": ["fixed", "moving"]},
        checks=[
            _check("gap", "gap_mm", "fixed", "moving", segments=["go"]),
            _check("reverse", "gap_mm", "moving", "fixed", segments=["back"]),
        ],
    )
    report = analyze_intervals(scene, request)
    assert report["status"] == "ok" and "worst" not in report["checks"][0]
    for row, check in zip(report["segments"], report["checks"], strict=True):
        assert row["layers"]["pads"]["total_mm"] == pytest.approx(2)
        assert row["sequence"][0]["at_start"] and row["sequence"][1]["at_end"]
        assert row["sequence"][1]["end_mm"] == row["length_mm"]
        assert row["sequence"][1]["exit_mm"] == pytest.approx(row["end_mm"])
        assert _values(check) == pytest.approx([2])
    moved = analyze_intervals(scene, request, positions={"moving": 8})
    assert moved["status"] == "unknown" and moved["coverage"]["unresolved_pairs"] == 0
    assert moved["checks"][0]["worst"]["reason"] == "missing_layer"
    with pytest.raises(ModelError, match="outside limits"):
        analyze_intervals(scene, request, positions={"moving": 11})


def test_unresolved_precision_and_kernel_reasons_cannot_be_counted_as_zero_thickness(monkeypatch):
    from os_mech import KernelError, probes

    scene = _scene(pad=_box(0, 2))
    request = _request(
        _segment("remote", y=1e80), checks=[_check("empty", "span_count", "pad", maximum=0)]
    )
    report = analyze_intervals(scene, request)
    assert report["status"] == "unknown"
    assert report["checks"][0]["worst"]["issues"][0]["reason"] == "insufficient_precision"
    assert report["checks"][0]["extrema"]["minimum"] is None

    def unavailable(*args):
        raise KernelError("stock_failed", "Missing bounds")

    monkeypatch.setattr(probes, "stock_for", unavailable)
    report = analyze_intervals(scene, _request())
    assert report["status"] == "unknown"
    assert report["segments"][0]["issues"][0]["reason"] == "stock_failed"


@pytest.mark.parametrize(
    ("changes", "code"),
    [
        ({"schema": "os-mech/interval-analysis/0"}, "unsupported_schema"),
        ({"units": "in"}, "unsupported_units"),
        ({"source": ""}, "invalid_id"),
        ({"positions": {}}, "unknown_field"),
        ({"accelerate": 1}, "invalid_type"),
        ({"segments": []}, "invalid_type"),
        ({"segments": [_segment("s"), _segment("s")]}, "duplicate_id"),
        ({"segments": [_segment("s", 0, 2e-6)]}, "invalid_probe"),
        ({"segments": [_segment("s", -1e308, 1e308)]}, "invalid_probe"),
        ({"segments": [_segment("s", math.inf)]}, "invalid_number"),
        ({"segments": [_segment("s", False)]}, "invalid_number"),
        ({"segments": [_segment("s", 2**53 + 1)]}, "invalid_number"),
        ({"segments": [{**_segment("s"), "unused": None}]}, "unknown_field"),
        ({"instances": []}, "invalid_type"),
        ({"instances": ["ring", "ring"]}, "duplicate_id"),
        ({"instances": ["missing"]}, "unknown_instance"),
        ({"groups": {"ring": ["housing"]}}, "duplicate_id"),
        ({"groups": {"bad": ["ring", "ring"]}}, "duplicate_id"),
        ({"groups": {"bad": []}}, "invalid_type"),
        ({"groups": {"bad": ["housing"]}, "instances": ["ring"]}, "unknown_instance"),
        ({"checks": [_check("a", "total_mm", "ring")] * 2}, "duplicate_id"),
        ({"checks": [_check("a", "bogus", "ring")]}, "invalid_metric"),
        ({"checks": [_check("a", "gap_mm", "ring")]}, "invalid_targets"),
        ({"checks": [_check("a", "common_mm", "ring", "ring")]}, "duplicate_id"),
        ({"checks": [_check("a", "total_mm", "housing", "ring")]}, "invalid_targets"),
        ({"checks": [_check("a", "ordered", "ring", minimum=1)]}, "unknown_field"),
        ({"checks": [_check("a", "total_mm", "missing")]}, "unknown_layer"),
        ({"checks": [_check("a", "total_mm", "ring", minimum=True)]}, "invalid_number"),
        ({"checks": [_check("a", "total_mm", "ring", minimum=-1)]}, "invalid_limits"),
        ({"checks": [_check("a", "span_count", "ring", minimum=1.0)]}, "invalid_limits"),
        (
            {"checks": [_check("a", "gap_mm", "housing", "ring", maximum=-1, minimum=0)]},
            "invalid_limits",
        ),
        ({"checks": [_check("a", "total_mm", "ring", segments=["other"])]}, "unknown_segment"),
        (
            {"checks": [_check("a", "total_mm", "ring", segments=["cross", "cross"])]},
            "duplicate_id",
        ),
        ({"checks": [_check("a", "total_mm", {"id": "ring", "span": False})]}, "invalid_index"),
        (
            {"checks": [_check("a", "gap_mm", "ring", {"id": "ring", "span": 1})]},
            "overlapping_targets",
        ),
        (
            {
                "groups": {"both": ["ring", "housing"]},
                "checks": [_check("a", "ordered", "ring", "both")],
            },
            "overlapping_targets",
        ),
    ],
)
def test_bad_documents_are_rejected_before_any_probe(changes, code, monkeypatch):
    from os_mech import probes

    monkeypatch.setattr(probes, "_segment_report", lambda *a, **kw: pytest.fail("Unexpected probe"))
    with pytest.raises(ModelError) as exc:
        analyze_intervals(example("barrel.json"), {**_request(), **changes})
    assert exc.value.code == code and exc.value.path.startswith("request.")


def test_limits_bound_segments_checks_and_the_expanded_work_before_probing(monkeypatch):
    from os_mech import probes

    monkeypatch.setattr(probes, "_segment_report", lambda *a, **kw: pytest.fail("Unexpected probe"))
    lines = [_segment(f"line-{i}") for i in range(LIMITS["segments"] + 1)]
    checks = [_check(f"check-{i}", "span_count", "ring") for i in range(LIMITS["checks"] + 1)]
    groups = {f"group-{i}": ["ring", "housing"] for i in range(LIMITS["groups"] + 1)}
    for request in (
        _request(*lines),
        _request(checks=checks),
        _request(groups=groups),
        _request(*lines[:-1], checks=checks[:-1]),
    ):
        with pytest.raises(ModelError) as exc:
            analyze_intervals(example("barrel.json"), request)
        assert exc.value.code == "interval_limit"
