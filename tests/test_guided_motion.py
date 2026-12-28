"""Continuous straight translation and directed local endpoint certificates."""

import json
import math
from copy import deepcopy
from itertools import pairwise

import pytest

from os_mech import Assembly, Frame, KernelError, ModelError, check_group_motion

IDENTITY = Frame()


def part(*features, plane=None):
    design = dict(
        schema="os-mech/design/1", units="mm", features=features, result=features[-1]["id"]
    )
    if plane is not None:
        height, sign = plane
        design["datums"] = {"land": dict(type="plane", point=[0, 0, height], normal=[0, 0, sign])}
    return design


def cylinder(name, r, z, length):
    return dict(id=name, op="cylinder", origin=[0, 0, z], radius=r, height=length)


def box(name, origin, size):
    return dict(id=name, op="box", origin=origin, size=size)


def pair(moving, fixed, moving_frame=IDENTITY, fixed_frame=IDENTITY):
    return dict(
        schema="os-mech/assembly/1",
        units="mm",
        parts=dict(moving=moving, fixed=fixed),
        instances=[
            dict(id="moving", part="moving", frame=moving_frame.to_dict()),
            dict(id="fixed", part="fixed", frame=fixed_frame.to_dict()),
        ],
    )


def guide(radius=4, dx=0, frame=IDENTITY):
    sleeve = part(
        cylinder("stock", 5, 0, 10),
        cylinder("hole", 4.01, -1, 12),
        dict(id="sleeve", op="cut", left="stock", right="hole"),
    )
    pin = part(cylinder("pin", radius, 0, 10))
    doc = pair(pin, sleeve, frame.compose(Frame([dx, 0, 0])), frame)
    request = dict(
        moving=["moving"],
        fixed=["fixed"],
        approach=frame.direction((0, 0, 20)),
        minimum_mm=0.005,
        segments=4,
        refine=0,
        proof="straight",
    )
    return doc, request


def check_partition(path):
    intervals = path["intervals"]
    assert len(intervals) == path["interval_count"]
    assert intervals[0]["t0"] == 0 and intervals[-1]["t1"] == 1
    assert all(i["t0"] < i["t1"] for i in intervals)
    assert all(a["t1"] == b["t0"] for a, b in pairwise(intervals))


@pytest.mark.parametrize("direction", ["assembly", "removal"])
def test_ten_micron_guide_is_continuous_and_opt_in(direction):
    doc, q = guide()
    original = deepcopy((doc, q))
    scene = Assembly(doc)
    report = scene.check_group_motion({**q, "direction": direction})
    assert (doc, q) == original
    json.dumps(report, allow_nan=False)
    assert report["status"] == "pass" and report["proof"] == "straight"
    path = report["pairs"][0]["path"]
    check_partition(path)
    assert path["method"] == "swept_faces"
    assert path["coverage"] == "complete"
    assert path["sweep"]["prism_count"] == 1
    assert path["sweep"]["installed"]["gap_mm"] == pytest.approx(0.01)
    assert 0.00999 < path["lower_bound_mm"] <= 0.01
    assert path["intervals"][0]["lower_bound_mm"] == path["lower_bound_mm"]
    assert report["first_obstruction"] is None
    q.pop("proof")
    legacy = check_group_motion(scene, {**q, "direction": direction})
    assert legacy["status"] == "unknown" and legacy["request_id"] != report["request_id"]
    assert "proof" not in legacy and "intervals" not in legacy["pairs"][0]["path"]


@pytest.mark.parametrize("direction", ["assembly", "removal"])
@pytest.mark.parametrize(("radius", "dx"), [(4.007, 0), (4, 0.007), (4, -0.007), (4.05, 0)])
def test_shortfall_eccentric_and_oversized_controls(direction, radius, dx):
    doc, q = guide(radius, dx)
    result = check_group_motion(doc, {**q, "direction": direction})
    path = result["pairs"][0]["path"]
    check_partition(path)
    assert result["status"] == "fail"
    assert result["first_obstruction"]["witness_t"] == path["witness"]["t"]
    if radius <= 4.007:
        assert path["witness"]["gap_mm"] == pytest.approx(0.003)
        assert path["witness"]["interference_mm3"] == 0
        assert result["reason"] == "insufficient_gap"
    elif direction == "removal":
        assert path["witness"]["interference_mm3"] > 10


def test_hollow_advancing_trim_keeps_its_hole_and_reverses_in_world_space():
    doc, q = guide(frame=Frame([2, 3, 4], [0, 1, 0], [-1, 0, 0]))
    # Exchange the two roles. The advancing trim is now an annulus.
    q.update(fixed=["moving"], moving=["fixed"], approach=[20, 0, 0])
    report = check_group_motion(doc, q)
    path = report["pairs"][0]["path"]
    assert report["status"] == "pass"
    assert path["sweep"]["prism_count"] == 1
    assert 0.0099 < path["lower_bound_mm"] < 0.01


@pytest.mark.parametrize("drift", [-0.001, 0, 0.001])
def test_rotated_shaft_pays_for_all_transverse_drift(drift):
    frame = Frame.axis_angle([1, 1, 1], 37, [4, 7, 15])
    doc, q = guide(frame=frame)
    report = check_group_motion(doc, {**q, "approach": frame.direction([drift, 0, 20])})
    path = report["pairs"][0]["path"]
    assert report["status"] == "pass"
    assert path["sweep"]["projection_allowance_mm"] >= abs(drift)
    assert 0.00999 - abs(drift) < path["lower_bound_mm"] < 0.01 - abs(drift)


def test_projected_guide_cannot_ignore_large_sideways_motion():
    doc, q = guide()
    report = check_group_motion(doc, {**q, "approach": [0.007, 0, 20]})
    path = report["pairs"][0]["path"]
    assert report["status"] == "unknown" and report["first_obstruction"] is None
    assert path["sweep"]["unresolved_face"]["reason"] == "unsupported_swept_surface"
    assert check_group_motion(doc, {**q, "approach": [0.05, 0, 20]})["status"] == "fail"


def test_only_the_middle_of_travel_encounters_the_guide():
    doc, q = guide()
    doc["instances"][1]["frame"] = Frame([0, 0, 12]).to_dict()
    q.update(segments=1, approach=[0, 0, 30])
    report = check_group_motion(doc, q)
    path = report["pairs"][0]["path"]
    assert report["status"] == "pass" and path["sweep"]["installed"]["gap_mm"] > 1
    limiting = path["sweep"]["limiting"]
    assert limiting["source"] == "face_prism"
    assert limiting["gap_mm"] == pytest.approx(0.01)
    assert math.dist(*limiting["nearest_mm"]) == pytest.approx(0.01)


@pytest.mark.parametrize("dx", [3.99, -5.99, 4.003])
def test_thin_asymmetric_lip_between_clear_endpoints_is_replayed(dx):
    doc = pair(
        part(cylinder("slug", 4, 0, 0.13)),
        part(box("lip", [dx, -0.05, 11.65], [2, 0.1, 0.03])),
    )
    _, q = guide()
    q.update(segments=1)
    times = []
    for direction in ("assembly", "removal"):
        report = check_group_motion(doc, {**q, "direction": direction})
        path = report["pairs"][0]["path"]
        check_partition(path)
        hit = report["first_obstruction"]
        assert report["status"] == "fail"
        assert 0 < hit["witness_t"] - hit["possible_from_t"] < 0.01
        witness = path["witness"]
        assert witness["source"] == "swept_face_replay"
        assert witness["t"] == hit["witness_t"]
        assert 11.51 <= 20 * (1 - witness["positions"]["u"]) <= 11.69
        if dx == 4.003:
            assert report["reason"] == "insufficient_gap"
            assert witness["gap_mm"] == pytest.approx(0.003)
        else:
            assert report["reason"] == "interference"
            assert witness["interference_mm3"] > 0
        times.append(hit["witness_t"])
    assert sum(times) == pytest.approx(1)


def test_sweep_failure_does_not_turn_samples_into_a_proof(monkeypatch):
    from os_mech import _swept_faces

    def fail(*_):
        raise KernelError("cannot_extrude", "Prism could not be built")

    monkeypatch.setattr(_swept_faces, "measure_prism", fail)
    result = check_group_motion(*guide())
    path = result["pairs"][0]["path"]
    assert result["status"] == "unknown" and result["first_obstruction"] is None
    check_partition(path)
    assert path["sweep"]["unresolved_face"]["error"]["code"] == "cannot_extrude"
    assert any(i["status"] == "unresolved" for i in path["intervals"])


def test_failed_placement_leaves_the_entire_stroke_unresolved(monkeypatch):
    from os_mech import _placement

    def fail(*_):
        raise KernelError("cannot_place", "Unresolved world geometry")

    doc, q = guide()
    scene = Assembly(doc)
    monkeypatch.setattr(_placement, "place", fail)
    result = scene.check_group_motion(q)
    assert result["status"] == "unknown"
    path = result["pairs"][0]["path"]
    check_partition(path)
    assert path["method"] == "unavailable" and path["sample_count"] == 0
    assert path["intervals"][0]["status"] == "unresolved"


@pytest.mark.parametrize(
    "fields",
    [
        {"proof": True},
        {"proof": "sampled"},
        {"proof": None},
        {"approach": {"offset": [0, 0, 20], "angle_deg": 1e-12}},
    ],
)
def test_only_a_straight_translation_can_use_the_new_proof(fields):
    doc, q = guide()
    with pytest.raises(ModelError, match="straight|translation"):
        check_group_motion(doc, {**q, **fields})


def seated(height=1.7, drill=-1.0, skirt=None, shift=0.0, tilt=0.0):
    washer = part(
        cylinder("blank", 8, 0, height),
        cylinder("pilot", 2.5, drill, height - drill + 1),
        dict(id="base", op="cut", left="blank", right="pilot"),
        plane=(height, 1),
    )
    features = [box("sheet", [-11, -10, 0], [22, 20, 2])]
    if skirt is not None:
        features.extend(
            [
                box("leg", [skirt, -10, -1.35], [1, 20, 1.5]),
                dict(id="lid", op="fuse", left="sheet", right="leg"),
            ]
        )
    frame = Frame([0, 0, height + shift], [1, 0, 0], [0, math.sin(tilt), math.cos(tilt)])
    doc = pair(part(*features, plane=(0, -1)), washer, frame)
    seat = dict(
        id="seat",
        fixed=dict(instance="fixed", datum="land"),
        moving=dict(instance="moving", datum="land"),
        stations_mm=[[4, 0, height], [0, 4, height], [-4, 0, height]],
    )
    q = dict(
        moving=["moving"],
        fixed=["fixed"],
        approach=[0, 0, 4],
        proof="straight",
        segments=1,
        refine=3,
        seats=[seat],
    )
    return doc, q


@pytest.mark.parametrize("direction", ["assembly", "removal"])
@pytest.mark.parametrize(
    ("changes", "status", "reason"),
    [
        (dict(height=2.0), "pass", "nominal_seating_only"),
        (dict(drill=0.0), "pass", "nominal_seating_only"),
        (dict(drill=-1.0), "pass", "nominal_seating_only"),
        (dict(drill=0.0, tilt=7.5e-17), "pass", "nominal_seating_only"),
        (dict(height=2.0, skirt=10.0), "pass", "nominal_seating_only"),
        (dict(height=2.0, skirt=9.0), "pass", "nominal_seating_only"),
        (dict(height=2.0, skirt=6.5), "fail", "interference"),
        (dict(height=2.0, shift=0.05), "fail", "missing_contact"),
        (dict(height=2.0, shift=-0.0001), "fail", "interference"),
    ],
)
def test_directed_washer_and_cover(changes, status, reason, direction):
    doc, q = seated(**changes)
    report = check_group_motion(doc, {**q, "direction": direction})
    assert (report["status"], report["reason"]) == (status, reason)
    json.dumps(report, allow_nan=False)
    row = report["pairs"][0]
    check_partition(row["path"])
    if status == "fail":
        assert bool(report["first_obstruction"]) == (reason == "interference")
        return
    seat = row["seat"]
    support = seat["support"]
    assert row["coverage"] == "complete" and support["method"] == "opposed_faces"
    assert support["plane_coordinate_mm"] == changes.get("height", 1.7)
    assert seat["endpoint"]["t"] == (0 if direction == "removal" else 1)
    if "skirt" in changes:
        assert support["lateral_pairs"] > 0
        assert support["lateral_limit"]["lower_bound_mm"] > 0.9
        assert support["moving"]["support_mm"] < support["fixed"]["support_mm"]
    if changes.get("skirt") == 9.0:
        assert seat["trim_selection"]["moving"] == dict(candidate_count=2, interior_matches=1)
    for side in ("moving", "fixed"):
        face = support[side]
        assert face["normal_residual"] <= support["normal_limit"]
        assert face["plane_deviation_bound_mm"] <= face["roundoff_limit_mm"]


@pytest.mark.parametrize("tilt", [2e-15, -2e-15, 0.0002, -0.0002])
def test_measurable_tilt_never_qualifies(tilt):
    assert check_group_motion(*seated(tilt=tilt))["status"] != "pass"


@pytest.mark.parametrize("sign", [1, -1])
def test_even_a_single_representable_axial_shift_is_not_absorbed(sign):
    result = check_group_motion(*seated(shift=sign * math.ulp(1.7)))
    assert result["status"] != "pass"


def test_trim_boundary_wrong_normal_and_lateral_slide_cannot_qualify():
    doc, q = seated(skirt=9.0)
    assert check_group_motion(doc, {**q, "approach": [1, 0, 4]})["status"] != "pass"
    assert check_group_motion(doc, {**q, "approach": [0, 0, -4]})["status"] == "fail"
    q["seats"][0]["stations_mm"] = [[8, 0, 1.7]]
    assert check_group_motion(doc, q)["status"] != "pass"
    q["seats"][0]["stations_mm"] = [[4, 0, 1.7], [10.5, 0, 1.7]]
    assert check_group_motion(doc, q)["status"] != "pass"
    q["seats"][0]["stations_mm"] = [[4, 0, 1.7]]
    doc["parts"]["fixed"]["datums"]["land"]["normal"] = [0, 0, -1]
    assert check_group_motion(doc, q)["status"] == "fail"


@pytest.mark.parametrize("direction", ["assembly", "removal"])
@pytest.mark.parametrize(("lip", "expected"), [(None, "pass"), (3, "unknown"), (2.95, "fail")])
def test_local_seat_never_excuses_an_intermediate_lip(direction, lip, expected):
    features = [
        box("base", [-4, -4, 0], [8, 8, 2]),
        box("post", [3.5, -1, 1], [0.5, 1, 6]),
        dict(id="stand", op="fuse", left="base", right="post"),
    ]
    if lip is not None:
        features.extend(
            [
                box("hook", [lip, -1, 5.123], [4 - lip, 1, 0.05]),
                dict(id="bracket", op="fuse", left="stand", right="hook"),
            ]
        )
    doc = pair(
        part(box("plate", [-3, -3, 0], [6, 6, 0.1]), plane=(0, -1)),
        part(*features, plane=(2, 1)),
        Frame([0, 0, 2]),
    )
    _, q = seated()
    q.update(direction=direction, approach=[0, 0, 8], segments=1, refine=0)
    q["seats"][0]["stations_mm"] = [[0, 0, 2]]
    result = check_group_motion(doc, q)
    assert result["status"] == expected
    if expected == "fail":
        assert result["pairs"][0]["path"]["witness"]["interference_mm3"] > 0
    elif expected == "unknown":
        support = result["pairs"][0]["seat"]["support"]
        assert support["unresolved_pair"]["fixed_extent_mm"] > 5


def hood_fixture():
    bend = dict(angle_deg=90, inside_radius=2)
    fold = dict(
        id="fold",
        op="sheet_metal",
        width=30,
        thickness=1.5,
        lengths=[5.5, 48, 5.5],
        bends=[bend, bend],
        k_factor=0.4,
        holes=[dict(leg=1, center=[x, 15], radius=1.8) for x in (8, 40)],
        frame=Frame([-27.5, 30, 1.5], [0, 0, 1], [1, 0, 0]).to_dict(),
    )
    support = part(
        cylinder("stock", 4.5, 0, 7.5),
        cylinder("drill", 1.5, -1, 10),
        dict(id="tie", op="cut", left="stock", right="drill"),
        plane=(7.5, 1),
    )
    hood = part(fold, plane=(9, -1))
    cap = part(cylinder("head", 2.75, 0, 1))
    doc = dict(
        schema="os-mech/assembly/1",
        units="mm",
        parts=dict(hood=hood, support=support, cap=cap),
        instances=[
            dict(id="hood", part="hood"),
            dict(id="left", part="support", frame=Frame([-16, 15, 1.5]).to_dict()),
            dict(id="right", part="support", frame=Frame([16, 15, 1.5]).to_dict()),
            dict(id="cap", part="cap", frame=Frame([-16, 15, 10.5]).to_dict()),
        ],
    )
    q = dict(
        moving=["hood"],
        fixed=["left", "right"],
        removed=["cap"],
        approach=[0, 0, 80],
        proof="straight",
        direction="removal",
        segments=1,
        refine=0,
        seats=[
            dict(
                id=name,
                moving=dict(instance="hood", datum="land"),
                fixed=dict(instance=name, datum="land"),
                stations_mm=[[x + 3, 15, 9]],
            )
            for name, x in [("left", -16), ("right", 16)]
        ],
    )
    return doc, q


def test_formed_hood_above_two_pillars_needs_the_cap_removed():
    doc, q = hood_fixture()
    scene = Assembly(doc)
    passed = scene.check_group_motion(q)
    assert passed["status"] == "pass" and passed["travel_mm"] == 80
    assert all(row["seat"]["support"]["lateral_pairs"] > 0 for row in passed["pairs"])
    retained = {**q, "removed": [], "fixed": ["left", "right", "cap"]}
    hit = scene.check_group_motion(retained)
    assert hit["status"] == "fail"
    first = hit["first_obstruction"]
    assert (first["moving"], first["fixed"]) == ("hood", "cap")
    assert first["possible_from_mm"] == 0 and 0 < first["witness_mm"] < 1
    assert first["witness_mm"] == pytest.approx(80 * first["witness_t"])


@pytest.mark.parametrize("direction", ["assembly", "removal"])
@pytest.mark.parametrize("budget", [4, 5, 7])
def test_replay_and_refinement_share_one_measurement_budget(monkeypatch, direction, budget):
    from os_mech import motion

    # The swept face suggests a hit between grid stations, but replay of
    # the slanted route clears the flange and needs adaptive subdivision.
    doc = pair(
        part(cylinder("slug", 1, 0, 0.1)),
        part(box("flange", [0.99, -0.05, 8.3], [0.5, 0.1, 0.013])),
    )
    controls = dict(
        moving=["moving"],
        fixed=["fixed"],
        approach=[-0.03, 0, 20],
        proof="straight",
        direction=direction,
        segments=3,
        refine=2,
    )
    poses = []
    measure = motion._measure

    def track(travel, check, pose):
        poses.append(pose["u"])
        return measure(travel, check, pose)

    monkeypatch.setattr(motion, "_measure", track)
    monkeypatch.setattr(motion, "MAX_SAMPLES", budget)
    report = check_group_motion(doc, controls)
    path = report["pairs"][0]["path"]
    assert len(poses) == len(set(poses)) == path["sample_count"] <= budget
    assert report["status"] != "fail"
    assert path["intervals"][0]["t0"] == 0 and path["intervals"][-1]["t1"] == 1


@pytest.mark.parametrize(
    ("direction", "x", "z"),
    [
        ("removal", 0.9992, 0.016705593551538837),
        ("assembly", 0.9956, 0.03624638495359062),
    ],
)
def test_hint_that_rounds_to_a_grid_pose_saves_the_last_sample(monkeypatch, direction, x, z):
    from os_mech import motion

    doc = pair(
        part(cylinder("slug", 1, 0, 0.0025)),
        part(box("flange", [x, -0.05, z], [0.5, 0.1, 0.0009])),
    )
    request = dict(
        moving=["moving"],
        fixed=["fixed"],
        direction=direction,
        proof="straight",
        approach=[-0.009, 0, 0.048851978505129456],
        segments=10,
        refine=1,
    )
    measured = []
    original = motion._measure

    def track(travel, check, pose):
        measured.append(tuple(d * (1 - pose["u"]) for d in request["approach"]))
        return original(travel, check, pose)

    monkeypatch.setattr(motion, "MAX_SAMPLES", 13)
    monkeypatch.setattr(motion, "_measure", track)
    result = check_group_motion(doc, request)
    assert result["status"] == "pass"
    path = result["pairs"][0]["path"]
    check_partition(path)
    assert path["coverage"] == "complete"
    assert all(row["status"] == "bounded" for row in path["intervals"])
    assert len(measured) == len(set(measured)) == path["sample_count"] <= 13


@pytest.mark.parametrize(
    ("direction", "station", "offset"),
    [("assembly", 1 / 3, 3.0), ("removal", 2 / 3, 7.0)],
)
@pytest.mark.parametrize("side", [0.0, 1 / 1024])
def test_replay_compares_all_scaled_components_exactly(
    monkeypatch, direction, station, offset, side
):
    from os_mech import _straight_motion

    # Different fractions round to the same axial offset. A small transverse
    # component preserves the difference and must still trigger measurement.
    hint = math.nextafter(station, 1.0 if direction == "assembly" else 0.0)
    monkeypatch.setattr(_straight_motion, "_sweep", lambda *_: ({}, [(hint, 1)]))
    doc, q = guide()
    q.update(direction=direction, approach=[side, 0, offset], segments=3)
    path = check_group_motion(doc, q)["pairs"][0]["path"]
    check_partition(path)
    assert path["sample_count"] == (5 if side else 4)
    assert path["status"] == "unknown"


@pytest.mark.parametrize("direction", ["assembly", "removal"])
def test_replay_midpoint_at_a_measured_translation_keeps_interval_open(monkeypatch, direction):
    from os_mech import _straight_motion

    hint = math.nextafter(math.nextafter(0.5, 0.0), 0.0)
    monkeypatch.setattr(_straight_motion, "_sweep", lambda *_: ({}, [(hint, 1)]))
    doc, q = guide(radius=4.01)
    q.update(direction=direction, approach=[0, 0, 2], minimum_mm=0, segments=2, refine=1)
    path = check_group_motion(doc, q)["pairs"][0]["path"]
    check_partition(path)
    assert path["status"] == "unknown"
    assert path["sample_count"] == 6
    short = next(row for row in path["intervals"] if row["t0"] == hint)
    assert short["t1"] == 0.5
    assert short["status"] == "unresolved" and short["stop"] == "resolution_limit"


@pytest.mark.parametrize("direction", ["assembly", "removal"])
def test_grid_preserves_both_endpoints_when_translation_underflows(direction):
    doc, q = guide(radius=4.01)
    q.update(direction=direction, approach=[0, 0, math.ulp(0.0)], minimum_mm=0, refine=1)
    path = check_group_motion(doc, q)["pairs"][0]["path"]
    check_partition(path)
    assert path["status"] == "unknown" and path["sample_count"] == 2
    (interval,) = path["intervals"]
    assert interval["status"] == "unresolved" and interval["stop"] == "resolution_limit"
