"""A nominal allowance needs evidence about both complete, placed solids."""

import math

import pytest

from os_mech import Assembly, Frame, _contact, _evidence, _kernel, audit, build, engine


def design(*features):
    return dict(
        schema="os-mech/design/1", units="mm", features=list(features), result=features[-1]["id"]
    )


def box(x):
    return design(dict(id="b", op="box", origin=[x, 0, 0], size=[2, 2, 2]))


def pin(radius):
    return design(dict(id="p", op="cylinder", origin=[1, 1, -1], radius=radius, height=4))


def bore():
    return design(
        *box(0)["features"], *pin(0.5)["features"], dict(id="cut", op="cut", left="b", right="p")
    )


def ball(x=1.0, offset=0.0):
    # The low point is not the polar vertex of this tilted sphere.
    frame = Frame.axis_angle((2, 1, 0), 11, (x, 1, 3 + offset))
    return design(dict(id="s", op="sphere", center=[0, 0, 0], radius=1, frame=frame.to_dict()))


def rib(side, depth=3e-6):
    # Opposing parabolas y = +/- (0.01 x² - depth/2), extruded over 0 < z < 3.
    a = side * (0.01 - depth / 2)
    b = side * (-0.01 - depth / 2)
    curve = dict(degree=2, poles=[[-1, a], [0, b], [1, a]])
    back = dict(degree=1, poles=[[1, a], [1, side], [-1, side], [-1, a]])
    return design(dict(id="rib", op="spline_extrude", curves=[curve, back], z=0, height=3))


def part_check(left, right, minimum=0):
    req = dict(
        schema="os-mech/requirements/1",
        units="mm",
        checks=[dict(id="c", kind="clearance", against=right, minimum_mm=minimum)],
    )
    return build(left).report(req)["checks"][0]


def scene(left, right):
    joint = dict(type="prismatic", axis=[0, 1, 0], limits=[-1, 1], value=0)
    return Assembly(
        dict(
            schema="os-mech/assembly/1",
            units="mm",
            parts={"a": left, "b": right},
            instances=[dict(id="a", part="a"), dict(id="b", part="b", joint=joint)],
        )
    )


def declared(assembly, **extra):
    policy = {
        "schema": "os-mech/audit/1",
        "units": "mm",
        "screen": {"sample_walls": False},
        "contacts": [dict(left="b", right="a", reason="seat")],
        **extra,
    }
    checks = audit(assembly, policy)["checks"]
    return {c["kind"]: c for c in checks if c["kind"].endswith("_pairs")}


def assert_rib_failure(check, depth=3e-6):
    assert check["status"] == "fail"
    if check["interference_mm3"] > 0:
        # A backend that recovers the entire Boolean must report its analytic volume.
        assert check["interference_mm3"] == pytest.approx(4 * depth * math.sqrt(depth / 0.02))
        return
    assert check["reason"] == "common_interior"
    witness = check["contact_evidence"]
    x, y, z = witness["point_mm"]
    assert abs(y) < depth / 2 - 0.01 * x**2 and 0 < z < 3
    assert min(witness["boundary_distances_mm"]) > witness["guard_mm"] >= 1e-6
    assert not engine.can_allow_contact(check)


@pytest.mark.parametrize("sign", [-1, 1])
def test_shallow_quadratic_crossing_survives_order_and_explicit_allowance(sign):
    a, b = rib(sign), rib(-sign)
    assert_rib_failure(part_check(a, b))
    static = declared(scene(a, b))["static_pairs"]
    assert static["status"] == "fail"
    (pair,) = static["witnesses"]
    assert (pair["left"], pair["right"], pair["allows_contact"]) == ("a", "b", "seat")
    assert_rib_failure(pair)
    if pair["reason"] == "common_interior":
        assert pair["positions"] == {"b": 0}


@pytest.mark.parametrize("end", [0, 0.1])
def test_stationary_and_moving_witnesses_retain_the_failed_sample(end):
    path = dict(id="stroke", start={"b": 0}, end={"b": end}, segments=1)
    result = declared(scene(rib(-1), rib(1)), paths=[path])["path_pairs"]
    assert result["status"] == "fail"
    sample = result["witnesses"][0]["witness"]
    assert sample["t"] == 0 and sample["positions"] == {"b": 0}
    assert_rib_failure(sample)


def test_empty_boolean_on_analytically_known_common_material(monkeypatch):
    # Keep native distance, trims, solid classifiers and shell margins. Only
    # simulate loss of the positive intersection volume on a different shape.
    intersection = _kernel._intersection

    def empty(a, b):
        volume, filler, sections = intersection(a, b)
        assert volume == pytest.approx(0.0008)
        return 0, filler, sections

    monkeypatch.setattr(_kernel, "_intersection", empty)
    for x, y in [(0, 1.9998), (1.9998, 0)]:
        check = part_check(box(x), box(y))
        assert check["status"] == "fail" and check["reason"] == "common_interior"
        point = check["contact_evidence"]["point_mm"]
        assert 1.9998 < point[0] < 2
        assert all(0 < v < 2 for v in point[1:])


def test_a_point_inside_the_pose_uncertainty_cannot_settle_a_contact(monkeypatch):
    assembly = scene(box(0), box(2))
    check = part_check(box(0), box(2))
    measurement = {k: check[k] for k in ("gap_mm", "nearest_mm", "interference_mm3")}
    measurement["contact_evidence"] = {
        "method": "common_interior",
        "point_mm": [2, 1, 1],
        "guard_mm": 1e-6,
        "boundary_distances_mm": [1.2e-6, 1.2e-6],
    }
    monkeypatch.setattr(_kernel, "measure", lambda *args: measurement)
    monkeypatch.setattr(assembly, "_pose_noise", lambda *args: 0.3e-6)
    row = declared(assembly)["static_pairs"]["witnesses"][0]
    assert row["status"] == "unknown" and row["reason"] == "placement_precision"


@pytest.mark.parametrize(
    "a,b,method",
    [
        (box(0), box(2), "separating_axis"),
        (pin(0.5), bore(), "opposed_faces"),
        (bore(), pin(0.5), "opposed_faces"),
        (
            design(dict(id="ball", op="sphere", center=[-1, 1, 1], radius=1)),
            box(0),
            "sphere_plane",
        ),
    ],
)
def test_real_support_needs_an_explicit_declaration(a, b, method):
    ordinary = part_check(a, b)
    assert ordinary["status"] == "unknown" and engine.can_allow_contact(ordinary)
    assert part_check(a, b, 0.1)["status"] == "fail"
    pair = declared(scene(a, b))["static_pairs"]["witnesses"][0]
    assert pair["status"] == "pass" and pair["reason"] == "nominal_contact_allowed"
    assert pair["contact_evidence"]["method"] == method


def test_oblique_seat_uses_actual_opposed_input_faces():
    a, b = box(0), box(2)
    for doc in (a, b):
        doc["features"][0]["frame"] = Frame.axis_angle((1, 2, 3), 29, (8, 3, 6)).to_dict()
    result = declared(scene(a, b))["static_pairs"]
    assert result["status"] == "pass"
    assert result["witnesses"][0]["contact_evidence"]["faces"] == {"plane": 1}


@pytest.mark.parametrize("offset", [0, math.ulp(3), -math.ulp(3), -1e-13])
def test_tilted_ball_needs_the_radial_witness_and_both_supports(offset):
    plate, tip = box(32), ball(33, offset)
    for a, b, index in [(plate, tip, 1), (tip, plate, 0)]:
        ordinary = part_check(a, b)
        assert ordinary["status"] == "unknown" and engine.can_allow_contact(ordinary)
        assert part_check(a, b, 0.0003)["status"] == "fail"
        pair = declared(scene(a, b))["static_pairs"]["witnesses"][0]
        assert pair["status"] == "pass" and pair["reason"] == "nominal_contact_allowed"
        data = pair["contact_evidence"]
        assert data["method"] == "sphere_plane" and data["sphere_index"] == index
        assert data["point_mm"] == pytest.approx([33, 1, 2], abs=1e-13)
        assert data["normal"] == [0, 0, 1]
        assert data["signed_gap_mm"] == pytest.approx(offset, abs=math.ulp(3))
        assert max(map(abs, data["limits_mm"])) <= data["limit_mm"] <= 1e-12
        # Different kernels can report no section at representation precision.
        if size := data["section_radius_mm"]:
            assert math.hypot(size, 1 + data["signed_gap_mm"]) == pytest.approx(1, abs=2e-15)


@pytest.mark.parametrize("angle", [1e-8, 1e-6])
@pytest.mark.parametrize("rotation", [0, 29])
def test_zero_gap_snapped_to_pole_reports_the_true_tangent(angle, rotation):
    world = Frame.axis_angle((1, 2, 3), rotation)
    plate, tip = box(0), ball()
    plate["features"][0]["frame"] = world.to_dict()
    tip["features"][0]["frame"] = world.compose(
        Frame.axis_angle((2, 1, 0), angle, (1, 1, 3))
    ).to_dict()
    for a, b in [(plate, tip), (tip, plate)]:
        row = part_check(a, b)
        assert engine.can_allow_contact(row)
        assert row["contact_evidence"]["method"] == "sphere_plane"
        for p in row["nearest_mm"]:
            assert math.dist(p, world.point((1, 1, 2))) < 1e-13


def test_rotated_plane_support_is_checked_in_its_own_frame():
    frame = Frame.axis_angle((1, 2, 3), 29, (8, 3, 6))
    plate, tip = box(0), ball()
    plate["features"][0]["frame"] = frame.to_dict()
    tip["features"][0]["frame"] = frame.compose(
        Frame.axis_angle((2, 1, 0), 11, (1, 1, 3))
    ).to_dict()
    for a, b in ((plate, tip), (tip, plate)):
        row = declared(scene(a, b))["static_pairs"]["witnesses"][0]
        assert row["status"] == "pass"
        data = row["contact_evidence"]
        assert data["method"] == "sphere_plane"
        assert data["point_mm"] == pytest.approx(frame.point((1, 1, 2)), abs=1e-12)
        assert data["normal"] == pytest.approx(frame.to_dict()["z"], abs=1e-12)


@pytest.mark.parametrize(
    "plate,tip",
    [
        (box(0), ball(0)),  # Outside rim
        (box(0), ball(-1e-4)),  # Projection just outside the trim
        (bore(), ball(1.5)),  # Hole rim
        (box(1e6), ball(1e6 + 1)),
        (box(0), ball(offset=-1e-4)),
        (box(0), ball(offset=-2e-8)),
        (box(0), ball(offset=-2e-12)),
        (box(0), ball(offset=2e-12)),
        (box(0), ball(offset=2e-8)),
        (
            box(0),
            design(
                *ball()["features"],
                dict(id="tool", op="box", origin=[-2, -2, 0], size=[3, 6, 6]),
                dict(id="half", op="cut", left="s", right="tool"),
            ),
        ),
        (
            box(0),
            design(
                *ball()["features"],
                dict(id="arm", op="box", origin=[1, 1, 3], size=[2, 0.2, 0.2]),
                dict(id="leg", op="box", origin=[2.5, 1, 1.8], size=[0.2, 0.2, 1.3]),
                dict(id="span", op="fuse", left="arm", right="leg"),
                dict(id="tip", op="fuse", left="span", right="s"),
            ),
        ),
        (
            design(
                *box(0)["features"],
                dict(id="boss", op="box", origin=[0, 0, 1], size=[0.1, 0.1, 1.02]),
                dict(id="plate", op="fuse", left="b", right="boss"),
            ),
            ball(),
        ),
    ],
)
def test_a_local_ball_plane_extremum_alone_cannot_authorize_contact(plate, tip):
    for a, b in ((plate, tip), (tip, plate)):
        assert not engine.can_allow_contact(part_check(a, b))
        assert declared(scene(a, b))["static_pairs"]["status"] in ("unknown", "fail")


def test_ball_plane_rejects_excess_pose_noise_and_malformed_worker_evidence(monkeypatch):
    assembly = scene(box(0), ball())
    monkeypatch.setattr(assembly, "_pose_noise", lambda *args: 1e-10)
    row = declared(assembly)["static_pairs"]["witnesses"][0]
    assert row["status"] == "unknown" and row["reason"] == "placement_precision"
    req = dict(id="c", kind="clearance", minimum_mm=0)
    check = part_check(box(0), ball())
    assert _evidence._clearance(check, req)
    for change in (
        {"sphere_index": True},
        {"sphere_center_mm": [0, 0, 0]},
        {"normal": [0, 0, -1]},
        {"point_mm": [1, 1, 2 + 1e-8]},
        {"signed_gap_mm": -1e-8},
        {"limits_mm": [0.001, 0]},
        {"limit_mm": 1e-12},
        {"scale_mm": 1e6},
        {"section_radius_mm": 1e-7},
        {"radius_mm": math.inf},
    ):
        bad = {**check, "contact_evidence": {**check["contact_evidence"], **change}}
        assert not engine.can_allow_contact(bad)
        assert not _evidence._clearance(bad, req)


def test_ball_plane_rejects_unrelated_intersection_curves(monkeypatch):
    intersection = _kernel._intersection

    def contradictory(a, b):
        volume, filler, _ = intersection(a, b)
        return volume, filler, (object(), object())

    monkeypatch.setattr(_kernel, "_intersection", contradictory)
    for a, b in [(box(0), ball()), (ball(), box(0))]:
        assert not engine.can_allow_contact(part_check(a, b))
        assert declared(scene(a, b))["static_pairs"]["status"] == "unknown"


@pytest.mark.parametrize("a,b", [(box(0), box(2 - 2e-8)), (pin(0.5 + 2e-8), bore())])
def test_nearly_coincident_input_supports_with_a_real_offset_never_pass(a, b):
    for left, right in [(a, b), (b, a)]:
        result = declared(scene(left, right))["static_pairs"]
        assert result["status"] in ("unknown", "fail")
        assert not engine.can_allow_contact(part_check(left, right))


def test_one_leg_seated_on_a_plate_cannot_excuse_the_other_leg_crossing_it():
    plate = design(dict(id="plate", op="box", origin=[0, 0, 0], size=[4, 4, 1]))
    d = 2e-8
    bridge = design(
        dict(id="top", op="box", origin=[0, 0, 2], size=[4, 4, 1]),
        dict(id="seat", op="box", origin=[0, 0, 1], size=[1, 4, 1]),
        dict(id="tip", op="box", origin=[3, 0, 1 - d], size=[1, 4, 1 + d]),
        dict(id="step", op="fuse", left="top", right="seat"),
        dict(id="span", op="fuse", left="step", right="tip"),
    )
    assert declared(scene(plate, bridge))["static_pairs"]["status"] != "pass"


def test_failed_recheck_and_finite_search_miss_cannot_certify_contact(monkeypatch):
    monkeypatch.setattr(_contact, "_partition", lambda *args: None)
    row = declared(scene(pin(0.5), bore()))["static_pairs"]
    assert row["status"] == "unknown" and not row["complete"]
    assert row["witnesses"][0]["contact_evidence"]["method"] == "unresolved"

    def unavailable(*args):
        raise RuntimeError("native failure")

    monkeypatch.setattr(_contact, "_interior", unavailable)
    check = part_check(pin(0.5), bore())
    assert check["status"] == "unknown"
    assert check["contact_evidence"]["reason"] == "contact_recheck_failed"


def test_isolated_evidence_rechecks_the_witness_not_just_the_label():
    req = dict(id="c", kind="clearance", minimum_mm=0)
    check = part_check(box(0), box(2))
    assert _evidence._clearance(check, req)
    for changes in (
        {"contact_evidence": None},
        {"contact_evidence": {"method": "opposed_faces"}},
        {"nearest_mm": None},
        {"interference_mm3": 1},
        {"gap_mm": math.nan},
        {"minimum_mm": 0.001},
        {"status": "fail"},
    ):
        assert not engine.can_allow_contact({**check, **changes})
    del check["contact_evidence"]
    assert not _evidence._clearance(check, req)
    assert not engine.can_allow_contact(check)


def test_contact_proof_does_not_run_on_clear_or_contained_pairs(monkeypatch):
    monkeypatch.setattr(_contact, "evidence", lambda *args: pytest.fail("unnecessary recheck"))
    assert part_check(box(0), box(3))["status"] == "pass"
    small = design(dict(id="small", op="box", origin=[0.5, 0.5, 0.5], size=[1, 1, 1]))
    hit = part_check(box(0), small)
    assert hit["status"] == "fail" and hit["interference_mm3"] == pytest.approx(1)


def test_inconsistent_support_or_interior_cannot_cross_worker_boundary():
    rule = dict(id="c", kind="clearance", minimum_mm=0)
    interior = part_check(rib(1), rib(-1))
    axis = part_check(box(0), box(2))
    for row in (interior, axis):
        assert _evidence._clearance(row, rule)
    interior["contact_evidence"].update(
        point_mm=interior["nearest_mm"][0], boundary_distances_mm=[1, 1]
    )
    axis["contact_evidence"]["limits_mm"] = [2 - 4e-7, 2 + 4e-7]
    for row in (interior, axis):
        assert not engine._valid_contact(row)
        assert not _evidence._clearance(row, rule)


@pytest.mark.parametrize(
    ("offset", "status", "reason"),
    [(0, "fail", "common_interior"), (1e7, "unknown", "placement_precision")],
)
def test_gauge_and_region_respect_interior_witness_margin(offset, status, reason):
    # Only 5e-9 mm of margin remains above the guard at the shared point.
    a, b = rib(1, 2.01e-6), rib(-1, 2.01e-6)
    frame = Frame(origin=(offset, 0, 0)).to_dict()
    doc = dict(
        schema="os-mech/assembly/1",
        units="mm",
        parts=dict(a=a),
        instances=[dict(id="a", part="a", frame=frame)],
    )
    single = Assembly(doc)
    gauge = single.check_gauges([dict(id="g", design=b, frame=frame, minimum_mm=0)])
    world = rib(-1, 2.01e-6)
    world["features"][0]["frame"] = frame
    policy = dict(
        schema="os-mech/audit/1",
        units="mm",
        screen=dict(sample_walls=False),
        regions=[dict(id="zone", kind="keep_empty", region=world, instance="a")],
    )
    region = next(c for c in audit(single, policy)["checks"] if c["kind"] == "keep_empty")
    for row in (gauge["checks"][0], region):
        item = row["instances"][0]
        assert (item["status"], item["reason"]) == (status, reason)


@pytest.mark.parametrize("angle", [0, 20, 45])
@pytest.mark.parametrize("reverse", [False, True])
def test_touching_projection_does_not_prove_required_corner_contact(angle, reverse):
    a, b = box(0), box(2)
    b["features"][0]["origin"][1] = 2.0000001
    for body in (a, b):
        body["features"][0]["frame"] = Frame.axis_angle((1, 0, 0), angle).to_dict()
    placed = scene(b, a) if reverse else scene(a, b)
    for limit in (0, 2e-8):
        rule = dict(left="a", right="b", reason="corner", required=True, maximum_gap_mm=limit)
        check = placed.check_contacts([rule])
        assert check["status"] != "pass"
        policy = dict(
            schema="os-mech/audit/1",
            units="mm",
            contacts=[rule],
            required=["contacts"],
            screen=dict(sample_walls=False),
        )
        assert audit(placed, policy)["status"] != "pass"


def test_separation_uses_the_strongest_axis_at_edges():
    box_a = {"min": [0, 0, 0], "max": [2, 2, 2]}
    box_b = {"min": [2, 2.0000001, 0], "max": [4, 4.0000001, 2]}
    for left, right in ((box_a, box_b), (box_b, box_a)):
        proof = _contact._separation(left, right)
        assert proof["axis"] == "Y"
        assert proof["limits_mm"] == [2, 2.0000001]


def test_complementary_revolved_arcs_have_an_independent_support_bound():
    # A narrow shoe and a wide cap cut from one specified sphere. Fitting a
    # circle to each arc independently can yield different sphere centres.
    def on_sphere(r):
        radius = 27.08
        return [r, r * r / (radius + math.sqrt(radius**2 - r * r))]

    def arc(mid, end):
        return dict(arc=dict(through=on_sphere(mid), to=on_sphere(end)))

    def turn(first, *edges):
        profile = dict(start=first, segments=list(edges))
        return design(dict(id="turn", op="revolve", profile=profile))

    cap = turn(on_sphere(0), arc(6.9, 13.8), dict(line=[13.8, 5]), dict(line=[0, 5]))
    shoe = turn(
        [13.2, 2.8], dict(line=[13.71, 2.8]), dict(line=on_sphere(13.71)), arc(13.455, 13.2)
    )
    a = dict(id="a", part="cap")
    b = dict(
        id="b",
        part="shoe",
        parent="a",
        joint=dict(type="prismatic", axis=[0, 0, 1], value=0, limits=[-1, 1]),
    )
    placement = Assembly(
        dict(
            schema="os-mech/assembly/1",
            units="mm",
            parts=dict(cap=cap, shoe=shoe),
            instances=[a, b],
        )
    )
    spec = dict(left="a", right="b", reason="spherical seat")
    pair = placement.check_contacts([spec])["pairs"][0]
    proof = pair["measurement"]["contact_evidence"]
    assert proof["method"] == "opposed_faces" and proof["faces"] == {"sphere": 1}
    assert proof["support_error_mm"] <= 1e-9
    assert pair["status"] == "pass"
    if proof["support_error_mm"] > 1e-12:
        assert pair["measurement"]["relative_check"]["support_fit"] == "shared_meridian"
    for delta in (2**-36, 2**-31):
        shifted = placement.check_contacts(
            [dict(spec, maximum_gap_mm=0.0625)], positions={"b": delta}
        )
        assert shifted["status"] != "pass"


@pytest.mark.parametrize("z", [0, 100000])
def test_spherical_profile_fit_does_not_authorize_ball_travel(z):
    socket = design(
        dict(id="stock", op="box", origin=[-1, -1, -1], size=[2, 2, 1]),
        dict(id="tool", op="sphere", center=[0, 0, 0], radius=0.5),
        dict(id="cup", op="cut", left="stock", right="tool"),
    )

    def sphere(radius, position):
        return design(dict(id="ball", op="sphere", center=[0, 0, position], radius=radius))

    for extra in (0, 2**-32):
        slide = -(2**-32)
        # An equal radius change and shift can cancel on one pole only.
        assert not engine.can_allow_contact(part_check(socket, sphere(0.5 + extra, slide)))
        cup = dict(id="cup", part="p", frame=Frame((0, 0, z)).to_dict())
        joint = dict(type="prismatic", axis=[0, 0, 1], value=0, limits=[-1, 1])
        insert = dict(id="ball", part="q", parent="cup", joint=joint)
        pair = Assembly(
            dict(
                schema="os-mech/assembly/1",
                units="mm",
                parts=dict(p=socket, q=sphere(0.5 + extra, 0)),
                instances=[cup, insert],
            )
        )
        spec = dict(left="cup", right="ball", reason="spherical seat")
        policy = dict(
            schema="os-mech/audit/1", units="mm", contacts=[spec], screen=dict(sample_walls=False)
        )
        if not extra:
            assert audit(pair, policy)["status"] == "pass"
        pose = {"ball": slide}
        assert audit(pair, policy, positions=pose)["status"] != "pass"
        held = dict(id="hold", start=pose, end=pose, segments=1)
        assert audit(pair, dict(policy, paths=[held]))["status"] != "pass"
        assert (
            pair.check_contacts([dict(spec, maximum_gap_mm=0.0625)], positions=pose)["status"]
            != "pass"
        )


@pytest.mark.parametrize(
    "kind,radius,slide,lo,hi,limit",
    [
        ("sphere", 0.5, 2**-55, 0, 0, 0.0625),
        ("sphere", 16, 2**-50, 128, 188, 0.0625),
        ("cylinder", 16, 2**-50, 128, 188, 0.0625),
        ("sphere", 4096, 2**-42, 128, 188, 0.0625),
        ("cylinder", 4096, 2**-42, 128, 188, 0.0625),
        ("cylinder", 32768, -11 * 2**-43, 4096, 4160, 0),
    ],
)
def test_curved_support_must_retain_travel_after_recentering(kind, radius, slide, lo, hi, limit):
    # The relative frame represents the complete shift. When the centre
    # moves it can round back onto the old surface at the radius scale.
    assert radius + limit + slide == radius + limit
    pad = design(dict(id="stock", op="box", origin=[lo, -2, -1], size=[5, 4, 2]))
    x = hi + radius
    args = dict(center=[x, 0, 0]) if kind == "sphere" else dict(origin=[x, 0, -1], height=2)
    roller = design(dict(id="roller", op=kind, radius=radius, **args))
    a = dict(id="a", part="pad")
    b = dict(
        id="b",
        part="roller",
        frame=Frame((lo + 5 + limit - hi, 0, 0)).to_dict(),
        joint=dict(type="prismatic", axis=[1, 0, 0], value=0, limits=[-1, 1]),
    )
    placed = Assembly(
        dict(
            schema="os-mech/assembly/1",
            units="mm",
            parts=dict(pad=pad, roller=roller),
            instances=[a, b],
        )
    )
    spec = dict(left="a", right="b", reason="curved stop", maximum_gap_mm=limit)
    assert placed.check_contacts([spec])["status"] == "pass"
    pose = {"b": slide}
    shifted = placed.check_contacts([spec], positions=pose)
    assert shifted["status"] != "pass"
    if slide < 0:
        policy = dict(
            schema="os-mech/audit/1",
            units="mm",
            screen=dict(sample_walls=False),
            contacts=[dict(left="a", right="b", reason="roller stop")],
        )
        assert audit(placed, policy, positions=pose)["status"] != "pass"
        held = dict(id="hold", start=pose, end=pose, segments=1)
        assert audit(placed, dict(policy, paths=[held]))["status"] != "pass"


@pytest.mark.parametrize(
    "kind, radius, offset",
    [
        ("sphere", 32768, -11 * 2**-43),
        ("cylinder", 64, 1126 * 2**-50),
    ],
)
@pytest.mark.parametrize("base", [0, 100000])
def test_original_support_faces_retain_the_seated_motion(kind, radius, offset, base):
    r = radius
    if kind == "sphere":
        axis = [0, 0, 1]
        tilt = Frame.axis_angle((0, 1, 0), 45).to_dict()
        tool = dict(id="tool", op=kind, center=[0, 0, 0], radius=r, frame=tilt)
        stock = dict(
            id="stock", op="box", origin=[-2 * r, -2 * r, -2 * r], size=[4 * r, 4 * r, 2 * r]
        )
    else:
        axis = [1, 0, 0]
        tool = dict(id="tool", op=kind, origin=[0, 0, -2], radius=r, height=4)
        stock = dict(id="stock", op="box", origin=[-2 * r, -2 * r, -1], size=[4 * r, 4 * r, 2])
    seat = design(stock, tool, dict(id="cup", op="cut", left="stock", right="tool"))
    support = dict(id="a", part="seat", frame=Frame(tuple(base * x for x in axis)).to_dict())
    joint = dict(type="prismatic", axis=axis, value=0, limits=[-1, 1])
    slide = dict(id="b", part="insert", parent="a", joint=joint)
    scene = Assembly(
        dict(
            schema="os-mech/assembly/1",
            units="mm",
            parts=dict(seat=seat, insert=design(tool)),
            instances=[support, slide],
        )
    )
    touch = dict(left="a", right="b", reason="fitted bearing")
    policy = dict(
        schema="os-mech/audit/1", units="mm", contacts=[touch], screen=dict(sample_walls=False)
    )
    assert audit(scene, policy)["status"] == "pass"
    pose = {"b": offset}
    assert abs(offset) > 1e-12
    assert audit(scene, policy, positions=pose)["status"] != "pass"
    held = dict(id="hold", start=pose, end=pose, segments=1)
    held_report = audit(scene, dict(policy, paths=[held]))
    assert (
        next(row for row in held_report["checks"] if row["kind"] == "path_pairs")["status"]
        != "pass"
    )
    pair = scene.check_contacts([dict(touch, maximum_gap_mm=0.0625)], positions=pose)["pairs"][0]
    assert pair["status"] != "pass"
    assert pair["measurement"]["relative_check"]["native_support_error_mm"] >= abs(offset)


@pytest.mark.parametrize(
    "kind,radius,offset,limit",
    [
        ("box", 0, 2**-30, 0.0625),
        ("cylinder", 16, 5 * 2**-25, 0.0625),
        ("sphere", 32768, 5 * 2**-14, 0.0625),
        ("cylinder", 32768, 5 * 2**-14, 0.0625),
        ("drilled", 32768, 5 * 2**-14, 0.0625),
        ("tube", 16, 5 * 2**-25, 0.0625),
        ("tube", 32768, 5 * 2**-14, 0),
        ("tab", 32768, 5 * 2**-14, 0),
        ("tube_tab", 32768, 5 * 2**-14, 0.0625),
        ("tube_tab", 32768, 5 * 2**-14, 0),
        ("cylinder", 32768, 5 * 2**-14, 0),
    ],
)
def test_diagonal_stop_checks_the_opening_before_rounding(kind, radius, offset, limit):
    from fractions import Fraction

    sign = 1 if limit else -1
    origin = [-5, -4, -1] if sign > 0 else [0, 0, -1]
    stock = dict(id="stock", op="box", origin=origin, size=[5, 4, 2])
    pad = design(stock)
    if kind == "drilled":
        hole = dict(id="drill", op="cylinder", origin=[-3, -2, -2], height=4, radius=1)
        pad = design(stock, hole, dict(id="cut", op="cut", left="stock", right="drill"))
    if kind.endswith("tab"):
        # This lug masks the diagonal separation of the whole boxes but
        # changes neither the stop corner nor the nearest round rim.
        corner = [-5, -1, -1] if sign > 0 else [3, -1, -1]
        tab = dict(id="tab", op="box", origin=corner, size=[2, 2, 2])
        pad = design(stock, tab, dict(id="pad", op="fuse", left="stock", right="tab"))
    if kind == "box":
        body = design(dict(id="b", op=kind, origin=[0, 0, -1], size=[5, 4, 2]))
    elif kind not in ("sphere", "drilled"):
        x = sign * radius
        roller = dict(id="b", op="cylinder", radius=radius, origin=[x, 0, -1], height=2)
        body = design(roller)
        if kind.startswith("tube"):
            hole = dict(id="hole", op="cylinder", radius=radius / 2, origin=[x, 0, -2], height=4)
            body = design(roller, hole, dict(id="tube", op="cut", left="b", right="hole"))
    else:
        body = design(dict(id="b", op="sphere", radius=radius, center=[radius, 0, 0]))
    a = dict(id="a", part="pad")
    b = dict(
        id="b",
        part="body",
        frame=Frame((sign * limit, 0, 0)).to_dict(),
        joint=dict(type="prismatic", axis=[0, sign, 0], limits=[-1, 1], value=0),
    )
    scene = Assembly(
        dict(
            schema="os-mech/assembly/1",
            units="mm",
            parts=dict(pad=pad, body=body),
            instances=[a, b],
        )
    )
    rule = dict(left="b", right="a", required=True, maximum_gap_mm=limit, reason="corner")
    if limit:
        assert scene.check_contacts([rule])["status"] == "pass"
    if kind in ("drilled", "tube_tab") and limit:
        # Travel toward the interior of the face remains on the same land.
        assert scene.check_contacts([rule], positions={"b": -offset})["status"] == "pass"
    assert math.hypot(radius + limit, offset) == radius + limit
    assert (radius + Fraction(limit)) ** 2 + Fraction(offset) ** 2 > (
        radius + Fraction(limit or 1e-12)
    ) ** 2
    pose = {"b": offset}
    pair = scene.check_contacts([rule], positions=pose)["pairs"][0]
    assert pair["status"] != "pass"
    policy = dict(
        schema="os-mech/audit/1",
        units="mm",
        required=["contacts"],
        contacts=[rule],
        screen=dict(sample_walls=False),
    )
    assert audit(scene, policy, positions=pose)["status"] != "pass"
