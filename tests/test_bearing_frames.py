"""An assembly origin must not decide whether two local material intervals join."""

import math

import pytest

from os_mech import Assembly, Frame, analyze_intervals, audit


def _plates(mode, delta):
    frame = Frame((17000, 0, 17000), (0.8, 0, -0.6), (0.6, 0, 0.8))
    z = 5 - delta if mode in ("repeated", "world") else 5
    feature = dict(id="pad", op="box", origin=[-250, -250, 0], size=[500, 500, z])
    part = dict(schema="os-mech/design/1", units="mm", features=[feature], result="pad")
    parent = dict(id="a", part="plate", frame=frame.to_dict())
    child = dict(id="b", part="plate", parent="a")
    instances = [parent, child]

    if mode == "world":
        child.pop("parent")
        child["frame"] = frame.compose(Frame((0, 0, 5))).to_dict()
    elif mode == "repeated":
        child["frame"] = Frame((0, 0, 5)).to_dict()
    else:
        child["frame"] = Frame.axis_angle((0, 0, 1), 37, (0, 0, 5)).to_dict()
        if mode == "nested":
            instances.insert(
                1, dict(id="carrier", part="plate", parent="a", frame=Frame((768, 0, 4)).to_dict())
            )
            child["parent"] = "carrier"
            child["frame"]["origin"] = [-768, 0, 1 + delta]
        elif mode == "slide":
            child["joint"] = dict(type="prismatic", axis=[0, 0, 1], value=delta, limits=[-1, 1])
        else:
            child["frame"]["origin"][2] += delta
            child["joint"] = dict(
                type="revolute", axis=[0, 0, 1], pivot=[0, 0, 5], value=22, limits=[-45, 45]
            )
    return Assembly(
        dict(schema="os-mech/assembly/1", units="mm", parts={"plate": part}, instances=instances)
    ), frame


@pytest.mark.parametrize("mode", ["world", "repeated", "nested", "slide", "hinge"])
@pytest.mark.parametrize("delta,slope", [(0, 1.25e-6), (2e-12, 1.25e-6), (2e-12, 1.0)])
def test_world_anchor_coincidence_does_not_erase_a_local_gap(mode, delta, slope):
    scene, frame = _plates(mode, delta)
    station = [50, 2, 5]
    normal = [-math.sqrt(1 - slope**2), 0, -slope]
    limit = 1e-8 if slope < 1 else 0
    patch = dict(
        relative_to="a",
        normal=normal,
        depth_mm=20,
        stations_mm=[station],
        location_tolerance_mm=1e-4,
    )
    rule = dict(
        left="b", right="a", reason="bearing", maximum_gap_mm=limit, required=True, patches=[patch]
    )
    row = scene.check_contacts([rule])["pairs"][0]
    policy = dict(
        schema="os-mech/audit/1",
        units="mm",
        contacts=[rule],
        required=["contacts"],
        screen={"sample_walls": False},
    )
    assert audit(scene, policy)["status"] == row["status"]

    # Both the world-space segment and the local-station query must reject
    # the excess. Only the local station preserves the exact specified slope.
    center = frame.point(station)
    axis = frame.direction(normal)
    start, end = (
        [x + sign * 20 * n for x, n in zip(center, axis, strict=True)] for sign in (-1, 1)
    )
    request = dict(
        schema="os-mech/interval-analysis/1",
        units="mm",
        segments=[dict(id="line", start_mm=start, end_mm=end)],
        checks=[dict(id="gap", metric="gap_mm", targets=["b", "a"], maximum=limit)],
    )
    report = analyze_intervals(scene, request)
    if delta:
        assert report["status"] != "pass"
        assert row["status"] != "pass"
        sample = row["patches"][0]["stations"][0]
        if slope < 1:
            if mode == "repeated":
                assert row["status"] == "fail"
            if row["status"] == "fail":
                assert sample["signed_gap_mm"] == pytest.approx(delta / slope, rel=0.001)
            else:
                # The native world placement can lose the slide or pivot
                # offset entirely. Contradictory raw crossings stay unresolved.
                assert sample["reason"] == "unresolved_probe"
                assert any(e["reason"] == "station_precision" for e in sample["unresolved"])
        elif "signed_gap_mm" in sample:
            assert sample["signed_gap_mm"] == pytest.approx(delta, abs=5e-16)
    elif mode != "world":
        assert row["status"] == report["status"] == "pass"
    else:
        assert row["status"] != "fail" and report["status"] != "fail"


@pytest.mark.parametrize("limit", [0, 0.0625])
@pytest.mark.parametrize("source", ["frame", "slide", "solid"])
def test_pair_without_stations_retains_relative_opening_at_a_distant_origin(limit, source):
    # The opening error is smaller than half an ulp of the world origin,
    # but exceeds the residual allowed on a nominal contact.
    origin = 100000
    extra = 7e-12
    assert origin + (5 + limit + extra) == origin + (5 + limit)

    def pad(height):
        feature = dict(id="pad", op="box", origin=[0, 0, 0], size=[8, 8, height])
        return dict(schema="os-mech/design/1", units="mm", features=[feature], result="pad")

    rule = dict(left="a", right="b", reason="pair closure", required=True, maximum_gap_mm=limit)
    policy = dict(
        schema="os-mech/audit/1",
        units="mm",
        required=["contacts"],
        contacts=[rule],
        screen=dict(sample_walls=False),
    )
    for excess in (0, extra):
        a = dict(id="a", part="lower", frame=Frame((0, 0, origin)).to_dict())
        b = dict(id="b", part="upper", parent="a", frame=Frame((0, 0, 5 + limit)).to_dict())
        if source == "slide":
            b["joint"] = dict(type="prismatic", axis=[0, 0, 1], limits=[0, 1], value=excess)
        elif source == "frame":
            b["frame"]["origin"][2] += excess
        parts = dict(lower=pad(5 - excess if source == "solid" else 5), upper=pad(5))
        scene = Assembly(
            dict(schema="os-mech/assembly/1", units="mm", parts=parts, instances=[a, b])
        )
        pair = scene.check_contacts([rule])["pairs"][0]
        relative = pair["proximity"]["relative_check"]
        assert relative["relative_to"] == "a"
        assert relative["gap_mm"] == pytest.approx(limit + excess, abs=1e-15)
        expected = "unknown" if excess else "pass"
        assert pair["status"] == relative["status"] == audit(scene, policy)["status"] == expected


@pytest.mark.parametrize("left", ["base", "zbase"])
def test_rebased_plate_uses_geometry_to_choose_a_reference(left):
    def pad(z, h):
        box = dict(id="pad", op="box", origin=[0, 0, z], size=[4, 4, h])
        return dict(schema="os-mech/design/1", units="mm", features=[box], result="pad")

    parts = dict(a=pad(99996, 4), b=pad(0, 3))
    lower = dict(id=left, part="a", frame=Frame((0, 0, -100000)).to_dict())
    for offset in (0, -5.5e-12, 5.5e-12):
        upper = dict(id="plate", part="b", frame=Frame((0, 0, offset)).to_dict())
        scene = Assembly(
            dict(schema="os-mech/assembly/1", units="mm", parts=parts, instances=[upper, lower])
        )
        for a, b in [(left, "plate"), ("plate", left)]:
            spec = dict(left=a, right=b, reason="support")
            pair = scene.check_contacts([spec])["pairs"][0]
            assert pair["status"] == ("unknown" if offset else "pass")
            if not offset:
                assert pair["proximity"]["relative_check"]["relative_to"] == "plate"


@pytest.mark.parametrize("origin,delta", [(100000, -7e-12), (1e8, -7e-9)])
@pytest.mark.parametrize("lower,upper", [("a", "b"), ("b", "a")])
def test_contact_permission_cannot_hide_a_slide_at_the_lower_bound(origin, delta, lower, upper):
    box = dict(id="pad", op="box", origin=[0, 0, 0], size=[8, 8, 5])
    part = dict(schema="os-mech/design/1", units="mm", features=[box], result="pad")
    base = dict(id=lower, part="p", frame=Frame((0, 0, origin)).to_dict())
    joint = dict(type="prismatic", axis=[0, 0, 1], limits=[-1, 1], value=0)
    plate = dict(id=upper, part="p", frame=Frame((0, 0, 5)).to_dict(), parent=lower, joint=joint)
    scene = Assembly(
        dict(schema="os-mech/assembly/1", units="mm", parts={"p": part}, instances=[base, plate])
    )
    assert origin + 5 + delta == origin + 5
    touch = dict(left=lower, right=upper, reason="seat")
    policy = dict(
        schema="os-mech/audit/1", units="mm", screen=dict(sample_walls=False), contacts=[touch]
    )
    assert audit(scene, policy)["status"] == "pass"
    pose = {upper: delta}
    allowance = audit(scene, policy, positions=pose)
    pairs = next(c for c in allowance["checks"] if c["kind"] == "static_pairs")
    assert allowance["status"] == pairs["status"] == "unknown"
    assert pairs["witnesses"][0]["relative_check"]["status"] == "unknown"

    # A held trajectory can start at a different position than the static pose.
    path = dict(id="held", start=pose, end=pose, segments=1)
    held = audit(scene, dict(policy, paths=[path]))
    proof = next(c for c in held["checks"] if c["kind"] == "path_pairs")
    assert held["status"] == proof["status"] == "unknown"
    assert proof["witnesses"][0]["coverage"] == "stationary"
    loose = dict(touch, required=True, maximum_gap_mm=0.0625)
    assert scene.check_contacts([loose], positions=pose)["status"] == "unknown"
    assert audit(scene, dict(policy, contacts=[loose]), positions=pose)["status"] == "unknown"


def test_opposed_faces_residual_counts_even_when_pose_noise_alone_is_small():
    box = dict(id="pad", op="box", origin=[0, 0, 0], size=[8, 8, 5])
    part = dict(schema="os-mech/design/1", units="mm", features=[box], result="pad")
    lower = dict(id="a", part="p", frame=Frame((0, 0, 128)).to_dict())
    upper = dict(id="b", part="p", frame=Frame((0, 0, 133 - 1.3e-12)).to_dict())
    scene = Assembly(
        dict(schema="os-mech/assembly/1", units="mm", parts={"p": part}, instances=[lower, upper])
    )
    rule = dict(left="a", right="b", reason="opposed faces", maximum_gap_mm=0.01)
    assert scene.check_contacts([rule])["status"] != "pass"


@pytest.mark.parametrize(
    "native,other,base,limit,slide",
    [
        (4, 4, 4, 0.0625, 2**-50),
        (128, 188, 128, 0.0625, 2**-47),
        (4096, 4160, 100000, 0.0625, 2**-42),
        (4096, 4160, 17000, 0, 11 * 2**-43),
        (4096, 4096, 4096, 0, -11 * 2**-43),
        (4096, 4160, 100000, 0.0625, -11 * 2**-43),
    ],
)
def test_travel_survives_both_native_and_world_placement(native, other, base, limit, slide):
    def pad(z):
        box = dict(id="pad", op="box", origin=[-4, -4, z], size=[8, 8, 5])
        return dict(schema="os-mech/design/1", units="mm", features=[box], result="pad")

    nominal = 0 if slide < 0 else limit
    a = dict(id="a", part="p", frame=Frame((0, 0, base - native)).to_dict())
    b = dict(
        id="b",
        part="q",
        frame=Frame((0, 0, base + 5 + nominal - other)).to_dict(),
        joint=dict(type="prismatic", axis=[0, 0, 1], limits=[-1, 1], value=0),
    )
    scene = Assembly(
        dict(
            schema="os-mech/assembly/1",
            units="mm",
            parts=dict(p=pad(native), q=pad(other)),
            instances=[a, b],
        )
    )
    spec = dict(left="a", right="b", reason="positive closure", required=True, maximum_gap_mm=limit)
    assert scene.check_contacts([spec])["status"] == "pass"
    pose = {"b": slide}
    assert scene.check_contacts([spec], positions=pose)["status"] == "unknown"
    policy = dict(
        schema="os-mech/audit/1", units="mm", contacts=[spec], screen=dict(sample_walls=False)
    )
    assert audit(scene, policy, positions=pose)["status"] == "unknown"
    if slide < 0:
        policy["contacts"] = [dict(left="a", right="b", reason="held")]
        policy["paths"] = [dict(id="at_rest", start=pose, end=pose, segments=1)]
        assert audit(scene, policy)["status"] == "unknown"


def test_recenter_on_inset_shoulders_instead_of_bounding_box_extrema():
    def support(low, size, lug, lug_size):
        features = [
            dict(id="stock", op="box", origin=low, size=size),
            dict(id="lip", op="box", origin=lug, size=lug_size),
            dict(id="pad", op="fuse", left="stock", right="lip"),
        ]
        return dict(schema="os-mech/design/1", units="mm", features=features, result="pad")

    lower = support([-4, -4, 0], [8, 8, 5.375], [-4, -4, 5], [1, 8, 2])
    upper = support([-1, -1, 0.375], [8, 2, 2], [6, -1, -1.5], [1, 2, 2])
    a = dict(id="a", part="lower")
    b = dict(
        id="b",
        part="upper",
        parent="a",
        frame=Frame((0, 0, 5.0625)).to_dict(),
        joint=dict(type="prismatic", axis=[0, 0, 1], limits=[-1, 1], value=0),
    )
    scene = Assembly(
        dict(
            schema="os-mech/assembly/1",
            units="mm",
            parts=dict(lower=lower, upper=upper),
            instances=[a, b],
        )
    )
    spec = dict(left="a", right="b", reason="inset shoulders", maximum_gap_mm=0.0625)
    assert scene.check_contacts([spec])["status"] == "pass"
    assert scene.check_contacts([spec], positions={"b": 2**-55})["status"] == "unknown"
