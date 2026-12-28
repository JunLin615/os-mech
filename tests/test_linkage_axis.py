"""Spindle bearings remove lateral freedom while allowing axial rotation."""

import math

import pytest

from os_mech import Assembly, Frame
from os_mech.linkage import solve_linkage

ORIGIN = (0, 0, 0)
Z = (0, 0, 1)
OBLIQUE = (0.6, 0.8, 0)


def rotor(name, angle, axis, origin=ORIGIN):
    return {
        "id": name,
        "part": "rod",
        "joint": {
            "type": "revolute",
            "axis": axis,
            "pivot": origin,
            "limits": [-180, 180],
            "value": angle,
        },
    }


def bearing(angle, *, axis=OBLIQUE, kind="coaxial", driven=False):
    part = {
        "schema": "os-mech/design/1",
        "units": "mm",
        "result": "rod",
        "features": [{"id": "rod", "op": "cylinder", "origin": ORIGIN, "radius": 5, "height": 40}],
    }
    shaft = rotor("shaft", angle, axis)
    shaft["frame"] = Frame(x=Z if axis != Z else (1, 0, 0), z=axis).to_dict()
    tip = {"point": ORIGIN, "axis": Z} if kind == "coaxial" else {"point": [0, 0, 25]}
    return {
        "schema": "os-mech/linkage/1",
        "units": "mm",
        "assembly": {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"rod": part},
            "instances": [shaft],
        },
        "constraints": [
            {
                "id": "seat",
                "kind": kind,
                "refs": [{"instance": "shaft", **tip}, {"point": ORIGIN, "axis": axis}],
            }
        ],
        "drivers": {"shaft": angle} if driven else {},
    }


@pytest.mark.parametrize("kind", ["coaxial", "point_on_line"])
@pytest.mark.parametrize("driven", [False, True])
@pytest.mark.parametrize("axis", [Z, OBLIQUE, (math.sqrt(0.5), math.sqrt(0.5), 0)])
def test_spin_along_bearing_axis_is_free_at_every_pose(kind, driven, axis):
    for angle in (0, 1, 5, 15, 30, 45, 60, 90, 120, 135, 150, -90):
        doc = bearing(angle, axis=axis, kind=kind, driven=driven)
        report = solve_linkage(doc)
        assert report["solved"] and report["rank"] == report["closure_rank"] == 0
        assert report["mobility"] == 1 and report["dof"] == int(not driven)
        assert report["positions"]["shaft"] == angle
        assert not report["ambiguous"] and report["redundant"] == ["seat"]
        actual = Assembly(doc["assembly"]).frames()["shaft"].point((0, 0, 25))
        assert math.dist(actual, [25 * c for c in axis]) < 1e-12


@pytest.mark.parametrize("kind", ["coaxial", "point_on_line"])
def test_nested_coaxial_rotors_retain_both_freedoms(kind):
    doc = bearing(30, kind=kind)
    instances = doc["assembly"]["instances"]
    instances[0]["parent"] = "sleeve"
    instances.append(rotor("sleeve", 0, OBLIQUE))
    report = solve_linkage(doc)
    assert report["dof"] == report["mobility"] == 2
    assert report["movable"] == ["shaft", "sleeve"]


@pytest.mark.parametrize("kind", ["point_on_line", "coaxial"])
@pytest.mark.parametrize("driven", [False, True])
@pytest.mark.parametrize("offset", [1e-3, 1e-9])
def test_one_eccentric_pin_only_fixes_the_sum_of_coaxial_angles(kind, driven, offset):
    axis = (2 / 3, 1 / 3, 2 / 3)
    doc = bearing(30, kind=kind, driven=driven)
    doc["search_branches"] = False
    doc["assembly"]["instances"] = [
        {**rotor("shaft", 30, axis), "parent": "sleeve"},
        rotor("sleeve", 19, axis),
    ]
    pin, guide = doc["constraints"][0]["refs"]
    pin["point"] = [25 * x for x in axis]
    pin["point"][0] += offset
    if kind == "coaxial":
        pin["axis"] = axis
    guide.update(axis=axis, point=Frame.axis_angle(axis, 49).point(pin["point"]))
    report = solve_linkage(doc)
    assert report["solved"] and report["closure_rank"] == report["mobility"] == 1
    assert report["dof"] == int(not driven)
    assert report["movable"] == ([] if driven else ["shaft", "sleeve"])

    # A second independent pin attached to the sleeve fixes its angle alone.
    seat = [25 * x for x in axis]
    seat[1] += offset
    doc["constraints"].append(
        {
            "id": "sleeve_pin",
            "kind": "point_on_line",
            "refs": [
                {"instance": "sleeve", "point": seat},
                {"point": Frame.axis_angle(axis, 19).point(seat), "axis": axis},
            ],
        }
    )
    for _ in range(2):
        locked = solve_linkage(doc)
        assert locked["solved"] and locked["mobility"] == locked["dof"] == 0
        doc["constraints"].reverse()


@pytest.mark.parametrize("kind", ["coaxial", "point_on_line"])
@pytest.mark.parametrize("offset", [0.0, 1e-9])
def test_attachment_expressed_in_an_inverse_frame_has_the_same_mobility(kind, offset):
    # A half turn about the XZ bisector exchanges Z and X. The represented
    # frame has a tiny loss of orthogonality on the inverse/forward round trip.
    frame = Frame.axis_angle((1, 0, 1), 180)
    doc = bearing(30, axis=Z, kind=kind)
    doc["search_branches"] = False
    doc["assembly"]["instances"][0]["frame"] = frame.to_dict()
    tip, guide = doc["constraints"][0]["refs"]
    tip["point"] = frame.inverse().point((offset, 0, 25))
    if kind == "coaxial":
        tip["axis"] = frame.inverse().direction(Z)
    guide["point"] = Frame.axis_angle(Z, 30).point((offset, 0, 0))
    report = solve_linkage(doc)
    assert report["solved"] and report["mobility"] == report["dof"] == int(offset == 0)


@pytest.mark.parametrize("gain", [1e-9, 1e-20])
def test_cancellation_in_a_rotation_does_not_hide_an_independent_slide(gain):
    # The pin stays on a plane normal to the shaft through every rotation.
    # A slide with a small component along that normal is constrained.
    doc = bearing(15)
    doc["search_branches"] = False
    doc["assembly"]["instances"] = [
        {**rotor("shaft", 15, OBLIQUE), "parent": "base"},
        {
            "id": "base",
            "part": "rod",
            "joint": {"type": "prismatic", "axis": [0, gain, 1], "limits": [-1, 1], "value": 0},
        },
    ]
    doc["constraints"] = [
        {
            "id": "stop",
            "kind": "point_on_plane",
            "refs": [
                {"instance": "shaft", "point": [0, 0, 25]},
                {"point": ORIGIN, "normal": OBLIQUE},
            ],
        }
    ]
    report = solve_linkage(doc)
    assert report["solved"] and report["rank"] == 1 and report["movable"] == ["shaft"]


@pytest.mark.parametrize("kind", ["coaxial", "point_on_line"])
@pytest.mark.parametrize("eccentricity", [0.001, 1e-7, 1e-9])
def test_weak_real_offset_can_clock_the_shaft(kind, eccentricity):
    # An independent transverse component can be much smaller than the axial
    # extent. A global magnitude cutoff would lose this physical control.
    doc = bearing(0, kind=kind)
    doc["search_branches"] = False
    tip, bearing_line = doc["constraints"][0]["refs"]
    target = Frame.axis_angle(OBLIQUE, 30)
    if kind == "point_on_line":
        tip["point"][0] = eccentricity
        bearing_line["point"] = target.direction((0, 0, eccentricity))
    else:
        length = math.hypot(1, eccentricity)
        tip["axis"] = [eccentricity / length, 0, 1 / length]
        bearing_line["axis"] = target.direction((0.6 / length, 0.8 / length, eccentricity / length))
    report = solve_linkage(doc)
    assert report["solved"] and report["rank"] == 1 and report["dof"] == 0
    assert report["positions"]["shaft"] == pytest.approx(30, abs=0.001)


def test_axial_slide_stop_removes_only_slide_then_an_off_axis_pin_fixes_spin():
    doc = bearing(30)
    doc["search_branches"] = False
    instances = doc["assembly"]["instances"]
    instances[0]["parent"] = "carriage"
    instances.append(
        {
            "id": "carriage",
            "part": "rod",
            "joint": {"type": "prismatic", "axis": OBLIQUE, "limits": [-10, 10], "value": 0},
        }
    )
    assert solve_linkage(doc)["dof"] == 2
    doc["constraints"].append(
        {
            "id": "stop",
            "kind": "point_on_plane",
            "value": 5,
            "refs": [{"instance": "shaft", "point": ORIGIN}, {"point": ORIGIN, "normal": OBLIQUE}],
        }
    )
    stopped = solve_linkage(doc)
    assert stopped["solved"] and stopped["dof"] == 1 and stopped["movable"] == ["shaft"]
    assert stopped["positions"]["carriage"] == pytest.approx(5)
    target = Frame.axis_angle(OBLIQUE, 37, origin=(3, 4, 0)).point((0, 0, 2))
    doc["constraints"].append(
        {
            "id": "pin",
            "kind": "coincident",
            "refs": [{"instance": "shaft", "point": [2, 0, 0]}, {"point": target}],
        }
    )
    locked = solve_linkage(doc)
    assert locked["solved"] and locked["dof"] == 0
    assert locked["positions"] == pytest.approx({"carriage": 5, "shaft": 37})


@pytest.mark.parametrize(
    ("frame", "pivot", "target"),
    [
        (Frame(origin=(0, 10.1, 0)), (0, 20.2, 0), (0, 30.3, 0)),
        (Frame(origin=(0, 0.1, 0)), (0, 0.2, 0), (0, 0.3, 0)),
        (Frame.axis_angle((1, 2, 3), 37, origin=(1e6, 5e5, -1e6)), (40, 20, 0), None),
    ],
)
def test_world_and_local_pivot_references_agree_after_rounding(frame, pivot, target):
    for angle in (0, 15, 30, 45, 90, 120):
        doc = bearing(angle)
        shaft = rotor("shaft", angle, Z, pivot)
        shaft.update(parent="base", frame=Frame(origin=pivot).to_dict())
        doc["assembly"]["instances"] = [
            {"id": "base", "part": "rod", "frame": frame.to_dict()},
            shaft,
        ]
        for reference in (
            {"point": target or frame.point(pivot)},
            {"instance": "base", "point": pivot},
        ):
            doc["constraints"] = [
                {
                    "id": "reach",
                    "kind": "distance",
                    "value": 50,
                    "refs": [reference, {"instance": "shaft", "point": [50, 0, 0]}],
                }
            ]
            report = solve_linkage(doc)
            assert report["solved"] and report["rank"] == 0 and report["mobility"] == 1
