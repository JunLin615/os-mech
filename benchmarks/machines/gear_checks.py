"""Finite checks for the 20/50 reducer and both six-station Geneva designs."""

from cmath import phase, rect
from copy import deepcopy
from math import acos, asin, cos, degrees, dist, hypot, isfinite, radians, sin, sqrt

from os_mech import Assembly


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _near(label, value, reference, tolerance=1e-6):
    if not abs(value - reference) <= tolerance:
        raise ValueError(f"{label}: got {value}, expected {reference} +/- {tolerance}")


def _feature(doc, part, name):
    return next(f for f in doc["parts"][part]["features"] if f["id"] == name)


def _instance(doc, name):
    return next(i for i in doc["instances"] if i["id"] == name)


def _measure(scene, positions, left, right, collisions=()):
    """Each collision needs both a failure verdict and positive common volume."""
    requirements = {
        "schema": "os-mech/assembly-requirements/1",
        "units": "mm",
        "checks": [
            dict(id=k, kind="clearance", left=k, right=right, minimum_mm=1e-5) for k in left
        ],
    }
    report = scene.report(requirements, positions=positions)
    pairs = {}
    for item in report["checks"]:
        name = item["left"]
        gap, volume = item["gap_mm"], item["interference_mm3"]
        context = f"{name}/{right} at {positions}: {item}"
        _require(item["right"] == right and name not in pairs, context)
        _require(isfinite(gap) and isfinite(volume), context)
        if name in collisions:
            _require(item["status"] == "fail" and volume > 1e-5 and gap == 0, context)
        else:
            _require(item["status"] == "pass" and gap > 1e-5 and volume == 0, context)
        pairs[name] = dict(status=item["status"], gap_mm=gap, interference_mm3=volume)
    expected = "fail" if collisions else "pass"
    _require(set(pairs) == set(left) and report["status"] == expected, f"bad report at {positions}")
    return dict(positions=positions, right=right, status=report["status"], pairs=pairs)


def _probe(scene, positions, start, end):
    segment = dict(id="section", start_mm=start, end_mm=end)
    report = scene.probe_segments([segment], positions=positions, instances=["pinion", "wheel"])
    _require(report["pairs"]["unknown"] == 0, f"unresolved gear section at {positions}")
    length = dist(start, end)
    spans = {}
    for hit in report["paths"][0]["events"]:
        name = hit["instance"]
        _require(name not in spans and hit["status"] == "blocked", f"invalid section: {hit}")
        spans[name] = [[s["start_mm"], s["end_mm"]] for s in hit["intervals"]]
        _require(
            spans[name] and all(0 <= a < b <= length + 1e-6 for a, b in spans[name]),
            f"invalid material intervals at {positions}: {spans[name]}",
        )
    return spans


def _mesh_pose(angle, error=0):
    return dict(pinion=angle, wheel=3.6 - 0.4 * angle + error)


def _flank(scene, angle, side, error=0):
    # The line of action passes through the pitch point (15, 0).
    alpha = radians(20)
    dx, dy = 5 * sin(alpha), side * 5 * cos(alpha)
    pose = _mesh_pose(angle, error)
    spans = _probe(scene, pose, [15 - dx, -dy, 15], [15 + dx, dy, 15])
    # Positive means air. Negative means both solids fill part of this line.
    gap = min(max(w0 - p1, p0 - w1) for p0, p1 in spans["pinion"] for w0, w1 in spans["wheel"])
    expected = (0.08 - side * 37.5 * radians(error)) * cos(alpha)
    _near(f"flank {side} at {pose}", gap, expected)
    return dict(positions=pose, side=side, signed_gap_mm=gap, expected_mm=expected)


def _tooth_section(scene, raised):
    pose = _mesh_pose(180)
    spans = _probe(scene, pose, [17.05, 0, 9], [17.05, 0, 21])
    expected = {"wheel", "pinion"} if raised else {"wheel"}
    _require(set(spans) == expected, f"unexpected high-tooth section: {spans}")
    for name, intervals in spans.items():
        [(low, high)] = intervals
        _near(f"{name} entry", low, 1)
        _near(f"{name} exit", high, 11)
    return spans


def _raise_tooth(doc):
    """Modify only the circular land on the rear pinion tooth in a detached copy."""
    specimen = deepcopy(doc)
    pinion = _feature(specimen, "pinion", "teeth")
    wheel = _feature(specimen, "wheel", "teeth")
    curves = pinion["curves"]
    # Fixture pitch sequences contain two degree-ten working flanks per tooth.
    for profile, count, stride in ((pinion, 20, 8), (wheel, 50, 6)):
        rows = profile["curves"]
        _require(len(rows) == count * stride, "unexpected tooth count")
        _require(sum(c["degree"] == 10 for c in rows) == 2 * count, "unexpected flank count")
    tip_index = 10 * 8 + 3
    land = curves[tip_index]
    a, _, b = land["poles"]
    radius = hypot(*a)
    root = hypot(*wheel["curves"][0]["poles"][0])
    center = _instance(doc, "wheel")["joint"]["pivot"][0]
    _near("case center distance", center, 52.5)
    _near("pinion tip", radius, 16.5)
    _near("wheel root", root, 35.625)
    _require(a[0] < 0 and a[1] > 0 > b[1], "tooth 10 must face away from the mesh")
    _near("symmetric land", abs(complex(*a) - complex(*b).conjugate()), 0)
    half = degrees(phase(-complex(*b)))
    raised = radius + 0.6
    poles = [[v * raised / radius for v in point] for point in land["poles"]]
    curves[tip_index : tip_index + 1] = [
        dict(degree=1, poles=[a, poles[0]]),
        {**land, "poles": poles},
        dict(degree=1, poles=[poles[-1], b]),
    ]
    # At 180 degrees the whole +/-1 degree wedge, r=17 to 17.1, lies
    # inside the wheel root disk. Its farthest point is on its inner arc.
    height = min(f["z"] + f["height"] for f in (pinion, wheel)) - max(pinion["z"], wheel["z"])
    farthest = abs(center - rect(17, radians(1)))
    _require(half > 1 and farthest < root and height > 0, "root capture bound failed")
    minimum = radians(1) * (raised**2 - 17**2) * height
    _near("captured wedge volume", minimum, 0.595157275)
    return specimen, dict(
        tooth_index=10,
        tip_radius_mm=raised,
        tip_half_deg=half,
        farthest_radius_mm=farthest,
        wheel_root_mm=root,
        minimum_interference_mm3=minimum,
    )


def _reducer(doc):
    _near("input zero", _instance(doc, "pinion")["joint"]["value"], 0)
    _near("wheel phase", _instance(doc, "wheel")["joint"]["value"], 3.6)
    modified, bound = _raise_tooth(doc)
    scene = Assembly(doc)
    # Eight subdivisions of a pitch with alternating pressure lines, then a remote pose.
    phases = [_flank(scene, i * 2.25, (-1) ** i) for i in range(9)]
    phases.append(_flank(scene, 180, 1))
    offsets = [_flank(scene, 4.5, 1, err) for err in (0.08, 0.2)]
    phasing = _measure(scene, _mesh_pose(4.5, 0.2), ["pinion"], "wheel", ["pinion"])
    _near("phase interference", phasing["pairs"]["pinion"]["interference_mm3"], 0.70795, 0.005)
    nominal = _tooth_section(scene, False)
    bad = Assembly(modified)
    start = _measure(bad, _mesh_pose(0), ["pinion"], "wheel")
    _near("initial gap", start["pairs"]["pinion"]["gap_mm"], 0.08 * cos(radians(20)))
    jam = _measure(bad, _mesh_pose(180), ["pinion"], "wheel", ["pinion"])
    volume = jam["pairs"]["pinion"]["interference_mm3"]
    _require(volume > bound["minimum_interference_mm3"], "jam volume below captured wedge")
    _near("high tooth interference", volume, 2.1815, 0.01)
    return dict(
        status="pass",
        neutral_sections=phases,
        phase_sections=offsets,
        phase_fault=phasing,
        nominal_axial_intervals_mm=nominal,
        high_tooth=dict(
            bound=bound, start=start, jam=jam, axial_intervals_mm=_tooth_section(bad, True)
        ),
    )


def _handoff(doc, expected_angle, expected_width):
    """Intersect local pin and cam limits on the withdrawal branch of the mechanism."""
    star = doc["parts"]["geneva"]["parameters"]
    drive = doc["parts"]["carrier"]["parameters"]
    rim, half, recess = star["rim"], star["half"], star["hollow"]
    cam, cut = drive["ring"], drive["beta"]
    separation = (
        _instance(doc, "star")["joint"]["pivot"][0] - _instance(doc, "drive")["joint"]["pivot"][0]
    )
    crank = _instance(doc, "pin")["frame"]["origin"][0]
    pin = _feature(doc, "stud", "turned")["profile"][5][0]
    pocket = complex(*_feature(doc, "geneva", "hollow")["origin"][:2])
    _near("pocket azimuth", degrees(phase(pocket)), 30)
    _near("pocket radius", abs(pocket), 60)
    _near("crank arm", crank, 30)
    cap = acos((separation**2 + cam**2 - rim**2) / (2 * separation * cam))
    lip = sqrt(rim**2 - half**2)

    def lock_limit(azimuth, side):
        # At a stop the cam endpoint lies on a circular recess of the star.
        v = separation - rect(cam, azimuth)
        cosine = (abs(v) ** 2 + abs(pocket) ** 2 - recess**2) / (2 * abs(v) * abs(pocket))
        return degrees(phase(v) + side * acos(cosine))

    def limits(theta):
        z = separation - rect(crank, radians(theta))
        r = abs(z)
        # The limiting contact moves from the straight flank to the slot lip.
        if r <= hypot(lip, half - pin):
            arc = asin((half - pin) / r)
        else:
            arc = asin(half / rim) - acos((r**2 + rim**2 - pin**2) / (2 * r * rim))
        center = degrees(phase(z)) + 30
        lower, upper = center - degrees(arc), center + degrees(arc)
        cam_upper = lock_limit(min(cap, radians(theta - cut)), 1)
        return max(lower, lock_limit(-cap, -1)), min(upper, cam_upper), upper - cam_upper

    # Both profiles retain pin contact in this search interval.
    lo, hi = 60, 63.25
    _require(limits(lo)[2] < 0 < limits(hi)[2], "missing pin-to-cam crossing")
    for _ in range(40):
        mid = (lo + hi) / 2
        if limits(mid)[2] < 0:
            lo = mid
        else:
            hi = mid
    angle = (lo + hi) / 2
    low, high, residual = limits(angle)
    _near("pin-to-cam residual", residual, 0, 1e-8)
    _near("handoff angle", angle, expected_angle, 1e-4)
    _near("handoff width", high - low, expected_width, 1e-4)
    fixed_low, fixed_high, _ = limits(61.85)
    return dict(
        input_deg=angle,
        lower_deg=low,
        upper_deg=high,
        width_deg=high - low,
        spacing_mm=separation,
        within_half_degree=high - low <= 0.5,
        at_61_85_deg=[fixed_low, fixed_high],
    )


def _displace(doc, robust):
    """Outward float in both journals, retaining each rotor's actual pivot."""
    specimen = deepcopy(doc)
    parts = specimen["parts"]
    if robust:
        # Loose tolerance corner. The integral posts replace the original pilots.
        parts["carrier"]["parameters"].update(beta=45.62, ring=26.197)
        parts["geneva"]["parameters"].update(half=2.093, rim=52.69, hollow=26.2895)
        for j in (5, 6):
            _feature(specimen, "stud", "turned")["profile"][j][0] = 1.998
    for prefix, sign, name, part, bore in (
        ("in", -1, "drive", "carrier", "bearing"),
        ("out", 1, "star", "geneva", "journal"),
    ):
        if robust:
            support = _feature(specimen, "base", prefix + "_post")
            datum = parts["base"]["datums"][prefix + "_shaft"]
            support["frame"]["origin"][0] += sign * 0.0015
            datum["point"][0] += sign * 0.0015
            for j in (3, 4):
                support["profile"][j][0] = 3.999
            datum["radius"] = 3.999
            _feature(specimen, part, bore)["radius"] = 4.007
            parts[part]["datums"]["journal"]["radius"] = 4.007
            for item in specimen["instances"]:
                if item["id"].startswith(prefix + "_"):
                    item["frame"]["origin"][0] += sign * 0.0015
        rotor = _instance(specimen, name)
        pivot = rotor["joint"]["pivot"]
        pivot[0] += sign * (0.0094 if robust else 0.0095)
        rotor["frame"] = dict(origin=pivot.copy(), x=[1, 0, 0], z=[0, 0, 1])
    return specimen


def _geneva_measure(scene, angle, error, collisions=()):
    drive = max(-60, min(60, angle))
    ideal = degrees(phase(60 - rect(30, radians(drive))))
    pose = dict(drive=angle, star=ideal + error)
    return dict(error_deg=error, **_measure(scene, pose, ["drive", "pin"], "star", collisions))


def _bracket(scene, handoff):
    angle = handoff["input_deg"]
    low, high = handoff["lower_deg"], handoff["upper_deg"]
    return {
        "lower_inside": _geneva_measure(scene, angle, low + 0.01),
        "lower_outside": _geneva_measure(scene, angle, low - 0.01, ["drive"]),
        "upper_inside": _geneva_measure(scene, angle, high - 0.01),
        "upper_outside": _geneva_measure(scene, angle, high + 0.01, ["drive", "pin"]),
    }


def _geneva(doc, robust):
    centered = _handoff(doc, 62.71477 if robust else 61.67133, 0.37224 if robust else 0.45797)
    shifted = _displace(doc, robust)
    loose = _handoff(shifted, 62.88773 if robust else 61.80496, 0.46154 if robust else 0.53178)
    scene = Assembly(doc)
    moved = Assembly(shifted)
    middle = _geneva_measure(moved, 61.85, 0)
    running = {}
    for name, post in (("drive", "in_post"), ("star", "out_post")):
        match = _measure(moved, middle["positions"], [name], "stand" if robust else post)
        running[name] = match["pairs"][name]["gap_mm"]
        _near(f"{name} journal reserve", running[name], 0.0001 if robust else 0.0005)
    low, high = loose["at_61_85_deg"]
    _require(
        low < 0 < high and (low > -0.11) == robust and (high < 0.41) == robust,
        "unexpected range at historical endpoints",
    )
    replay = [
        _geneva_measure(moved, 61.85, -0.11, ["pin"] if robust else []),
        _geneva_measure(moved, 61.85, 0.41, ["drive", "pin"] if robust else []),
    ]
    broken = deepcopy(doc)
    parameters = broken["parts"]["carrier"]["parameters"]
    if robust:
        parameters["beta"] = 44.6
        control = _geneva_measure(scene, -11.2, 0)
        fault = _geneva_measure(Assembly(broken), -11.2, 0, ["drive"])
        _near("excess sector", fault["pairs"]["drive"]["interference_mm3"], 0.08786, 0.001)
        kind = "excess_sector"
    else:
        parameters["ring"] = 23.5
        control = _geneva_measure(scene, 90, 0.5, ["drive"])
        fault = _geneva_measure(Assembly(broken), 90, 0.5)
        _near("lost lock", fault["pairs"]["drive"]["gap_mm"], 0.23648, 0.0001)
        kind = "lost_lock"
    return dict(
        status="pass",
        centered=centered,
        displaced=loose,
        centered_brackets=_bracket(scene, centered),
        displaced_brackets=_bracket(moved, loose),
        journal_reserve_mm=running,
        displaced_center_pose=middle,
        original_endpoints=replay,
        fault=dict(kind=kind, control=control, modified=fault),
    )


def check(name, assembly_doc, read_fixture):
    """Validate a native assembly document. No additional fixture is needed."""
    try:
        if name == "reducer":
            return _reducer(assembly_doc)
        if name in ("indexer", "indexer_robust"):
            return _geneva(assembly_doc, name == "indexer_robust")
        raise ValueError(f"unknown gear case: {name}")
    except (KeyError, IndexError, TypeError, StopIteration, ArithmeticError) as exc:
        raise ValueError(f"{name}: missing or invalid geometry or measurement ({exc})") from exc
