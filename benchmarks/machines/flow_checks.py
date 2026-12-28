"""Whole-turn isolation and connected gauges for the three-port face valve.

Assume ideal face contact, straight bores and a constant-depth round-ended slot.
The bounded tube may adjust its height. Native gauges are fixed at z=4.4 mm and
exercise passage registration alone, with nominal sizes and no shaft translation.
These are geometric checks only. They cannot predict leakage, pressure or flow rate.
"""

from copy import deepcopy
from math import asin, atan2, cos, degrees, dist, hypot, pi, radians, sin

from os_mech import Assembly, Frame, check_gauges, material_intervals, section


def _require(condition, label):
    if not condition:
        raise ValueError(label)


def _near(value, target, tolerance=1e-6):
    _require(abs(value - target) <= tolerance, f"expected {target} +/- {tolerance}, got {value}")


def _cut(scene, name, z):
    plane = section(scene.parts[name], Frame(origin=(0, 0, z)))
    _require(plane["status"] == "ok", f"missing {name} section")
    curves = {"outer": [], "hole": []}
    for region in plane["regions"]:
        for loop in region["loops"]:
            curves[loop["role"]].extend(loop["curves"])
    return curves["outer"], curves["hole"], plane["area_mm2"]


def _profile(scene):
    """Measure the two windows, bores and blind round-ended passage from native solids."""
    _, bores, _ = _cut(scene, "housing", -14)
    (rim,), windows, _ = _cut(scene, "seat", 0.8)
    (outer,), slot, face_area = _cut(scene, "spindle", 4.4)
    for holes in (bores, windows):
        holes.sort(key=lambda c: c["center_mm"][1])
    outlets = {}
    for name, angle, bore, port in zip(
        ("A", "feed", "B"), (-75, 0, 75), bores, windows, strict=True
    ):
        for row, radius in ((bore, 3), (port, 3.1)):
            _require(row["type"] == "circle", "expected a round port")
            _near(row["radius_mm"], radius)
            _near(row["length_mm"], 2 * pi * radius)
        x, y = port["center_mm"]
        _near(dist((x, y), bore["center_mm"]), 0)
        _near(hypot(x, y), 18 if angle else 0)
        if angle:
            _near(degrees(atan2(y, x)), angle)
            outlets[name] = [x, y]

    _require(
        sorted(c["type"] for c in slot) == ["circle", "circle", "line", "line"], "slot profile"
    )
    inlet, tip = sorted(
        (c for c in slot if c["type"] == "circle"), key=lambda c: hypot(*c["center_mm"])
    )
    radius = tip["radius_mm"]
    pitch = hypot(*tip["center_mm"])
    _near(hypot(*inlet["center_mm"]), 0)
    _near(dist(tip["center_mm"], (18, 0)), 0)
    _near(radius, 3.8)
    for c in slot:
        _near(c["length_mm"], pi * radius if c["type"] == "circle" else pitch)
    area = pi * outer["radius_mm"] ** 2 - face_area
    _near(area, pi * radius**2 + 2 * radius * pitch)

    def bottom(x):
        trace = material_intervals(scene.parts["spindle"], [x, 0, 0], [x, 0, 31])
        _require(trace["status"] == "ok", "unresolved slot depth")
        (interval,) = trace["intervals"]
        _near(interval["end_mm"], 9.7)
        return interval["start_mm"]

    floor, roof = bottom(-12), bottom(12)
    depth = roof - floor
    _near(depth, 5.4)
    _near((floor + roof) / 2, 4.4)
    _near(rim["radius_mm"], 27.5)
    return dict(
        outlets_mm=outlets,
        pitch_mm=pitch,
        slot_radius_mm=radius,
        area_mm2=area,
        depth_mm=depth,
        seat_radius_mm=rim["radius_mm"],
        bore_radius_mm=bores[0]["radius_mm"],
        window_radius_mm=windows[0]["radius_mm"],
    )


def _bound(profile, phase, shift, expected_off):
    """One outlet must stay separated throughout each closed 0.05 degree interval."""
    pitch, r, w = profile["pitch_mm"], profile["slot_radius_mm"], profile["window_radius_mm"]
    ports = list(profile["outlets_mm"].values())
    step = 0.05
    half_turn = round(180 / step)
    # The two nonzero budgets include size errors and 0.50 mm local liner recovery.
    dr, dw, edge_loss, depth_loss, recovery = (0.03, 0.04, 0.05, 0.04, 0.50) if phase else (0,) * 5
    exclusion = r + dr + w + dw + shift
    # A point on the finite slot axis moves at most the pitch-circle chord.
    movement = 2 * pitch * sin(radians(phase + step / 2) / 2)
    simultaneous = 0
    half_width = 180
    weakest = float("inf")
    for i in range(-half_turn, half_turn):
        mid = radians(step * (i + 0.5))
        u, v = cos(mid), sin(mid)
        gaps = []
        for x, y in ports:
            along = min(pitch, max(0, x * u + y * v))
            gaps.append(hypot(x - along * u, y - along * v) - exclusion - movement)
        weakest = min(weakest, max(gaps))
        simultaneous += max(gaps) <= 0
        if min(gaps) <= 0:
            half_width = min(half_width, step * min(abs(i), abs(i + 1)))
    _require(not simultaneous and weakest > 3, "possible crossfeed or insufficient land")
    _near(2 * half_width, expected_off)
    a, b = (degrees(atan2(y, x)) for x, y in ports)
    spread = b - a
    exact = spread - 2 * (degrees(asin(exclusion / pitch)) + phase)
    _require(30 <= 2 * half_width <= exact, "invalid OFF interval")
    chord = 2 * pitch * sin(radians(phase) / 2)
    diameter = min(
        2 * (profile["bore_radius_mm"] - dr),
        2 * (w - shift - dw),
        2 * (r - shift - chord - dr),
        profile["depth_mm"] - depth_loss - recovery,
    )
    edge = profile["seat_radius_mm"] - edge_loss - pitch - shift - max(r + dr, w + dw)
    _near(diameter, 4.86 if phase else 5.4)
    _require(edge >= 4, "insufficient outer land")
    return dict(
        cells=2 * half_turn,
        motion_bound_mm=movement,
        step_deg=step,
        phase_budget_deg=phase,
        lateral_mm=shift,
        possible_double_open_cells=simultaneous,
        minimum_larger_gap_mm=weakest,
        bounded_off_deg=2 * half_width,
        equal_pitch_off_deg=exact,
        diameter_lower_mm=diameter,
        outer_land_mm=edge,
    )


def _bent_gauge(radius, pitch, angle):
    """A single connected swept-radius solid, including the two spherical elbows."""
    features = [
        dict(
            id="bridge",
            op="cylinder",
            origin=[0, 0, 0],
            height=pitch,
            radius=radius,
            frame=dict(origin=[0, 0, 4.4], x=[0, 1, 0], z=[1, 0, 0]),
        )
    ]
    solid = "bridge"
    for label, x in (("inlet", 0), ("outlet", pitch)):
        elbow = label + "_bend"
        features.extend(
            [
                dict(id=elbow, op="sphere", center=[x, 0, 4.4], radius=radius),
                dict(id=elbow + "_shape", op="fuse", left=solid, right=elbow),
                dict(id=label, op="cylinder", origin=[x, 0, -24], height=28.4, radius=radius),
                dict(id=label + "_shape", op="fuse", left=elbow + "_shape", right=label),
            ]
        )
        solid = label + "_shape"
    design = {"schema": "os-mech/design/1", "units": "mm", "features": features, "result": solid}
    return dict(
        id="wide" if radius == 2 else "thin",
        design=design,
        frame=Frame.axis_angle((0, 0, 1), angle).to_dict(),
        instances=["housing", "seat", "spindle"],
        minimum_mm=0.01,
    )


def _gauge_result(scene, profile, name, phase):
    x, y = profile["outlets_mm"][name]
    angle = degrees(atan2(y, x))
    pitch = profile["pitch_mm"]
    fault = phase == 10
    pose = dict(spindle=angle, index_pin=0)
    gauges = [_bent_gauge(r, pitch, angle) for r in ((2, 0.05) if fault else (2,))]
    report = check_gauges(scene, gauges, positions=pose, accelerate=False)
    _require(report["complete"] and report["narrow_count"] == 3 * len(gauges), "gauge coverage")
    _require(report["status"] == ("fail" if fault else "pass"), "unexpected station verdict")
    result = dict(positions=pose, query_id=report["query_id"])
    for gauge, check in zip(gauges, report["checks"], strict=True):
        key = gauge["id"]
        collision = fault and key == "wide"
        _require(check["id"] == key and check["status"] == ("fail" if collision else "pass"), key)
        rows = {r["instance"]: r for r in check["instances"]}
        _require(set(rows) == set(gauge["instances"]), "missing wetted part")
        for part, row in rows.items():
            if collision and part == "spindle":
                _require((row["status"], row["reason"]) == ("fail", "interference"), "wrong fault")
                _near(row["gap_mm"], 0)
                _near(row["interference_mm3"], 22.08367, 0.001)
            else:
                _require(row["status"] == "pass" and row["interference_mm3"] == 0, f"{key}/{part}")
                _require(row["gap_mm"] > 0.01, f"{key}/{part} gap")
        radius = 2 if key == "wide" else 0.05
        _near(rows["housing"]["gap_mm"], profile["bore_radius_mm"] - radius)
        _near(rows["seat"]["gap_mm"], profile["depth_mm"] / 2 - radius)
        if not collision:
            target = (
                0.7
                if key == "wide"
                else profile["slot_radius_mm"] - pitch * sin(radians(phase)) - radius
            )
            _near(rows["spindle"]["gap_mm"], target)
        result[key] = dict(
            status=check["status"],
            diameter_mm=2 * radius,
            minimum_gap_mm=min(r["gap_mm"] for r in rows.values()),
            spindle_overlap_mm3=rows["spindle"]["interference_mm3"],
        )
    return result


def _evaluate(assembly_doc):
    scene = Assembly(assembly_doc)
    profile = _profile(scene)
    bounds = {
        "nominal": _bound(profile, 0, 0, 104.9),
        "intake": _bound(profile, 1, 0.2, 100.8),
        "declared": _bound(profile, 2.2, 0.3, 97.4),
    }
    stations = []
    for phase, offset in ((0, 0), (-2.2, -0.3), (2.2, 0.3), (10, 0)):
        # Move the passage in spindle coordinates. Keep the shaft and the index fixed.
        if phase:
            doc = deepcopy(assembly_doc)
            passage = next(f for f in doc["parts"]["spindle"]["features"] if f["id"] == "passage")
            u, v = cos(radians(phase)), sin(radians(phase))
            passage["frame"] = dict(origin=[-offset * v, offset * u, 0], x=[u, v, 0], z=[0, 0, 1])
            scene = Assembly(doc)
            # A fixed-height gauge alone may miss a dropped passage transformation.
            _, slot, _ = _cut(scene, "spindle", 4.4)
            centers = [c["center_mm"] for c in slot if c["type"] == "circle"]
            for t in (0, profile["pitch_mm"]):
                point = (t * u - offset * v, t * v + offset * u)
                _near(min(dist(point, center) for center in centers), 0)
        measurements = {port: _gauge_result(scene, profile, port, phase) for port in ("A", "B")}
        stations.append(dict(phase_deg=phase, normal_offset_mm=offset, measurements=measurements))
    # Project the intersection of the cap window and groove on the groove normal.
    width = (
        profile["window_radius_mm"]
        + profile["slot_radius_mm"]
        - profile["pitch_mm"] * sin(radians(10))
    )
    _require(0.1 < width < 4, "expected connected but undersized passage")
    return dict(
        status="pass",
        scope="Ideal face contact and bounded in-plane registration. No fluid or seal model.",
        geometry=profile,
        whole_turn=bounds,
        bent_gauges=stations,
        fault_diameter_upper_mm=width,
    )


def check(name, assembly_doc, read_fixture):
    """Use the nominal valve assembly alone. A passing test requires the wide fault to fail."""
    _require(name == "valve", f"unknown flow case {name}")
    try:
        return _evaluate(assembly_doc)
    except (KeyError, IndexError, TypeError, StopIteration) as exc:
        raise ValueError("incomplete valve geometry or gauge evidence") from exc
