"""Single-blade release witnesses and prescribed roll attempts on the counter family."""

from __future__ import annotations

from itertools import product
from math import asin, atan2, cos, degrees, sin, sqrt

from os_mech import Assembly, Frame


def _require(ok, why):
    if not ok:
        raise ValueError(why)


def _near(actual, expected, what, tol=1e-5):
    _require(abs(actual - expected) <= tol, f"{what} expected {expected}, got {actual}")


def _feature(doc, part, key):
    for feature in doc["parts"][part]["features"]:
        if feature["id"] == key:
            return feature
    raise ValueError(f"Missing {part}.{key}")


def _pose(high, low, shift, span, pivot, side=1):
    a = side * (high - low) / span
    c = sqrt(1 - a * a)
    return Frame(
        origin=(0, side * shift + pivot * a, (high + low) / 2 + pivot * (1 - c)), z=(0, -a, c)
    )


def _gauge(key, part, frame, targets):
    return {
        "id": key,
        "design": part,
        "frame": frame.to_dict(),
        "minimum_mm": 0,
        "instances": targets,
    }


def _gauge_report(scene, gauges):
    """Missing clearances and missing touch trials are both failures of coverage."""
    _require(bool(gauges), "No release gauges requested")
    report = scene.check_gauges(gauges)
    checks = report["checks"]
    _require([g["id"] for g in gauges] == [c["id"] for c in checks], "Gauge inventory differs")
    total = exact = unresolved = 0
    for request, check in zip(gauges, checks, strict=True):
        rows = check["instances"]
        _require(
            bool(rows) and [p["instance"] for p in rows] == request["instances"],
            f"Gauge targets differ for {request['id']}",
        )
        for pair in rows:
            total += 1
            exact += pair["method"] == "exact"
            _require(pair["method"] in ("exact", "aabb"), f"Missing gauge method {pair}")
            if pair["reason"] == "unresolved_contact" or pair["status"] == "unknown":
                unresolved += 1
                _require(
                    pair["status"] == "unknown"
                    and pair["method"] == "exact"
                    and pair["reason"] == "unresolved_contact"
                    and pair["interference_mm3"] == 0
                    and 0 <= pair["gap_mm"] <= 1e-6,
                    f"Unexpected unresolved gauge {pair}",
                )
            elif pair["method"] == "aabb":
                _require(
                    pair["status"] == "pass" and pair["lower_bound_mm"] > request["minimum_mm"],
                    f"No separation bound {pair}",
                )
            elif pair["status"] == "pass":
                _require(
                    pair["reason"] == "clear"
                    and pair["interference_mm3"] == 0
                    and pair["gap_mm"] > request["minimum_mm"],
                    f"No measured clearance {pair}",
                )
            else:
                _require(
                    pair["status"] == "fail"
                    and pair["reason"] == "interference"
                    and pair["interference_mm3"] > 0,
                    f"Unexpected gauge result {pair}",
                )
    _require(
        report["pair_count"] == total
        and report["narrow_count"] == exact
        and report["culled_count"] == total - exact
        and report["unresolved_count"] == unresolved,
        "Gauge totals differ",
    )
    return report


def _interlock(doc):
    toe = _feature(doc, "lid", "toeN")
    bar = _feature(doc, "yoke", "bar")
    stop = _feature(doc, "bridge", "stock")
    width = _feature(doc, "lid", "roof")["size"][1]
    x, y, z = toe["origin"]
    top = z + toe["size"][2]
    bottom = bar["origin"][2]
    lift = stop["origin"][2] - bottom - bar["size"][2]
    seam = stop["origin"][2] + stop["size"][2]
    travel = (
        _feature(doc, "slide", "runner")["origin"][1] - _feature(doc, "bed", "tappetN")["origin"][1]
    )
    angle = atan2(travel, 2 * _feature(doc, "slide", "peg")["origin"][0])
    u, v = [s / 2 for s in bar["size"][:2]]
    corner_x = v * sin(angle) - u * cos(angle)
    corner_y = v * cos(angle) + u * sin(angle) - travel / 2
    _near(width, 38, "seam span")
    _near(seam, 14, "new seam height")
    _near(lift, 0.1, "yoke float")
    _near(travel, 1.6, "slide stroke")
    _near(corner_x, 0.945968, "projected corner X")
    _near(corner_y, 15.555967, "projected corner Y")
    _require(x < corner_x < x + toe["size"][0], "Corner outside toe width")
    fixed = ["bed", "rail", "bridge", "boltN", "boltS"]
    nodes = [n for n in doc["instances"] if n["id"] in fixed]
    # Each gauge addresses just one of the mirrored yoke positions.
    for sign in (-1, 1):
        mount = Frame.axis_angle((0, 0, 1), -degrees(angle), origin=(0, -sign * travel / 2, lift))
        nodes.append({"id": str(sign), "part": "yoke", "frame": mount.to_dict()})
    scene = Assembly(
        {**doc, "parts": {n["part"]: doc["parts"][n["part"]] for n in nodes}, "instances": nodes}
    )
    result = {}
    for high, low, expected in (
        (1.03, 0.03, (0.238922, 0.241291)),
        (0.50, 0.09, (0.232888, 0.237821)),
        (0.485, 0.120, (0.229922, 0.236246)),
    ):
        shifts = [0] if high > 1 else [-0.043, 0, 0.043]
        gauges = []
        heights = []
        for side, pivot, offset in product((1, -1), (10, seam), shifts):
            target = [str(side)]

            def sample(fraction, pre, side=side, pivot=pivot, offset=offset, high=high, low=low):
                h = pre + (high - pre) * fraction
                frame = _pose(
                    h, pre + (low - pre) * fraction, offset * fraction, width, pivot, side
                )
                # Vertical projection of the highest overlapping yoke corner onto the toe face.
                local_y = (
                    corner_y - fraction * offset + side * frame.z[1] * (pivot - top)
                ) / frame.z[2]
                _require(y < local_y < y + toe["size"][1], "Projected corner outside toe length")
                world_z = frame.point((0, local_y * side, top))[2]
                return world_z - bottom - lift, h, frame

            last = sample(1, 0)
            _require(last[0] > 0, "Specified roll misses the stop")
            gauges.append(_gauge(f"end{len(gauges)}", doc["parts"]["lid"], last[2], target + fixed))
            for pre in (0, low):
                _require(sample(0, pre)[0] < 0, "Prelift already intersects")
                a, b = 0.0, 1.0
                for _ in range(42):
                    m = (a + b) / 2
                    if sample(m, pre)[0] > 0:
                        b = m
                    else:
                        a = m
                t = (a + b) / 2
                heights.append(sample(t, pre)[1])
                for kind, delta in (("before", -0.04), ("touch", 0), ("after", 0.04)):
                    frame = sample(t + delta, pre)[2]
                    gauges.append(
                        _gauge(f"{kind}{len(gauges)}", doc["parts"]["lid"], frame, target)
                    )
        report = _gauge_report(scene, gauges)
        clear, after, volumes = [], [], []
        for row in report["checks"]:
            hit, *others = row["instances"]
            for other in others:
                _require(other["status"] == "pass", f"Fixed obstruction {other}")
            if row["id"].startswith("before"):
                _require(
                    hit["status"] == "pass" and hit["gap_mm"] > 0.013, f"Early collision {hit}"
                )
                clear.append(hit["gap_mm"])
            elif row["id"].startswith("touch"):
                _require(
                    hit["reason"] == "unresolved_contact"
                    and hit["interference_mm3"] == 0
                    and hit["gap_mm"] < 1e-6,
                    f"Incorrect contact {hit}",
                )
            else:
                _require(
                    hit["status"] == "fail" and hit["interference_mm3"] > 0.017, f"Unblocked {hit}"
                )
                (after if row["id"].startswith("after") else volumes).append(
                    hit["interference_mm3"]
                )
        _near(min(heights), expected[0], "First hit lower bound")
        _near(max(heights), expected[1], "First hit upper bound")
        _require(
            len(heights) == len(clear) == len(after) == 2 * len(volumes) == 8 * len(shifts),
            "Lost trial",
        )
        result[str(high)] = {
            "low_mm": low,
            "paths": len(heights),
            "pairs": report["pair_count"],
            "first_high_mm": [min(heights), max(heights)],
            "minimum_before_gap_mm": min(clear),
            "minimum_after_overlap_mm3": min(after),
            "endpoint_overlap_mm3": [min(volumes), max(volumes)],
        }
    return {
        "scope": "single_side_full_stroke_maximum_yoke_float",
        "roll_trials": result,
        "single_tool_opening": "undetermined",
    }


def _clip(points, lo, hi):
    """Vertices of a hook section clipped between two horizontal planes."""
    for i, (y, z) in enumerate(points):
        if lo <= z <= hi:
            yield y, z
        prev_y, prev_z = points[i - 1]
        for h in (lo, hi):
            if (prev_z - h) * (z - h) < 0:
                yield prev_y + (y - prev_y) * (h - prev_z) / (z - prev_z), h


def _drop(length, q, r=1.0):
    # Integrate the axial projection of an end-loaded cantilever by eight-point quadrature.
    total = 0.0
    for x, w in (
        (0.1834346424956498, 0.362683783378362),
        (0.525532409916329, 0.3137066458778873),
        (0.7966664774136267, 0.2223810344533745),
        (0.9602898564975363, 0.1012285362903763),
    ):
        for u in ((1 - x) * r / 2, (1 + x) * r / 2):
            total += w * sqrt(1 - (1.5 * q / length * u * (2 - u)) ** 2)
    return total * r * length / 2


class _Clip:
    """Dimensions and contact limits recovered from the unflexed native features."""

    def __init__(self, doc, pressed, long):
        self.arm = _feature(doc, "lid", "north_arm")
        path = self.arm["profile"]["segments"]
        inner, self.root = path[1]["arc"]["to"]
        tip = [edge["line"] for edge in path[2:7]]
        self.t = tip[1][0] - inner
        self.neutral = inner + self.t / 2
        self.length = self.root - tip[3][1]
        self.foot = [(inner, tip[3][1]), *tip]
        band = _feature(doc, "tray", "window_N")
        middle = band["frame"]["origin"][2]
        half = -band["profile"]["start"][1]
        self.bottom, self.ceiling = middle - half, middle + half
        self.board = -_feature(doc, "pcb", "board")["profile"]["start"][1]
        rim = _feature(doc, "tray", "exterior")["sections"][-1]
        self.width, self.seam = -2 * rim["profile"]["start"][1], rim["z"]
        lower, upper = _feature(doc, "tray", "core")["sections"]
        self.deck = lower["z"]
        self.wall = -lower["profile"]["start"][1]
        self.slope = (-upper["profile"]["start"][1] - self.wall) / (upper["z"] - self.deck)
        blade = _feature(pressed, "tool_N", "blade")
        self.edge = blade["origin"][1]
        self.tool_band = (blade["origin"][2], blade["origin"][2] + blade["size"][2])
        _near(self.width, 38, "shell span")
        _near(self.length, 12.85, "arm length")
        _near(self.t, 1.25, "arm thickness")
        _near(self.ceiling, 8.85, "window top")
        _near(self.edge, 16.92, "blade stop")
        _require(self.arm["height"] < -2 * band["profile"]["start"][0], "Arm wider than opening")
        self.guides = []
        for i in ("0", "1"):
            pin = _feature(doc, "tray", "pin" + i)
            hole = _feature(doc, "lid", "socket" + i)
            x, y, z = pin["origin"]
            r = doc["parts"]["tray"]["parameters"][pin["radius"][1:]]
            end = _feature(doc, "tray", ("taper" if long else "pin_lead") + i)
            _require(pin["origin"][:2] == hole["origin"][:2] == end["origin"][:2], "Off-axis guide")
            disks = [
                (z, r),
                (z + pin["height"], r),
                (end["origin"][2] + end["height"], end["radii"][1]),
            ]
            if long:
                pilot = _feature(doc, "tray", "pilot" + i)
                _near(pilot["origin"][2] + pilot["height"], end["origin"][2], "Taper start")
                disks.insert(-1, (end["origin"][2], pilot["radii"][1]))
            self.guides.append((x, y, hole, disks))

    def guide_margin(self, frame):
        # A tilted disk projects inside a circle of its original radius. Use the
        # tightest bore radius over its height range. The end disks bound a frustum.
        inverse = frame.inverse()
        gaps = []
        for x, y, hole, disks in self.guides:
            z0 = hole["origin"][2]
            r0, r1 = hole["radii"]
            slope = (r1 - r0) / hole["height"]
            for z, r in disks:
                _, yy, zz = inverse.point((x, y, z))
                top = zz + abs(frame.z[1]) * r
                gaps.extend((r0 + slope * (top - z0) - r - abs(yy - y), z0 + hole["height"] - top))
        return min(gaps)

    def nose(self, q):
        s = 1.5 * q / self.length
        c = sqrt(1 - s * s)
        base = self.root - _drop(self.length, q)
        return [
            (
                self.neutral - q + (y - self.neutral) * c + (z - self.foot[0][1]) * s,
                base - (y - self.neutral) * s + (z - self.foot[0][1]) * c,
            )
            for y, z in self.foot
        ]

    def solve(self, frame, side, blade):
        s, c = -frame.z[1], frame.z[2]
        _, dy, dz = frame.origin

        def sample(q):
            poly = [
                (c * y + side * (dy - z * s), dz + c * z + side * y * s) for y, z in self.nose(q)
            ]
            gap = min(
                (
                    self.wall + self.slope * (z - self.deck) - y
                    for lo, hi in ((self.deck, self.bottom), (self.ceiling, self.seam))
                    for y, z in _clip(poly, lo, hi)
                ),
                default=100.0,
            )
            if blade is not None:
                gap = min(
                    gap, min((blade - y for y, _ in _clip(poly, *self.tool_band)), default=100.0)
                )
            return gap, poly

        lo, hi = 0.0, 2.4
        if sample(0)[0] >= -1e-12:
            hi = 0.0
        else:
            for _ in range(32):
                q = (lo + hi) / 2
                if sample(q)[0] < 0:
                    lo = q
                else:
                    hi = q
        gap, poly = sample(hi)
        _require(gap >= -1e-9, "No admissible hook deflection")
        return hi, poly[4][1], min(y for y, z in poly) - self.board

    def shape(self, q):
        arm = self.arm.copy()
        if q:

            def edge(i, offset):
                r = i / 8
                s = 1.5 * q / self.length * r * (2 - r)
                return [
                    self.neutral - q * r * r * (3 - r) / 2 + offset * sqrt(1 - s * s),
                    self.root - _drop(self.length, q, r) - offset * s,
                ]

            inner = [edge(i, -self.t / 2) for i in range(1, 8)]
            outer = [edge(i, self.t / 2) for i in reversed(range(8))]
            seg = arm["profile"]["segments"]
            bent = [{"line": list(p)} for p in inner + self.nose(q) + outer]
            arm["profile"] = {**arm["profile"], "segments": seg[:2] + bent + seg[-2:]}
        return {"schema": "os-mech/design/1", "units": "mm", "features": [arm], "result": arm["id"]}


def _route(clip, high, low, shift):
    """Move one blade in, out, across outside the housing, then in and out again."""
    flat = (low, low, 0)
    rolled = (high, low, shift)
    level = (high, high, 0)
    edge = clip.edge
    previous = (0, 0, 0)
    count = 0
    peak = 0.0
    board = guide = 100.0
    samples = {}
    for stage, end, side, start_blade, end_blade in (
        ("prelift", flat, 0, 0, 0),
        ("press_N", flat, 1, 20, edge),
        ("roll", rolled, 1, edge, edge),
        ("withdraw_N", rolled, 1, edge, 20),
        ("transfer", rolled, 0, 0, 0),
        ("press_S", rolled, -1, 20, edge),
        ("level", level, -1, edge, edge),
        ("withdraw_S", level, -1, edge, 20),
        ("clear", (4.53, 4.53, 0), 0, 0, 0),
    ):
        steps = {"transfer": 1, "clear": 300}.get(stage, 100)
        for i in range(steps + 1):
            t = i / steps
            n, s, d = [a + (b - a) * t for a, b in zip(previous, end, strict=True)]
            frame = _pose(n, s, d, clip.width, clip.seam)
            guide = min(guide, clip.guide_margin(frame))
            blade = start_blade + (end_blade - start_blade) * t
            arms = [clip.solve(frame, j, blade if j == side else None) for j in (1, -1)]
            peak = max(peak, *(q for q, _, _ in arms))
            board = min(board, *(b for _, _, b in arms))
            count += 1
        previous = end
        samples[stage] = (frame, side, arms)
    north, south = samples["transfer"][2]
    _require(
        north[1] > clip.ceiling > south[1] and north[0] > 0 and south[0] == 0,
        "The two hooks must straddle the window after the N blade is withdrawn",
    )
    _require(all(q > 0 for q, _, _ in samples["press_S"][2]), "N shoulder did not stay caught")
    _require(all(q == 0 for q, _, _ in samples["clear"][2]), "Hooks did not release")
    _require(clip.foot[1][1] + 4.53 > clip.seam, "Hook tips did not clear the seam")
    strain = 1.5 * clip.t * peak / clip.length**2
    _require(
        board > 0.25 and strain < 0.025 and guide > 0,
        f"Insufficient margin: {board}, {strain}, {guide}",
    )
    return {
        "samples": count,
        "roll_deg": degrees(asin((high - low) / clip.width)),
        "transfer_lifts_mm": [high, low],
        "shift_mm": shift,
        "shoulders_mm": [north[1], south[1]],
        "transfer_deflections_mm": [north[0], south[0]],
        "peak_strain": strain,
        "board_reserve_mm": board,
        "sampled_guide_bound_mm": guide,
    }, samples


def _snap_solids(doc, pressed, clip, routes):
    """Test the native cover minus its two arms, the key and both reconstructed arm solids.
    The two tool targets are alternative placements of the same blade. Each stage
    selects exactly one placement, or neither when the blade has been removed.
    """
    fixed = ["tray", "pcb", "lcd", "switch", "plunger"]
    nodes = [n for n in doc["instances"] if n["id"] in fixed]
    parts = {n["part"]: doc["parts"][n["part"]] for n in nodes}
    parts["blade"] = pressed["parts"]["tool_N"]
    flip = Frame(x=(-1, 0, 0))
    for side, frame in ((1, Frame()), (-1, flip)):
        nodes.append({"id": f"blade{side}", "part": "blade", "frame": frame.to_dict()})
    scene = Assembly({**doc, "parts": parts, "instances": nodes})
    body = doc["parts"]["lid"].copy()
    body.pop("datums", None)
    _require(body["features"][-1]["source"] == "bored", "Unexpected cover structure")
    body.update(features=body["features"][:-3], result="bored")
    gauges = []
    for sign, f in ((1, Frame()), (-1, flip)):
        gauges.append(_gauge(f"collar{sign}", parts["blade"], f, fixed))
    expected = {("collar1", "tray"), ("collar-1", "tray")}
    for label, (_, samples) in routes.items():
        for stage in ("press_N", "roll", "transfer", "press_S", "level", "clear"):
            frame, side, arms = samples[stage]
            key = label + "_" + stage
            targets = fixed + ([f"blade{side}"] if side else [])
            gauges.append(_gauge(key + "_body", body, frame, targets))
            gauges.append(_gauge(key + "_key", doc["parts"]["key"], frame, targets))
            for (q, _, _), sign in zip(arms, (1, -1), strict=True):
                name = key + f"_arm{sign}"
                gauges.append(
                    _gauge(
                        name, clip.shape(q), frame if sign == 1 else frame.compose(flip), targets
                    )
                )
                if side == sign:
                    expected.add((name, f"blade{side}"))
                if sign == 1 and stage in ("transfer", "press_S", "level"):
                    expected.add((name, "tray"))
    report = _gauge_report(scene, gauges)
    contacts = set()
    for row in report["checks"]:
        for pair in row["instances"]:
            name = row["id"], pair["instance"]
            if pair["reason"] == "unresolved_contact" and pair["interference_mm3"] == 0:
                contacts.add(name)
            else:
                _require(pair["status"] == "pass", f"Unexpected contact {name}: {pair}")
        if row["id"].endswith("_transfer_body"):
            label = row["id"].removesuffix("_transfer_body")
            gap = row["instances"][0]["gap_mm"]
            _require(gap > 0.007, "Insufficient transfer clearance")
            routes[label][0]["transfer_body_gap_mm"] = gap
    _require(contacts == expected, f"Unexpected contact set: {contacts ^ expected}")
    return {
        "pairs": report["pair_count"],
        "exact": report["narrow_count"],
        "unresolved_contacts": len(contacts),
        "overlaps": 0,
    }


def check(name, assembly_doc, read_fixture):
    """Replay one case using the existing blade fixture or just the interlock assembly."""
    try:
        if name == "interlock":
            return _interlock(assembly_doc)
        if name not in ("snap", "snap_robust"):
            raise ValueError(f"Unknown release case {name!r}")
        long = name == "snap_robust"
        pressed = read_fixture(
            "states/dual_depress.json" if long else "states/nominal_squeezed.json"
        )
        clip = _Clip(assembly_doc, pressed, long)
        routes = (
            {"shifted": _route(clip, 0.50, 0.09, 0.043), "centered": _route(clip, 0.485, 0.12, 0)}
            if long
            else {"original": _route(clip, 1.03, 0.03, 0)}
        )
        solids = _snap_solids(assembly_doc, pressed, clip, routes)
        return {
            "scope": "sampled_arm_sections_and_six_native_stages_per_route",
            "dual_only_requirement": "not_met",
            "blade_count": 1,
            "window_top_mm": clip.ceiling,
            "routes": {k: v[0] for k, v in routes.items()},
            "native": solids,
        }
    except (KeyError, IndexError, TypeError, ZeroDivisionError) as exc:
        raise ValueError(f"{name} invalid release station: {exc}") from exc
