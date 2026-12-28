"""Independent analytical oracle and full-assembly replay for the 18-trial clamp study."""

from cmath import phase, rect
from copy import deepcopy
from itertools import product
from math import degrees, hypot, pi, radians, sqrt

_NOMINAL = dict(
    ac=17, cd=hypot(14, 32) - 17, bd=hypot(28, 14), ax=-42, az=23, bz=41, stop_height=17, adjust=0
)
_RANGE = dict(ac=0.02, cd=0.02, bd=0.02, ax=0.02, az=0.02, bz=-0.02, stop_height=0.08, adjust=-0.05)
_DIRECTION = (
    (0.6578342450440017, 0.7531627354346393),
    (-0.2519041432499546, -0.9677521907045761),
    (0.5469430474130601, 0.8371698172333467),
    (-0.5469430474130601, -0.8371698172333467),
)


def _require(ok, label):
    if not ok:
        raise ValueError(label)


def _close(actual, target, tolerance=1e-6):
    if type(actual) not in (float, int) or not abs(actual - target) <= tolerance:
        raise ValueError(f"{actual!r} differs from {target} by more than {tolerance}")


def _solve(p):
    """Bisect the first lever contact, then project the BCD triangle on BC."""
    offsets = [p["diametral"] * complex(p[f"unit_{k}x"], p[f"unit_{k}z"]) for k in "abcd"]
    ea, eb, ec, ed = offsets
    a = complex(p["ax"], p["az"]) + ea
    b = complex(0, p["bz"]) + eb
    stop_edges = [complex(x, p["stop_height"]) - a for x in (-75, -65)]
    lo, hi = 70, 80
    for _ in range(48):
        h = (lo + hi) / 2
        lever = rect(1, radians(-h - 103.5))
        if min((z * lever).imag for z in stop_edges) > 6:
            lo = h
        else:
            hi = h
    _close(min((z * lever).imag for z in stop_edges), 6, 1e-9)
    _require(all(0 < (z * lever).real < 50 for z in stop_edges), "lever missed stop")
    c = a + rect(p["ac"], radians(h)) + ec
    axis = c - b - ed
    foot = (p["bd"] ** 2 + abs(axis) ** 2 - p["cd"] ** 2) / (2 * abs(axis))
    d = b + ed + axis / abs(axis) * complex(foot, -sqrt(p["bd"] ** 2 - foot**2))
    bd = complex(-28, 14) * p["bd"] / hypot(28, 14)
    v = (d - b - ed) / bd
    _close(abs(v), 1, 1e-9)
    _close(abs(d - c), p["cd"], 1e-9)
    body = b + v * complex(24, -34.5 + p["adjust"])
    q = max(0, (p["sheet"] + 4.5 - body.imag) / v.real)
    return dict(
        a=a,
        b=b,
        c=c,
        d=d,
        bd=bd,
        offsets=offsets,
        input_deg=h,
        rocker_deg=degrees(phase(v)),
        retained=q,
        tip_x=(body + 1j * v * q).real,
    )


def expected():
    """Return the analytical matrix with absolute project parameters for each trial."""
    rows = []
    for gap, sign, corner in product((0.06, 0.065), (0, -1, 1), (0, -1, 1)):
        p = {key: base + corner * _RANGE[key] for key, base in _NOMINAL.items()}
        p.update(diametral=gap, sheet=3)
        for letter, unit in zip("abcd", _DIRECTION, strict=True):
            p[f"unit_{letter}x"], p[f"unit_{letter}z"] = (sign * z for z in unit)
        state = _solve(p)
        q = state["retained"]
        margin = min(q - 0.2, 1 - q)
        rows.append(
            dict(
                overrides=p,
                status="pass" if margin >= 0 else "fail",
                size={0: "nominal", -1: "low", 1: "high"}[corner],
                offset={0: "center", -1: "decrease", 1: "increase"}[sign],
                retained_mm=q,
                spring_space_mm=12 - q,
                margin_mm=margin,
                input_deg=state["input_deg"],
                rocker_deg=state["rocker_deg"],
            )
        )
    _close(min(r["retained_mm"] for r in rows), 0.194836949365, 1e-9)
    _close(max(r["retained_mm"] for r in rows), 1.005386509850, 1e-9)
    _require(sum(r["status"] == "fail" for r in rows) == 2, "unexpected failure count")
    return rows


def validate(trials):
    """Compare unordered absolute overrides, verdicts and measured gaps to all 18 trials."""

    def key(p):
        return tuple(round(p[k], 10) for k in base)

    reference = expected()
    base = reference[0]["overrides"]
    unmatched = {key(r["overrides"]): r for r in reference}
    margins = []
    try:
        for item in trials:
            target = unmatched.pop(key({**base, **item["overrides"]}))
            _require(item["status"] == target["status"], f"bad verdict for {target}")
            for k in ("retained_mm", "spring_space_mm"):
                _close(item[k], target[k])
            margins.append(min(item["retained_mm"] - 0.2, item["spring_space_mm"] - 11))
            if "margin_mm" in item:
                _close(item["margin_mm"], target["margin_mm"])
    except (KeyError, TypeError) as exc:
        raise ValueError(f"missing field, duplicate or unexpected toggle trial {exc}") from exc
    _require(not unmatched, f"{len(unmatched)} missing toggle trials")
    return dict(
        status="pass",
        trials=18,
        expected_failures=2,
        minimum_margin_mm=min(margins),
    )


def _xyz(point, y=0.0):
    return [point.real, y, point.imag]


def _material(raw, p, solution):
    """Reposition hole centers in existing blanks, then freeze this one loaded pose."""
    from os_mech import Assembly

    doc = deepcopy(raw)
    s = solution
    items = {r["id"]: r for r in doc["instances"]}
    parts = doc["parts"]
    a, b, c, d = (s[k] for k in "abcd")
    ea, eb, ec, ed = s["offsets"]

    def feature(part, key):
        return next(x for x in parts[part]["features"] if x["id"] == key)

    # Two bores take opposite radial offsets relative to a common pin.
    for name, key, point in (
        ("bed", "supportA", a - ea),
        ("bed", "supportB", b - eb),
        ("crank", "A", 0j),
        ("crank", "C", complex(p["ac"], 0)),
        ("rocker", "B", 0j),
        ("rocker", "D", s["bd"]),
        ("link", "C", 0j),
        ("link", "D", complex(p["cd"], 0)),
    ):
        bore = feature(name, key)
        bore["radius"] = 4 + p["diametral"] / 2
        bore["frame"]["origin"] = _xyz(point, bore["frame"]["origin"][1])
        if key in parts[name].get("datums", {}):
            parts[name]["datums"][key].update(point=_xyz(point), radius=bore["radius"])
    stop = feature("bed", "shut_stop")
    stop["size"][2] = p["stop_height"] - stop["origin"][2]
    crank = rect(1, radians(s["input_deg"]))
    rocker = rect(1, radians(s["rocker_deg"]))
    link = (d - c) / p["cd"]
    for name, origin, axis in (
        ("crank", _xyz(a), crank),
        ("rocker", _xyz(b), rocker),
        ("link_R", _xyz(c, 8.4), link),
    ):
        item = items[name]
        item.pop("parent", None)
        item.pop("joint")
        item["frame"] = dict(origin=origin, x=_xyz(axis), z=_xyz(axis * 1j))
    for name, point, axis, offset in zip(
        "ABCD", (a, b, c, d), (1 + 0j, 1 + 0j, crank, rocker), (ea, eb, ec, ed), strict=True
    ):
        item = items["pin_" + name]
        item.pop("parent")
        item["frame"].update(origin=_xyz(point - offset / 2), x=_xyz(axis))
    sleeve = items["sleeve"]["frame"]
    sleeve["origin"][2] = p["adjust"]
    turn = rect(1, 2 * pi * p["adjust"])
    sleeve["x"] = [turn.real, turn.imag, 0]
    items["plunger"]["joint"]["value"] = s["retained"]
    for pt in feature("spring", "envelope")["profile"]:
        if pt[1] > 0:
            pt[1] = 12 - s["retained"]
    return Assembly(doc)


def _witness(raw, p):
    s = _solve(p)
    scene = _material(raw, p, s)
    frames = scene.frames()
    _require(len(frames) == 27, "unexpected assembly")
    # The centerline of the three measurement strips in the local sleeve frame.
    axis = frames["sleeve"]
    line = dict(
        id="travel", start_mm=list(axis.point([3.5, 0, -32])), end_mm=list(axis.point([3.5, 0, 26]))
    )
    out = scene.probe_segments([line], instances=["plunger", "sleeve", "cap"])
    _require(out["pairs"]["unknown"] == 0, "unresolved face section")
    spans = {
        r["instance"]: [[v["start_mm"], v["end_mm"]] for v in r["intervals"]]
        for r in out["paths"][0]["events"]
    }
    q = spans["cap"][0][0] - spans["sleeve"][-1][1]
    free = spans["sleeve"][0][0] - spans["plunger"][-1][1]
    _close(q, s["retained"], 1e-6)
    _close(free, 12 - s["retained"], 1e-6)
    pairs = [("bed", "crank"), ("plunger", "coupon"), ("spring", "sleeve"), ("spring", "plunger")]
    for letter in "ABCD":
        parts = ["bed"] if letter in "AB" else ["link_L", "link_R"]
        parts.append("crank" if letter in "AC" else "rocker")
        pairs.extend(("pin_" + letter, part) for part in parts)
    req = {
        "schema": "os-mech/assembly-requirements/1",
        "units": "mm",
        "checks": [
            dict(id=x + "_" + y, kind="clearance", left=x, right=y, minimum_mm=0) for x, y in pairs
        ],
    }
    contacts = scene.report(req)["checks"]
    _require(
        len(contacts) == 14 and {c["id"] for c in contacts} == {c["id"] for c in req["checks"]},
        "missing contact",
    )
    for check in contacts:
        _close(check["gap_mm"], 0, 1e-6)
        _close(check["interference_mm3"], 0, 1e-8)
        if check["id"] == "plunger_coupon":
            _close(check["nearest_mm"][0][0], s["tip_x"], 1e-5)
    return dict(
        stop_deg=s["input_deg"],
        rocker_deg=s["rocker_deg"],
        predicted_mm=s["retained"],
        cap_gap_mm=q,
        spring_gap_mm=free,
        tip_x_mm=s["tip_x"],
        section=line,
        intervals_mm=spans,
        contact_status={c["id"]: dict(status=c["status"], reason=c["reason"]) for c in contacts},
        max_contact_gap_mm=max(c["gap_mm"] for c in contacts),
        max_contact_overlap_mm3=max(c["interference_mm3"] for c in contacts),
    )


def replay_extremes(assembly_doc):
    """Rebuild the two limiting specimens in detached copies of the full native fixture."""
    measurements = {}
    for trial in expected():
        if trial["status"] == "fail":
            data = _witness(assembly_doc, trial["overrides"])
            measured = min(data["cap_gap_mm"] - 0.2, data["spring_gap_mm"] - 11)
            _close(measured, trial["margin_mm"])
            _require(measured < 0, "expected an out-of-range closed pose")
            measurements[trial["size"]] = dict(margin_mm=measured, **data)
    return measurements
