"""Rebuild and verify the fixture bridge in the supplied world frame, in mm."""

import argparse
import itertools
import json
import math
import time
from pathlib import Path

from os_mech import Assembly, Frame, audit, build
from os_mech.exchange import compare_cad, import_cad, recognize
from os_mech.sections import material_intervals, section

ROOT = Path(__file__).resolve().parent
HALF_X, HALF_Y = 32, 20
SIDE, TIP, OPTICAL, WEB = 0.25, 0.40, 0.40, 2.0
EPS = 1e-6


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def close(a, b):
    return abs(a - b) <= EPS


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def read_step(path):
    return import_cad(path.read_bytes(), format="step", units="mm")


def design(*features):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": list(features),
        "result": features[-1]["id"],
    }


def plane(sign, z):
    return {"type": "plane", "normal": [0, 0, sign], "point": [0, 0, z]}


def horizontal(info, sign):
    return [
        f
        for f in info["faces"]
        if f["type"] == "plane" and math.dist(f["normal"], [0, 0, sign]) <= EPS
    ]


def bore(part):
    (hole,) = [
        f for f in recognize(part)["features"] if f["kind"] == "hole" and f["access"] == "through"
    ]
    frame = hole["frame"]
    require(math.dist(frame["z"], [0, 0, 1]) <= EPS, "Expected an axial bore")
    x, y, z = frame["origin"]
    return {
        "center_mm": [x, y],
        "axis": frame["z"],
        "radius_mm": hole["diameter_mm"] / 2,
        "z_mm": [z, z + hole["length_mm"]],
        "access": hole["access"],
    }


def profile(loop):
    """Use analytic section edges, never the deflection-dependent polyline."""
    edges = loop["curves"]
    if len(edges) == 1 and edges[0]["type"] == "circle":
        c = edges[0]
        require(close(c["length_mm"], math.tau * c["radius_mm"]), "Partial circle")
        return {"shape": "round", "center_mm": c["center_mm"], "radius_mm": c["radius_mm"]}
    require(
        len(edges) == 4 and all(e["type"] == "line" for e in edges),
        "Only circular and four-line profiles are supported",
    )
    points = [tuple(e["start_mm"]) for e in edges]
    x, y = zip(*points, strict=False)
    require(
        len(set(points)) == 4 and len(set(x)) == len(set(y)) == 2,
        "Expected square corners aligned with world X,Y",
    )
    return {
        "shape": "rectangle",
        "center_mm": [(min(x) + max(x)) / 2, (min(y) + max(y)) / 2],
        "size_xy_mm": [max(x) - min(x), max(y) - min(y)],
    }


def section_loops(part, z, role):
    cut = section(part, Frame(origin=(0, 0, z)))
    require(cut["status"] == "ok", f"Incomplete section at {z}")
    loops = [profile(loop) for r in cut["regions"] for loop in r["loops"] if loop["role"] == role]
    return sorted(loops, key=lambda p: p["center_mm"])


def probe(part, center, span):
    q = material_intervals(part, [*center, span[0]], [*center, span[1]])
    require(
        q["status"] == "ok" and len(q["intervals"]) == 1,
        f"Expected one axial material interval at {center}",
    )
    (interval,) = q["intervals"]
    return [interval["entry_mm"][2], interval["exit_mm"][2]]


def area(p):
    if p["shape"] == "round":
        return math.pi * p["radius_mm"] ** 2
    return math.prod(p["size_xy_mm"])


def half_widths(p):
    if p["shape"] == "round":
        return [p["radius_mm"]] * 2
    return [s / 2 for s in p["size_xy_mm"]]


def prism(name, p, levels):
    lo, hi = sorted(levels)
    x, y = p["center_mm"]
    if p["shape"] == "round":
        return {
            "id": name,
            "op": "cylinder",
            "origin": [x, y, lo],
            "radius": p["radius_mm"],
            "height": hi - lo,
        }
    w, h = p["size_xy_mm"]
    return {"id": name, "op": "box", "origin": [x - w / 2, y - h / 2, lo], "size": [w, h, hi - lo]}


def same_material(a, b):
    diff = compare_cad(a, b)
    volumes = diff["volume_mm3"]
    require(
        diff["status"] == "unchanged" and volumes["added"] == volumes["removed"] == 0,
        f"Solid mismatch {volumes}",
    )
    return {"status": diff["status"], "volume_mm3": volumes}


def measure(name, part, sign, span):
    """Find the broad inward face, then slice above its roots, before any tips."""
    info = part.inspect()
    planes = horizontal(info, sign)
    land = max(planes, key=lambda f: f["area_mm2"])
    z = land["point"][2]
    heights = [sign * (f["point"][2] - z) for f in planes if sign * (f["point"][2] - z) > EPS]
    station = z + sign * min(heights) / 2
    pins = section_loops(part, station, "outer")
    require(len(pins) == len(heights), "Expected a planar end on every projection")
    for i, p in enumerate(pins, 1):
        tip = probe(part, p["center_mm"], span)[1 if sign == 1 else 0]
        p.update(
            id=f"{name}-{i}",
            direction=[0, 0, sign],
            root_z_mm=z,
            tip_z_mm=tip,
            height_mm=sign * (tip - z),
        )
    hole = bore(part)
    lo, hi = info["bounds_mm"]["min"], info["bounds_mm"]["max"]
    outside = lo[2] if sign == 1 else hi[2]
    require(
        all(a <= -h and b >= h for a, b, h in zip(lo, hi, [HALF_X, HALF_Y], strict=False)),
        "Fixture does not span the plate",
    )
    # Test the entire inferred geometry against the original body in both directions.
    base = {
        "id": "base",
        "op": "box",
        "origin": [lo[0], lo[1], min(z, outside)],
        "size": [hi[0] - lo[0], hi[1] - lo[1], abs(outside - z)],
    }
    reference = design(
        base,
        prism("bore", dict(hole, shape="round"), span),
        {"id": "body", "op": "cut", "left": "base", "right": "bore"},
        *(prism(p["id"], p, [z, p["tip_z_mm"]]) for p in pins),
        {
            "id": "test",
            "op": "combine",
            "source": "body",
            "mode": "fuse",
            "tools": [p["id"] for p in pins],
        },
    )
    return {
        "land_z_mm": z,
        "direction": sign,
        "land": land,
        "bore": hole,
        "section_z_mm": station,
        "projections": pins,
        "bounds_mm": info["bounds_mm"],
        "design_id": info["design_id"],
        "reconstruction": same_material(part, reference),
    }


def make_plate(fixtures, axis, radius, levels):
    lo, hi = levels
    blank = {
        "id": "plate",
        "op": "box",
        "origin": [-HALF_X, -HALF_Y, lo],
        "size": [2 * HALF_X, 2 * HALF_Y, hi - lo],
    }
    tools = [
        prism(
            "passage", {"shape": "round", "center_mm": axis, "radius_mm": radius}, [lo - 1, hi + 1]
        )
    ]
    for f in fixtures.values():
        sign, z = f["direction"], f["land_z_mm"]
        for p in f["projections"]:
            expanded = p.copy()
            if p["shape"] == "round":
                expanded["radius_mm"] += SIDE
            else:
                expanded["size_xy_mm"] = [v + 2 * SIDE for v in p["size_xy_mm"]]
            tools.append(prism(p["id"], expanded, [z - sign, p["tip_z_mm"] + sign * TIP]))
    doc = design(
        blank,
        *tools,
        {
            "id": "adapter",
            "op": "combine",
            "source": "plate",
            "mode": "cut",
            "tools": [t["id"] for t in tools],
        },
    )
    doc["datums"] = {name: plane(-f["direction"], f["land_z_mm"]) for name, f in fixtures.items()}
    doc["datums"]["optical"] = {
        "type": "cylinder",
        "axis": [0, 0, 1],
        "point": [*axis, lo],
        "radius": radius,
        "side": "inner",
    }
    return doc


def clipped(doc, p, levels, mode):
    """Intersect a pin or recover a void from the actual imported solid."""
    window = {
        "shape": "rectangle",
        "center_mm": p["center_mm"],
        "size_xy_mm": [2 * h + 1 for h in half_widths(p)],
    }
    return design(
        *doc["features"],
        prism("window", window, levels),
        {"id": "isolated", "op": mode, "left": "window", "right": doc["result"]},
    )


def clearance(part, other, minimum, name):
    report = part.report(
        {
            "schema": "os-mech/requirements/1",
            "units": "mm",
            "checks": [{"kind": "clearance", "id": name, "against": other, "minimum_mm": minimum}],
        }
    )
    (check,) = report["checks"]
    require(check["status"] == "pass", f"Clearance check failed {check}")
    return check


def pockets(fixtures, parts, docs, levels, span, through):
    voids, fits = {}, {}
    for name, f in fixtures.items():
        s, z = f["direction"], f["land_z_mm"]
        loops = section_loops(parts["adapter"], f["section_z_mm"], "hole")
        require(len(loops) == len(f["projections"]) + 1, "Unexpected number of openings")
        for p in f["projections"]:
            key = p["id"]
            xy = p["center_mm"]
            (q,) = [loop for loop in loops if math.dist(loop["center_mm"], xy) <= EPS]
            require(q["shape"] == p["shape"], "Cross-section mismatch")
            stock = probe(parts["adapter"], xy, span)
            floor = stock[0 if s == 1 else 1]
            require(
                close(stock[1 if s == 1 else 0], levels[1 if s == 1 else 0]),
                "Pocket opens on the wrong face",
            )
            tip_gap = s * (floor - p["tip_z_mm"])
            q.update(id=key, opening_z_mm=z, floor_z_mm=floor, depth_mm=s * (floor - z))
            if q["shape"] == "round":
                sides = {"radial": q["radius_mm"] - p["radius_mm"]}
            else:
                sides = {}
                for i, axis in enumerate("xy"):
                    dh = half_widths(q)[i] - half_widths(p)[i]
                    dc = q["center_mm"][i] - xy[i]
                    sides[axis + "-"], sides[axis + "+"] = dh - dc, dh + dc
            require(
                all(close(v, SIDE) for v in sides.values()) and close(tip_gap, TIP),
                f"Side or tip mismatch on {key}",
            )
            # Both clipped geometries are extracted from STEP, without any tool history.
            pin = clipped(docs[name], p, levels, "common")
            slug = clipped(docs["adapter"], q, levels, "cut")
            fits[key] = {
                "status": "pass",
                "pocket": q,
                "side_clearance_mm": sides,
                "tip_clearance_mm": tip_gap,
                "stock_interval_z_mm": stock,
                "back_wall_mm": stock[1] - stock[0],
                "pin_vs_plate": clearance(parts["adapter"], pin, SIDE, key),
                "full_void": same_material(slug, design(prism("void", q, [z, floor]))),
            }
            voids[key] = (q, slug)
    passage = dict(through, shape="round", depth_mm=levels[1] - levels[0])
    slug = clipped(docs["adapter"], passage, levels, "cut")
    through["full_void"] = same_material(slug, design(prism("void", passage, levels)))
    voids["passage"] = (passage, slug)
    return fits, voids


def walls(voids):
    margins = {}
    for name, (p, _) in voids.items():
        x, y = p["center_mm"]
        a, b = half_widths(p)
        margins[name] = {
            "x-": HALF_X + x - a,
            "x+": HALF_X - x - a,
            "y-": HALF_Y + y - b,
            "y+": HALF_Y - y - b,
        }
    edge = min(min(values.values()) for values in margins.values())
    require(edge >= WEB, "Insufficient edge stock")
    pairs = []
    for a, b in itertools.combinations(voids, 2):
        pairs.append(clearance(build(voids[a][1]), voids[b][1], WEB, f"{a} to {b}"))
    return {
        "status": "pass",
        "minimum_required_mm": WEB,
        "perimeter_mm": margins,
        "minimum_perimeter_mm": edge,
        "between_cuts": pairs,
        "minimum_between_cuts_mm": min(p["gap_mm"] for p in pairs),
    }


def assembly_evidence(out, inputs, plate, fixtures):
    scene = {
        "schema": "os-mech/assembly/1",
        "units": "mm",
        "parts": {**inputs, "adapter": plate},
        "instances": [{"id": n, "part": n} for n in [*inputs, "adapter"]],
    }
    save(out / "assembly.json", scene)
    model = Assembly(scene)
    (out / "assembly.step").write_bytes(model.step_bytes())
    imported = read_step(out / "assembly.step")["document"]
    require(len(imported["instances"]) == 3, "Expected exactly three parts")
    bodies = {}
    for item in Assembly(imported).summary()["instances"]:
        require(item["frame"] == Frame().to_dict(), "Unexpected placement")
        name = item["id"]
        bodies[name] = same_material(scene["parts"][name], imported["parts"][item["part"]])
    require(bodies.keys() == scene["parts"].keys(), "Unexpected occurrence names")
    # Add non-geometric plane selectors to a separate audit copy only.
    policy = {"schema": "os-mech/audit/1", "units": "mm", "contacts": [], "mates": []}
    check_parts = {"adapter": plate}
    for name, f in fixtures.items():
        z = f["land_z_mm"]
        check_parts[name] = dict(inputs[name], datums={"seat": plane(f["direction"], z)})
        policy["contacts"].append({"left": name, "right": "adapter", "reason": "bearing land"})
        policy["mates"].append(
            {
                "id": name + "-seat",
                "relation": "seats",
                "left": {"instance": name, "datum": "seat"},
                "right": {"instance": "adapter", "datum": name},
                "stations_mm": [[x, y, z] for x in (-29, 29) for y in (-17, 17)],
                "gap_mm": [-EPS, EPS],
                "tolerance_deg": EPS,
                "trim_mm": EPS,
            }
        )
    report = audit(dict(scene, parts=check_parts), policy)
    save(out / "contact-audit.json", report)
    require(report["status"] == "pass", "See contact-audit.json")
    (pairs,) = [c for c in report["checks"] if c["kind"] == "static_pairs"]
    contacts = {}
    for name in fixtures:
        (pair,) = [c for c in pairs["witnesses"] if {c["left"], c["right"]} == {name, "adapter"}]
        require(close(pair["gap_mm"], 0) and pair["interference_mm3"] == 0, "Bad seating")
        contacts[name] = pair
    return {
        "status": "pass",
        "step_material": bodies,
        "summary": model.summary(),
        "contact_audit": "contact-audit.json",
        "land_pairs": contacts,
    }


def solve(out):
    packets = {n: read_step(ROOT / f"{n}.step") for n in ("near", "far")}
    inputs = {n: p["document"] for n, p in packets.items()}
    parts = {n: build(doc) for n, doc in inputs.items()}
    bounds = {n: part.inspect()["bounds_mm"] for n, part in parts.items()}
    lower, upper = sorted(parts, key=lambda n: bounds[n]["min"][2])
    span = [bounds[lower]["min"][2] - 1, bounds[upper]["max"][2] + 1]
    fixtures = {n: measure(n, parts[n], sign, span) for n, sign in ((lower, 1), (upper, -1))}
    for n, packet in packets.items():
        fixtures[n].update(source=packet["source"], pose=packet["occurrences"][0]["frame"])
        require(fixtures[n]["pose"] == Frame().to_dict(), "Expected world-coordinate geometry")
    levels = [fixtures[n]["land_z_mm"] for n in (lower, upper)]
    axis = fixtures[lower]["bore"]["center_mm"]
    require(math.dist(axis, fixtures[upper]["bore"]["center_mm"]) <= EPS, "Bores off axis")
    radii = [f["bore"]["radius_mm"] for f in fixtures.values()]
    target = max(radii) + OPTICAL
    plate = make_plate(fixtures, axis, target, levels)
    save(out / "design.json", plate)
    original = build(plate)
    (out / "result.step").write_bytes(original.step_bytes())
    delivered = read_step(out / "result.step")
    docs = {**inputs, "adapter": delivered["document"]}
    finished = parts["adapter"] = build(docs["adapter"])
    plate_info = finished.inspect()
    require(
        plate_info["bounds_mm"]
        == {"min": [-HALF_X, -HALF_Y, levels[0]], "max": [HALF_X, HALF_Y, levels[1]]},
        "Wrong envelope",
    )
    step_check = same_material(original, finished)
    through = bore(finished)
    require(
        math.dist(axis, through["center_mm"]) <= EPS
        and close(target, through["radius_mm"])
        and math.dist(levels, through["z_mm"]) <= EPS,
        "Wrong passage",
    )
    # A slightly undersized long gauge makes the positive gap measurable on all three parts.
    gauge_radius = min(radii) - 0.01
    gauge = design(
        prism("gauge", {"shape": "round", "center_mm": axis, "radius_mm": gauge_radius}, span)
    )
    gauge_fit = {n: clearance(part, gauge, 0.00999, n) for n, part in parts.items()}
    fits, voids = pockets(fixtures, parts, docs, levels, span, through)
    stock = walls(voids)
    blank_area = 4 * HALF_X * HALF_Y
    blank_volume = blank_area * (levels[1] - levels[0])
    removed = {k: area(p) * p["depth_mm"] for k, (p, _) in voids.items()}
    expected = blank_volume - sum(removed.values())
    require(close(expected, finished.volume_mm3), "Volume balance failed")
    assembly = assembly_evidence(out, inputs, plate, fixtures)
    for name, f in fixtures.items():
        # The entire plate land is supported because every exclusion on the fixture
        # lies within its larger opening and the base spans the whole plate.
        z = f["land_z_mm"]
        (land,) = [
            face for face in horizontal(plate_info, -f["direction"]) if close(face["point"][2], z)
        ]
        contact_area = (
            blank_area
            - math.pi * target**2
            - sum(area(voids[p["id"]][0]) for p in f["projections"])
        )
        require(close(contact_area, land["area_mm2"]), "Land area mismatch")
        assembly["land_pairs"][name].update(contact_area_mm2=land["area_mm2"], z_mm=z)
    return {
        "case": "fixture-bridge",
        "status": "pass",
        "units": "mm",
        "versions": delivered["versions"],
        "measurement_epsilon_mm": EPS,
        "fixtures": fixtures,
        "individual_clearances": fits,
        "adapter": {
            "status": "pass",
            "bounds_mm": plate_info["bounds_mm"],
            "design_id": original.report()["design_id"],
            "step": delivered["source"],
            "step_comparison": step_check,
            "blank_volume_mm3": blank_volume,
            "removed_mm3": removed,
            "expected_volume_mm3": expected,
            "volume_mm3": finished.volume_mm3,
        },
        "passage": {
            "status": "pass",
            "measured": through,
            "required_radius_mm": target,
            "common_clear_radius_mm": min(radii),
            "gauge_radius_mm": gauge_radius,
            "gauge_z_mm": span,
            "gauge_clearance": gauge_fit,
        },
        "stock": stock,
        "assembly": assembly,
        "limits": "Nominal geometry in the supplied pose. No process, load, tolerance or motion study.",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="A new output directory")
    out = parser.parse_args().out
    started = time.perf_counter()
    out.mkdir(parents=True, exist_ok=False)
    result = solve(out)
    save(out / "evidence.json", result)
    print(
        json.dumps(
            {
                "status": result["status"],
                "volume_mm3": result["adapter"]["volume_mm3"],
                "elapsed_seconds": round(time.perf_counter() - started, 3),
            }
        )
    )


if __name__ == "__main__":
    main()
