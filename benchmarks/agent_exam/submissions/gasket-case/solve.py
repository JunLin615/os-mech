"""Build and check a rigid enclosure and two states of its rectangular gasket."""

import argparse
import json
import math
from dataclasses import dataclass
from hashlib import sha256
from itertools import product
from pathlib import Path

from os_mech import Assembly, Frame, audit, build, loads
from os_mech.exchange import compare_cad, import_cad, recognize
from os_mech.sections import material_intervals, section


@dataclass(frozen=True)
class Dimensions:
    footprint: tuple = (92, 66)
    height: float = 24
    lid: float = 3
    cavity: tuple = (66, 40)
    floor: float = 3
    groove_outer: tuple = (78, 52)
    groove_inner: tuple = (70, 44)
    depth: float = 1.6
    free_outer: tuple = (77, 51)
    free_inner: tuple = (71, 45)
    thickness: float = 2
    drill_xy: tuple = (42, 29)
    diameter: float = 3.4

    @property
    def holes(self):
        x, y = self.drill_xy
        return list(product((-x, x), (-y, y)))


def ring_area(outer, inner):
    return math.prod(outer) - math.prod(inner)


def midline(outer, inner):
    return tuple((a + b) / 2 for a, b in zip(outer, inner, strict=False))


def installed_profile(d):
    # A rectangular ring of uniform width w has area 2*(mx + my)*w.
    mid = midline(d.free_outer, d.free_inner)
    volume = ring_area(d.free_outer, d.free_inner) * d.thickness
    width = volume / (2 * sum(mid) * d.depth)
    return tuple(x + width for x in mid), tuple(x - width for x in mid)


def box(name, xy, z, height):
    x, y = xy
    return dict(id=name, op="box", origin=[-x / 2, -y / 2, z], size=[x, y, height])


def ring(name, outer, inner, z, height):
    """Pass the core cutter through both ends of the stock."""
    skin, core = name + "_blank", name + "_core"
    return [
        box(skin, outer, z, height),
        box(core, inner, z - 1, height + 2),
        dict(id=name, op="cut", left=skin, right=core),
    ]


def solid(features):
    return dict(schema="os-mech/design/1", units="mm", result=features[-1]["id"], features=features)


def drill(d, name, stock, z, height):
    tools = [
        dict(
            id=f"drill_{i}",
            op="cylinder",
            radius=d.diameter / 2,
            origin=[x, y, z - 1],
            height=height + 2,
        )
        for i, (x, y) in enumerate(d.holes, 1)
    ]
    return solid(
        stock
        + tools
        + [
            dict(
                id=name,
                op="combine",
                source=stock[-1]["id"],
                mode="cut",
                tools=[tool["id"] for tool in tools],
            )
        ]
    )


def designs(d):
    seat = d.height - d.depth
    base = [
        box("stock", d.footprint, 0, d.height),
        box("pocket", d.cavity, d.floor, d.height - d.floor + 1),
        dict(id="cup", op="cut", left="stock", right="pocket"),
    ]
    base.extend(ring("groove", d.groove_outer, d.groove_inner, seat, d.depth + 1))
    base.append(dict(id="grooved", op="cut", left="cup", right="groove"))
    parts = {
        "base": drill(d, "base", base, 0, d.height),
        "lid": drill(d, "lid", [box("plate", d.footprint, d.height, d.lid)], d.height, d.lid),
        "gasket_installed": solid(ring("installed", *installed_profile(d), seat, d.depth)),
    }
    closed = dict(
        schema="os-mech/assembly/1",
        units="mm",
        parts=parts,
        instances=[dict(id=name, part=name) for name in parts],
    )
    return closed, solid(ring("free", d.free_outer, d.free_inner, 0, d.thickness))


def close(a, b):
    return math.isclose(a, b, abs_tol=1e-7, rel_tol=1e-10)


def same(a, b):
    return len(a) == len(b) and all(close(x, y) for x, y in zip(a, b, strict=False))


def rectangle(loop):
    """Recover a closed, axis-aligned, four-sided rectangle from kernel curves."""
    edges = loop["curves"]
    if len(edges) != 4 or any(edge["type"] != "line" for edge in edges):
        raise ValueError("Expected four straight edges")
    corners = [edge["start_mm"] for edge in edges]
    for i, edge in enumerate(edges):
        a, b = edge["start_mm"], edge["end_mm"]
        if not same(b, corners[(i + 1) % 4]) or close(a[0], b[0]) == close(a[1], b[1]):
            raise ValueError("Open or non-axial rectangle")
    half = [max(map(abs, axis)) for axis in zip(*corners, strict=False)]
    if not all(
        any(same(c, vertex) for c in corners) for vertex in product(*[(-x, x) for x in half])
    ):
        raise ValueError("Missing centered rectangle corner")
    return tuple(2 * x for x in half)


def profile(cut):
    if cut["status"] != "ok":
        raise ValueError(f"Section measurement failed: {cut['status']}")
    loops = {"outer": [], "hole": []}
    for region in cut["regions"]:
        for loop in region["loops"]:
            if loop["role"] == "hole" and all(c["type"] == "circle" for c in loop["curves"]):
                continue  # Through holes are verified separately over their full lengths.
            loops[loop["role"]].append(rectangle(loop))
    return sorted(loops["outer"], reverse=True), sorted(loops["hole"], reverse=True)


def bores(part):
    rows = []
    for feature in recognize(part)["features"]:
        if feature["kind"] == "hole":
            axis = feature["axis_reference"]["signature"]
            rows.append(
                dict(
                    start_mm=axis["start_mm"],
                    end_mm=axis["end_mm"],
                    diameter_mm=feature["diameter_mm"],
                    access=feature["access"],
                )
            )
    return sorted(rows, key=lambda row: tuple(round(x, 7) for x in row["start_mm"]))


def offsets(outer, inner):
    return [(a - b) / 2 for a, b in zip(outer, inner, strict=False)]


def verify(d, scene, free, step, out):
    checks = {}

    def check(name, verdict, **data):
        checks[name] = dict(status="pass" if verdict else "fail", **data)

    parts = dict(scene.parts, gasket_free=free)
    base, lid, gasket = (parts[k] for k in ("base", "lid", "gasket_installed"))
    bodies = {}
    for name, part in parts.items():
        info = part.inspect()
        bodies[name] = {k: info[k] for k in ("design_id", "bounds_mm", "volume_mm3")}
    cuts = {
        "grooved_base": section(base, Frame(origin=(0, 0, d.height - d.depth / 2))),
        "free": section(free, Frame(origin=(0, 0, d.thickness / 2))),
        "installed": section(gasket, Frame(origin=(0, 0, d.height - d.depth / 2))),
    }
    save(out / "sections.json", cuts)
    (footprint, groove_in), (groove_out, cavity) = profile(cuts["grooved_base"])
    (free_out,), (free_in,) = profile(cuts["free"])
    (outer,), (inner,) = profile(cuts["installed"])

    def span(part, xy):
        ray = material_intervals(part, [*xy, -1], [*xy, d.height + d.lid + 1])
        if ray["status"] != "ok" or len(ray["intervals"]) != 1:
            raise ValueError(f"Expected one material interval at {xy}")
        s = ray["intervals"][0]
        return [s["entry_mm"][2], s["exit_mm"][2]]

    mid = midline(outer, inner)
    witness = (mid[0] / 2, 0)
    floor = span(base, (0, 0))
    bottom = span(base, witness)
    land = span(base, ((cavity[0] + groove_in[0]) / 4, 0))
    plate = span(lid, (0, 0))
    installed_z, free_z = span(gasket, witness), span(free, witness)
    depth = land[1] - bottom[1]
    height = installed_z[1] - installed_z[0]
    thickness = free_z[1] - free_z[0]
    lid_bounds = bodies["lid"]["bounds_mm"]
    check(
        "housing",
        same(footprint, d.footprint)
        and same(cavity, d.cavity)
        and same(floor, [0, d.floor])
        and same(land, [0, d.height])
        and same(plate, [d.height, d.height + d.lid])
        and same(lid_bounds["max"][:2], [x / 2 for x in footprint])
        and same(lid_bounds["min"][:2], [-x / 2 for x in footprint]),
        plan_mm=footprint,
        cavity_mm=cavity,
        cavity_floor_thickness_mm=floor[1] - floor[0],
        land_z_mm=land,
        lid_z_mm=plate,
    )
    land_width, rim = offsets(groove_in, cavity), offsets(footprint, groove_out)
    check(
        "continuous_groove_and_lands",
        same(groove_out, d.groove_outer)
        and same(groove_in, d.groove_inner)
        and close(depth, d.depth)
        and min(land_width) >= 1.8
        and len(cuts["grooved_base"]["regions"]) == 2,
        outer_mm=groove_out,
        inner_mm=groove_in,
        depth_mm=depth,
        floor_z_mm=bottom[1],
        groove_width_xy_mm=offsets(groove_out, groove_in),
        inner_land_xy_mm=land_width,
        outer_land_before_drilling_xy_mm=rim,
    )

    for state, outside, inside, z in [
        ("free", free_out, free_in, free_z),
        ("installed", outer, inner, installed_z),
    ]:
        cut = cuts[state]
        check(
            state + "_continuous_loop",
            len(cut["regions"]) == 1
            and len(cut["regions"][0]["loops"]) == 2
            and close(cut["area_mm2"], ring_area(outside, inside))
            and same(midline(outside, inside), midline(d.free_outer, d.free_inner))
            and same(outside, d.free_outer if state == "free" else installed_profile(d)[0])
            and same(inside, d.free_inner if state == "free" else installed_profile(d)[1]),
            outer_mm=outside,
            inner_mm=inside,
            midline_mm=midline(outside, inside),
            width_xy_mm=offsets(outside, inside),
            z_mm=z,
            area_mm2=cut["area_mm2"],
            regions=len(cut["regions"]),
            loops=len(cut["regions"][0]["loops"]),
        )

    groove_volume = ring_area(groove_out, groove_in) * depth
    squeeze, fill = 1 - height / thickness, gasket.volume_mm3 / groove_volume
    check(
        "volume_and_squeeze",
        close(thickness, d.thickness)
        and close(height, depth)
        and close(free.volume_mm3, gasket.volume_mm3)
        and 0 < fill < 1
        and 0 < squeeze < 1,
        squeeze_fraction=squeeze,
        groove_fill_fraction=fill,
        groove_volume_mm3=groove_volume,
        free_volume_mm3=free.volume_mm3,
        installed_volume_mm3=gasket.volume_mm3,
    )
    gaps = {"outside_xy_mm": offsets(groove_out, outer), "inside_xy_mm": offsets(inner, groove_in)}
    minimum = min(min(values) for values in gaps.values())
    check("side_gaps", minimum >= 0.10, minimum_mm=minimum, **gaps)

    holes = {"base": bores(base), "lid": bores(lid)}
    aligned = True
    for name, z in [("base", land), ("lid", plate)]:
        aligned &= len(holes[name]) == len(d.holes) and all(
            row["access"] == "through"
            and close(row["diameter_mm"], d.diameter)
            and same(row["start_mm"], [*xy, z[0]])
            and same(row["end_mm"], [*xy, z[1]])
            for row, xy in zip(holes[name], d.holes, strict=False)
        )
    check("through_hole_alignment", aligned, holes=holes)
    groove_webs, edge_webs = [], []
    for row in holes["base"]:
        point = [abs(n) for n in row["start_mm"][:2]]
        radius = row["diameter_mm"] / 2
        corner = [max(n - side / 2, 0) for n, side in zip(point, groove_out, strict=False)]
        groove_webs.append(math.hypot(*corner) - radius)
        edge_webs.append(
            min(side / 2 - n for n, side in zip(point, footprint, strict=False)) - radius
        )
    check(
        "fastener_webs",
        min(groove_webs + edge_webs) >= 2,
        minimum_groove_to_hole_mm=min(groove_webs),
        minimum_edge_to_hole_mm=min(edge_webs),
    )

    policy = dict(
        schema="os-mech/audit/1",
        units="mm",
        required=["static_pairs"],
        contacts=[
            dict(left="base", right="lid", reason="Hard stop across the two top lands"),
            dict(left="base", right="gasket_installed", reason="Gasket seated on groove floor"),
            dict(left="gasket_installed", right="lid", reason="Gasket top at closure"),
        ],
    )
    report = audit(scene, policy)
    save(out / "audit.json", report)
    (pairs,) = [c for c in report["checks"] if c["kind"] == "static_pairs"]
    check(
        "contacts_and_interference",
        report["status"] == "pass"
        and pairs["complete"]
        and len(pairs["witnesses"]) == 3
        and close(plate[0], land[1])
        and same(installed_z, [bottom[1], plate[0]])
        and all(w["interference_mm3"] == 0 and close(w["gap_mm"], 0) for w in pairs["witnesses"]),
        pairs=pairs["witnesses"],
        policy=policy,
    )

    packet = import_cad(step, format="step", units="mm")
    comparison = compare_cad(scene, packet)
    occurrences = [row["id"] for row in packet["occurrences"]]
    check(
        "closed_step_round_trip",
        comparison["status"] == "unchanged"
        and sorted(occurrences) == sorted(scene.parts)
        and len(occurrences) == 3,
        occurrences=occurrences,
        comparison=comparison["status"],
        source=packet["source"],
    )
    return dict(
        status="pass" if all(c["status"] == "pass" for c in checks.values()) else "fail",
        units="mm",
        versions=report["versions"],
        bodies=bodies,
        checks=checks,
        scope="Nominal geometry, prescribed rectangular volume model and static closure only. "
        "No leak, load, tolerance, manufacturing or service-life assessment.",
    )


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="New output directory")
    out = parser.parse_args().out
    brief = Path(__file__).with_name("brief.json").read_bytes()
    out.mkdir(parents=True, exist_ok=False)
    d = Dimensions()
    closed, free = designs(d)
    save(out / "design.json", closed)
    save(out / "gasket_free.json", free)
    scene = Assembly(loads((out / "design.json").read_text(encoding="utf-8")))
    reference = build(loads((out / "gasket_free.json").read_text(encoding="utf-8")))
    (out / "result.step").write_bytes(scene.step_bytes())
    (out / "gasket_free.step").write_bytes(reference.step_bytes())
    evidence = verify(d, scene, reference, (out / "result.step").read_bytes(), out)
    evidence["brief_sha256"] = sha256(brief).hexdigest()
    save(out / "evidence.json", evidence)
    print(json.dumps({k: v["status"] for k, v in evidence["checks"].items()}))
    return 0 if evidence["status"] == "pass" else 1


if __name__ == "__main__":
    raise SystemExit(main())
