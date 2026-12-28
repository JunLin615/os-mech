"""Check finite Double-Gauss rays against a baffle, then check the exported STEP again."""

import argparse
import hashlib
import json
import math
from pathlib import Path

from os_mech import KernelError, ModelError, build, import_cad, loads, material_intervals

RAYS = Path(__file__).with_name("double_gauss_rays.json")
RAYS_SHA256 = "30f907056e8111911ae72ff47f04929bf45b174cda1576cab9ecd46ad3160b84"
FRONT, BACK, OUTER = 45, 55, 8
GUARD = 1e-6  # mm, conservative comparison guard
BLOCKED = {"minus5_08", "minus5_09", "minus5_10", "plus5_05", "plus5_06", "plus5_12"}


def fixture(path=RAYS):
    # This example is specific to one published sample set. A missing ray must never pass.
    text = path.read_text(encoding="utf-8")
    if hashlib.sha256(text.encode()).hexdigest() != RAYS_SHA256:
        raise ModelError("fixture_mismatch", path.name, "Expected the complete reference ray set")
    return loads(text)


def design(radius):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "parameters": {"bore_radius": radius},
        "features": [
            {
                "id": "baffle",
                "op": "revolve",
                "profile": [
                    ["$bore_radius", FRONT],
                    [OUTER, FRONT],
                    [OUTER, BACK],
                    ["$bore_radius", BACK],
                ],
            }
        ],
        "result": "baffle",
    }


def radial_witness(ray):
    """The convex transverse norm attains its maximum at a slab endpoint."""
    a, b = ray["start_mm"], ray["end_mm"]
    if not a[2] < FRONT < BACK < b[2]:
        raise ModelError("short_ray", ray["ray_id"], "Ray must span the complete baffle")

    def point(z):
        t = (z - a[2]) / (b[2] - a[2])
        return [a[i] + t * (b[i] - a[i]) for i in range(2)] + [z]

    return max((point(FRONT), point(BACK)), key=lambda p: math.hypot(*p[:2]))


def size_bore(max_radius, margin):
    if not math.isfinite(margin) or margin < 0:
        raise ModelError("invalid_margin", "margin", "Expected a finite nonnegative margin")
    # Enumerate exact grid indices. The previous tick proves minimality by monotonicity.
    for tick in range(601, OUTER * 100):
        radius = tick / 100
        if radius - max_radius >= margin:
            previous = (tick - 1) / 100
            return {
                "required_radial_margin_mm": margin,
                "radius_increment_mm": 0.01,
                "bore_radius_mm": radius,
                "previous_radius_mm": previous,
                "previous_radial_margin_mm": previous - max_radius,
            }
    raise ModelError("no_room", "margin", "No grid radius meets the margin with a positive wall")


def measure(part, radius):
    info = part.inspect()
    bounds = info["bounds_mm"]
    walls = [f for f in info["faces"] if f["type"] == "cylinder"]
    radii = {f["side"]: f["radius"] for f in walls}
    volume = math.pi * (OUTER**2 - radius**2) * (BACK - FRONT)
    if (
        len(walls) != 2
        or set(radii) != {"inner", "outer"}
        or any(math.hypot(*wall["point"][:2]) > GUARD for wall in walls)
        or any(math.hypot(*wall["axis"][:2]) > 1e-10 for wall in walls)
        or abs(radii["inner"] - radius) > GUARD
        or abs(radii["outer"] - OUTER) > GUARD
        or math.dist(bounds["min"], [-OUTER, -OUTER, FRONT]) > GUARD
        or math.dist(bounds["max"], [OUTER, OUTER, BACK]) > GUARD
        or not math.isclose(part.volume_mm3, volume, abs_tol=1e-8)
    ):
        raise KernelError("unexpected_solid", "Measured baffle disagrees with the design")
    return {
        "design_id": part.design_id,
        "versions": info["versions"],
        "volume_mm3": part.volume_mm3,
        "bounds_mm": bounds,
        "radii_mm": radii,
    }


def probe(part, ray):
    record = material_intervals(part, ray["start_mm"], ray["end_mm"])
    if record["status"] == "unknown":
        return {"decision": "unknown", "reason": record["reason"], "in_material_mm": None}
    spans = record["intervals"]
    return {
        "decision": "blocked" if spans else "clear",
        "in_material_mm": math.fsum(x["thickness_mm"] for x in spans),
        "intervals": spans,
    }


def compare_probes(native, step, maximum, margin):
    if "unknown" in (native["decision"], step["decision"]):
        return "unknown", "inconclusive_probe"
    if maximum >= OUTER - GUARD:
        # An empty probe outside the entire cylinder is not evidence of passage through the bore.
        return "unknown", "outside_bore_check"
    if abs(margin) <= GUARD:
        return "unknown", "near_contact"
    expected = "blocked" if margin < 0 else "clear"
    if native["decision"] != expected or step["decision"] != expected:
        return "unknown", "radial_disagreement"
    if len(native["intervals"]) != len(step["intervals"]):
        return "unknown", "interval_count_changed"
    for a, b in zip(native["intervals"], step["intervals"], strict=True):
        if (
            abs(a["thickness_mm"] - b["thickness_mm"]) > GUARD
            or math.dist(a["entry_mm"], b["entry_mm"]) > GUARD
            or math.dist(a["exit_mm"], b["exit_mm"]) > GUARD
        ):
            return "unknown", "interval_changed"
    return expected, "confirmed"


def check_ray(native, imported, radius, ray):
    point = radial_witness(ray)
    maximum = math.hypot(*point[:2])
    margin = radius - maximum
    first, second = probe(native, ray), probe(imported, ray)
    decision, reason = compare_probes(first, second, maximum, margin)
    return {
        "ray_id": ray["ray_id"],
        "field_deg": ray["field_deg"],
        "decision": decision,
        "reason": reason,
        "maximum_radius_point_mm": point,
        "radial_margin_mm": margin,
        "native": first,
        "step": second,
    }


def write_json(path, data):
    with path.open("x", encoding="utf-8", newline="\n") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write("\n")


def candidate(out, name, radius, rays):
    document = design(radius)
    write_json(out / f"{name}.design.json", document)
    part = build(document)
    path = out / f"{name}.step"
    with path.open("xb") as stream:
        stream.write(part.step_bytes())
    imported = build(import_cad(path.read_bytes(), format="step", units="mm")["document"])
    native, step = measure(part, radius), measure(imported, radius)
    rows = [check_ray(part, imported, radius, ray) for ray in rays]
    counts = {
        key: sum(row["decision"] == key for row in rows) for key in ("clear", "blocked", "unknown")
    }
    status = "unknown" if counts["unknown"] else "fail" if counts["blocked"] else "pass"
    return {
        "status": status,
        "bore_radius_mm": radius,
        "minimum_radial_margin_mm": min(row["radial_margin_mm"] for row in rows),
        "counts": counts,
        "native": native,
        "step": step,
        "rays": rows,
    }


def run(out, margin=0.25):
    data = fixture()
    rays = data["segments"]
    maximum = max(math.hypot(*radial_witness(ray)[:2]) for ray in rays)
    sizing = size_bore(maximum, margin)
    out.mkdir(parents=True, exist_ok=False)
    candidates = {
        name: candidate(out, name, radius, rays)
        for name, radius in {"clear": 7, "blocked": 6, "sized": sizing["bore_radius_mm"]}.items()
    }
    observed = {r["ray_id"] for r in candidates["blocked"]["rays"] if r["decision"] == "blocked"}
    verified = (
        candidates["clear"]["status"] == "pass"
        and observed == BLOCKED
        and candidates["sized"]["status"] == "pass"
        and sizing["previous_radial_margin_mm"] < margin
        and candidates["sized"]["minimum_radial_margin_mm"] >= margin
    )
    status = "pass" if verified else "fail"
    if any(case["status"] == "unknown" for case in candidates.values()):
        status = "unknown"
    report = {
        "schema": "example/double-gauss-baffle/1",
        "status": status,
        "units": "mm",
        "frame": data["frame"],
        "source": data["source"],
        "ray_set_sha256_lf": RAYS_SHA256,
        "launched": data["launched"],
        "optical_clips": [r["ray_id"] for r in data["optical_clips"]],
        "segments_checked_per_solid": len(rays),
        "slab_z_mm": [FRONT, BACK],
        "outer_radius_mm": OUTER,
        "comparison_guard_mm": GUARD,
        "maximum_sample_radius_mm": maximum,
        "sizing": sizing,
        "candidates": candidates,
    }
    write_json(out / "report.json", report)
    # STEP headers include export time. Keep their byte digests separate from the measurements.
    names = [f"{name}.{ext}" for name in candidates for ext in ("step", "design.json")]
    checksums = {
        name: hashlib.sha256((out / name).read_bytes()).hexdigest()
        for name in [*names, "report.json"]
    }
    write_json(out / "sha256.json", checksums)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--out", required=True, type=Path, help="New output directory")
    parser.add_argument("--margin-mm", type=float, default=0.25, help="Radial reserve for sizing")
    args = parser.parse_args(argv)
    try:
        result = run(args.out, args.margin_mm)
        summary = {
            "status": result["status"],
            "report": str(args.out / "report.json"),
            "candidates": {
                name: {k: row[k] for k in ("status", "bore_radius_mm", "counts")}
                for name, row in result["candidates"].items()
            },
        }
    except (OSError, ModelError, KernelError, ImportError) as exc:
        status = "unknown" if isinstance(exc, (KernelError, ImportError)) else "error"
        summary = {
            "status": status,
            "error": getattr(exc, "code", type(exc).__name__),
            "message": str(exc),
        }
    print(json.dumps(summary, allow_nan=False))
    return {"pass": 0, "fail": 1, "error": 2, "unknown": 3}[summary["status"]]


if __name__ == "__main__":
    raise SystemExit(main())
