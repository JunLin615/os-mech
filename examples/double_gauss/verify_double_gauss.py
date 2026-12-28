"""Check the data with scalar Snell refraction and a coaxial bore, using only Python."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path


def materials(rows, wavelength_nm):
    # Edlen air at 20 C and 101325 Pa, then the two fixture Sellmeier laws.
    l2 = (wavelength_nm / 1000) ** 2
    n = {
        "": 1
        + 1e-8 * (6432.8 + 2949810 / (146 - 1 / l2) + 25540 / (41 - 1 / l2)) / (1 + 5 * 0.0034785)
    }
    for row in rows:
        terms = [float(row[f"b{k}"]) * l2 / (l2 - float(row[f"c{k}"])) for k in range(1, 4)]
        n[row["name"]] = math.sqrt(1 + sum(terms))
    return n


def pupil(faces, n):
    # Height at the physical stop for unit entrance height and unit slope.
    def height(y, u):
        before = n[""]
        for row in faces:
            if row["surface"] == "STO":
                return y
            after = n[row["material"]]
            u = (before * u - (after - before) * y / float(row["radius"])) / after
            y += u * float(row["thickness"])
            before = after
        raise ValueError("Missing iris")

    iris = next(row for row in faces if row["surface"] == "STO")
    scale = height(1, 0)
    return height(0, 1) / scale, float(iris["semi_diameter"]) / abs(scale)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b, strict=True))


def at_z(p, d, z):
    return [x + u * (z - p[2]) / d[2] for x, u in zip(p, d, strict=True)]


def follow(ray, faces, n, z_pupil, radius):
    a = math.radians(ray["field_deg"])
    d = [math.sin(a), 0, math.cos(a)]
    x, y = ray["pupil_uv"]
    p = at_z([radius * x, radius * y, z_pupil], d, -10)
    before, z = n[""], 0
    for row in faces:
        r = float(row["radius"])
        if math.isinf(r):
            p, normal = at_z(p, d, z), [0, 0, -1]
        else:
            offset = [p[0], p[1], p[2] - z - r]
            b = dot(d, offset)
            t = -b - math.copysign(math.sqrt(b * b - dot(offset, offset) + r * r), r)
            if t <= 0:
                raise ValueError("Non-forward intersection")
            p = [p[i] + t * d[i] for i in range(3)]
            normal = [p[0] / r, p[1] / r, (p[2] - z - r) / r]
        if math.hypot(*p[:2]) > float(row["semi_diameter"]):
            if row["surface"] != "STO":
                raise ValueError("Unexpected vignetting before the image")
            return None
        after = n[row["material"]]
        q, c = before / after, -dot(normal, d)
        correction = q * c - math.sqrt(1 - q * q * (1 - c * c))
        d = [q * d[i] + correction * normal[i] for i in range(3)]
        before, z = after, z + float(row["thickness"])
    return p, d


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "checkout", type=Path, help="Path to the matching public OS Optics source checkout."
    )
    args = parser.parse_args()
    data = json.loads(
        Path(__file__).with_name("double_gauss_rays.json").read_text(encoding="utf-8")
    )
    source = data["source"]
    text = (args.checkout / "tests/fixtures/prescriptions/double_gauss_6.csv").read_text(
        encoding="utf-8"
    )
    if hashlib.sha256(text.encode()).hexdigest() != source["fixture_sha256_lf"]:
        raise ValueError("Prescription digest mismatch")
    surface_text, glass_text = text.split("[surfaces]\n")[1].split("[materials]\n")
    faces = list(csv.DictReader(surface_text.splitlines()))[1:-1]
    n = materials(csv.DictReader(glass_text.splitlines()), 550)
    zp, radius = pupil(faces, n)
    if (
        max(
            abs(zp - source["entrance_pupil_z_mm"]),
            abs(radius - source["entrance_pupil_radius_mm"]),
        )
        > 1e-10
    ):
        raise ValueError("Entrance pupil mismatch")

    rays = data["segments"] + data["optical_clips"]
    if len(rays) != data["launched"] or len({r["ray_id"] for r in rays}) != 39:
        raise ValueError("Missing or duplicate ray")
    errors, radial = [], {}
    for ray in rays:
        result = follow(ray, faces, n, zp, radius)
        if result is None:
            if ray not in data["optical_clips"] or ray["surface_id"] != "prescription/STOP-stop":
                raise ValueError(f"Unreported optical clipping of {ray['ray_id']}")
            continue
        p, d = result
        for z, label in ((40, "start_mm"), (68, "end_mm")):
            errors.append(math.dist(at_z(p, d, z), ray[label]))
        # The radial norm of a line is convex, so it attains a maximum at one end of the slab.
        radial[ray["ray_id"]] = max(math.hypot(*at_z(p, d, z)[:2]) for z in (45, 55))

    blocked = sorted(key for key, value in radial.items() if value >= 6)
    if len(errors) != 66 or max(errors) > 1e-8 or max(radial.values()) >= 7:
        raise ValueError("Invalid ray export or obstructed wide bore")
    if blocked != ["minus5_08", "minus5_09", "minus5_10", "plus5_05", "plus5_06", "plus5_12"]:
        raise ValueError(f"Unexpected narrow bore obstruction {blocked}")
    print(f"{len(errors)} endpoints, maximum Euclidean error {max(errors):.3g} mm")
    print(f"Maximum slab radius {max(radial.values()):.9f} mm, blocked at 6 mm {blocked}")


if __name__ == "__main__":
    main()
