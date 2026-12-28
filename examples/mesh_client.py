"""Find the first triangle on a world-space half-line using only the standard library."""

import argparse
import hashlib
import json
import math
from fractions import Fraction
from pathlib import Path


def _unique(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("Duplicate JSON key")
    return obj


def _xyz(values):
    if len(values) != 3 or any(type(x) not in (float, int) or not math.isfinite(x) for x in values):
        raise ValueError("Expected three finite coordinates")
    # Exact predicates on the supplied numbers avoid picking a side of a shared edge
    # through roundoff. This small example scans every triangle for one query.
    return tuple(map(Fraction, values))


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b, strict=True))


def _cross(a, b):
    x, y, z = a
    u, v, w = b
    return y * w - z * v, z * u - x * w, x * v - y * u


def _intersect(origin, direction, a, b, c):
    ab, ac, offset = _sub(b, a), _sub(c, a), _sub(origin, a)
    normal = _cross(ab, ac)
    if not any(normal):
        raise ValueError("Degenerate triangle")
    denominator = _dot(normal, direction)
    height = _dot(normal, offset)
    if denominator:
        t = -height / denominator
        if t >= 0:
            u = _dot(_cross(offset, ac), direction) / denominator
            v = _dot(_cross(ab, offset), direction) / denominator
            weights = (1 - u - v, u, v)
            if min(weights) >= 0:
                return t, weights
    elif height == 0:
        # Clip a coplanar half-line against the triangle's three inward half-planes.
        lo, hi = 0, math.inf
        for p, q in ((a, b), (b, c), (c, a)):
            inward = _cross(normal, _sub(q, p))
            offset = _dot(inward, _sub(origin, p))
            rate = _dot(inward, direction)
            if rate > 0:
                lo = max(lo, -offset / rate)
            elif rate < 0:
                hi = min(hi, -offset / rate)
            elif offset < 0:
                return None
        if lo <= hi:
            return lo, None
    return None


def query(packet, origin, direction):
    """Return a pick only for a unique hit inside a triangle."""
    if (
        packet["schema"] != "os-mech/observation/1"
        or packet["units"] != "mm"
        or packet["coordinates"] != "world"
    ):
        raise ValueError("Expected an OS Mech observation in world millimetres")
    data = {k: v for k, v in packet.items() if k != "observation_id"}
    encoded = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False)
    if packet["observation_id"] != "sha256:" + hashlib.sha256(encoded.encode("ascii")).hexdigest():
        raise ValueError("Observation content has changed")
    result = {"observation_id": packet["observation_id"]}
    origin, direction = _xyz(origin), _xyz(direction)
    if not any(direction):
        raise ValueError("Expected a nonzero direction")
    names = [item["id"] for item in packet["instances"]]
    if packet["subject"] == "part":
        if names != [None]:
            raise ValueError("Expected one standalone part")
    elif (
        packet["subject"] != "assembly"
        or not names
        or len(set(names)) != len(names)
        or any(type(name) is not str or not name.strip() for name in names)
    ):
        raise ValueError("Expected distinct assembly instance IDs")
    hits = []
    for item in packet["instances"]:
        vertices = [_xyz(p) for p in item["vertices_mm"]]
        if not item["triangles"]:
            raise ValueError("Expected triangles for each instance")
        for index, indices in enumerate(item["triangles"]):
            if len(indices) != 3 or any(
                type(i) is not int or not 0 <= i < len(vertices) for i in indices
            ):
                raise ValueError("Invalid triangle indices")
            hit = _intersect(origin, direction, *(vertices[i] for i in indices))
            if hit is None:
                continue
            t, weights = hit
            delta = [t * d for d in direction]
            hits.append(
                {
                    "instance": item["id"],
                    "triangle": index,
                    "weights": list(map(float, weights)) if weights else None,
                    "mesh_point_mm": [float(x + d) for x, d in zip(origin, delta, strict=True)],
                    "distance_mm": math.hypot(*delta),
                }
            )
    if not hits:
        return {**result, "status": "miss"}
    first = min(hit["distance_mm"] for hit in hits)
    nearest = [
        hit for hit in hits if math.isclose(hit["distance_mm"], first, abs_tol=1e-9, rel_tol=1e-12)
    ]
    if any(hit["weights"] is None for hit in nearest):
        reason = "coplanar"
    elif any(min(hit["weights"]) <= 1e-12 for hit in nearest):
        reason = "triangle_boundary"
    elif len(nearest) > 1:
        reason = "overlap"
    else:
        return {**result, "status": "ok", **nearest[0]}
    return {**result, "status": "ambiguous", "reason": reason, "candidates": nearest}


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("mesh", type=Path)
    parser.add_argument("--origin", nargs=3, type=float, required=True)
    parser.add_argument("--direction", nargs=3, type=float, required=True)
    args = parser.parse_args()
    try:
        packet = json.loads(args.mesh.read_text(encoding="utf-8-sig"), object_pairs_hook=_unique)
        answer = query(packet, args.origin, args.direction)
        print(json.dumps(answer, allow_nan=False))
        return {"ok": 0, "miss": 1, "ambiguous": 3}[answer["status"]]
    except (ValueError, TypeError, KeyError, OSError, ArithmeticError, RecursionError) as exc:
        print(json.dumps({"status": "error", "message": str(exc)}))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
