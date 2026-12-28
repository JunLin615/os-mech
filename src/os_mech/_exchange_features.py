"""Measure feature candidates from analytic supports and shared edges."""

import math
from copy import deepcopy
from itertools import combinations, pairwise

from ._references import ANGLE, EPS, Geometry, coaxial, difference, frame, offset
from .frames import Frame, _cross, _dot, _unit
from .references import _inventory


def _neighbors(geometry, wall):
    return set().union(*(geometry.adjacent[i] for i in wall["members"]))


def _slot(geometry, a, b):
    """Require two opposing semicircular walls and both common tangent flanks."""
    axis, radius = a["axis"], a["radius_mm"]
    center = a["start_mm"]
    delta = difference(b["start_mm"], center)
    if (
        abs(radius - b["radius_mm"]) > EPS
        or abs(a["length_mm"] - b["length_mm"]) > EPS
        or math.hypot(*_cross(axis, b["axis"])) > ANGLE
        or abs(_dot(axis, delta)) > EPS
        or math.hypot(*delta) <= EPS
    ):
        return None
    x = _unit(delta)
    if math.dist(a["radial"], [-v for v in x]) > ANGLE or math.dist(b["radial"], x) > ANGLE:
        return None
    shared = _neighbors(geometry, a) & _neighbors(geometry, b)
    normal = _cross(axis, x)
    sides = {}
    for i in sorted(shared):
        face = geometry.faces[i]
        if face["type"] != "plane" or math.hypot(*_cross(normal, face["normal"])) > ANGLE:
            continue
        separation = _dot(face["normal"], difference(center, face["centroid_mm"]))
        if abs(separation - radius) <= EPS:
            sides[_dot(face["normal"], normal) > 0] = i
    if len(sides) != 2:
        return None
    return {
        "frame": Frame(offset(center, delta, 0.5), x, axis).to_dict(),
        "centers_mm": [center, b["start_mm"]],
        "width_mm": 2 * radius,
        "length_mm": math.hypot(*delta) + 2 * radius,
        "depth_mm": a["length_mm"],
        "faces": [*a["members"], *b["members"], *sides.values()],
    }


def _group(items, same):
    groups = []
    for item in items:
        match = next((g for g in groups if same(g[0], item)), None)
        if match is None:
            groups.append([item])
        else:
            match.append(item)
    return groups


def _shoulder(geometry, a, b):
    if abs(a["radius_mm"] - b["radius_mm"]) <= EPS or math.dist(a["end_mm"], b["start_mm"]) > EPS:
        return None
    for index in sorted(_neighbors(geometry, a) & _neighbors(geometry, b)):
        face = geometry.faces[index]
        if (
            face["type"] == "plane"
            and math.hypot(*_cross(face["normal"], a["axis"])) <= ANGLE
            and abs(_dot(a["axis"], difference(face["centroid_mm"], a["end_mm"]))) <= EPS
        ):
            return index
    return None


def _steps(geometry, holes):
    for group in _group(holes, coaxial):
        axis = group[0]["axis"]
        group.sort(key=lambda item: _dot(item["start_mm"], axis))
        series, seats = [group[0]], []
        for a, b in pairwise(group):
            seat = _shoulder(geometry, a, b)
            if seat is None:
                if seats:
                    yield series, seats
                series, seats = [b], []
            else:
                series.append(b)
                seats.append(seat)
        if seats:
            yield series, seats


def _like_bores(a, b):
    return (
        abs(a["radius_mm"] - b["radius_mm"]) <= EPS
        and abs(a["length_mm"] - b["length_mm"]) <= EPS
        and math.hypot(*_cross(a["axis"], b["axis"])) <= ANGLE
        and abs(_dot(a["axis"], difference(a["start_mm"], b["start_mm"]))) <= EPS
    )


def _centers(group, axes):
    # The mean covers a complete bolt circle without a central boss. Existing
    # axes let two rings share a center even if their hole diameters coincide.
    count = len(group)
    yield [math.fsum(item["start_mm"][i] for item in group) / count for i in range(3)]
    origin = group[0]["start_mm"]
    z = group[0]["axis"]
    for axis in axes:
        if math.hypot(*_cross(z, axis["axis"])) <= ANGLE:
            point = axis["start_mm"]
            yield offset(point, z, _dot(z, difference(origin, point)))
    # Isosceles triples recover a small pattern with unrelated holes nearby.
    # Bound this search so a perforated plate does not trigger cubic work.
    if count <= 16:
        for a, b, c in combinations(group, 3):
            p, q, r = a["start_mm"], b["start_mm"], c["start_mm"]
            u, v = difference(q, p), difference(r, p)
            lengths = sorted((math.hypot(*u), math.hypot(*v), math.dist(q, r)))
            if min(y - x for x, y in pairwise(lengths)) > 2 * EPS:
                continue
            n = _cross(u, v)
            denom = 2 * _dot(n, n)
            if denom <= EPS**2 * lengths[-1] ** 2:
                continue
            yield offset(
                offset(p, _cross(v, n), _dot(u, u) / denom), _cross(n, u), _dot(v, v) / denom
            )


def _rings(holes, axes):
    for group in _group(holes, _like_bores):
        if len(group) < 3:
            continue
        seen, centers = set(), []
        axis = group[0]["axis"]
        for center in _centers(group, axes):
            if any(math.dist(center, other) <= EPS for other in centers):
                continue
            centers.append(center)
            pose = Frame.from_dict(frame(center, axis))
            polar = []
            for i, hole in enumerate(group):
                delta = difference(hole["start_mm"], center)
                radius = math.hypot(*delta)
                if radius > EPS:
                    polar.append((radius, math.atan2(_dot(delta, pose.y), _dot(delta, pose.x)), i))
            ring = []
            for entry in [*sorted(polar), None]:
                if ring and (entry is None or entry[0] - ring[0][0] > 2 * EPS):
                    if len(ring) >= 3:
                        ordered = sorted(ring, key=lambda item: item[1])
                        signature = frozenset(i for _, _, i in ordered)
                        radius = math.fsum(r for r, _, _ in ordered) / len(ordered)
                        pitch = math.tau / len(ordered)
                        angles = [angle for _, angle, _ in ordered]
                        residual = max(
                            abs(b - a - pitch) for a, b in pairwise([*angles, angles[0] + math.tau])
                        )
                        if signature not in seen and residual <= ANGLE + 2 * EPS / radius:
                            seen.add(signature)
                            yield {
                                "frame": pose.to_dict(),
                                "hole_count": len(ordered),
                                "bolt_circle_diameter_mm": 2 * radius,
                                "hole_diameter_mm": 2 * group[0]["radius_mm"],
                                "pitch_deg": math.degrees(pitch),
                                "max_pitch_error_deg": math.degrees(residual),
                                "max_radial_error_mm": max(abs(r - radius) for r, _, _ in ordered),
                                "members": [group[i]["id"] for _, _, i in ordered],
                            }
                    ring = []
                if entry is not None:
                    ring.append(entry)


def recognize(part):
    geometry = Geometry(part._shape)
    refs = _inventory(part, None, geometry)
    features, frames, datums, seats, counts = [], {}, {}, {}, {}

    def emit(kind, values, faces=()):
        counts[kind] = counts.get(kind, 0) + 1
        name = f"{kind}-{counts[kind]}"
        feature = {"id": name, "kind": kind, **values}
        if faces:
            feature["face_references"] = [refs["face"][i] for i in faces]
        features.append(feature)
        frames[name] = values["frame"]
        return name

    for i, face in enumerate(geometry.faces):
        if face["type"] == "plane":
            seat = emit(
                "planar_seat",
                {
                    "frame": face["frame"],
                    "area_mm2": face["area_mm2"],
                    "witness_mm": face["witness_mm"],
                    "reference": refs["face"][i],
                },
            )
            seats[i] = seat
            datums[seat] = {"type": "plane", "normal": face["normal"], "point": face["centroid_mm"]}

    holes = []
    for wall in geometry.walls:
        axis = next(r for r in refs["axis"] if coaxial(wall, r["signature"]))
        values = {
            "frame": wall["frame"],
            "diameter_mm": 2 * wall["radius_mm"],
            "length_mm": wall["length_mm"],
            "axis_reference": axis,
        }
        if "hole" in wall:
            sig = geometry.holes[wall["hole"]]
            values.update(
                reference=refs["hole"][wall["hole"]],
                depth_mm=wall["length_mm"],
                access=sig["access"],
                start_open=sig["start_open"],
                end_open=sig["end_open"],
            )
            name = emit("hole", values, wall["members"])
            holes.append({**wall, "id": name})
        elif wall["side"] == "outer":
            name = emit("shaft", values, wall["members"])
        else:
            continue
        datums[name] = {
            "type": "cylinder",
            "side": wall["side"],
            "point": wall["start_mm"],
            "axis": wall["axis"],
            "radius": wall["radius_mm"],
        }

    for a, b in combinations(sorted(geometry.caps, key=lambda w: w["start_mm"]), 2):
        slot = _slot(geometry, a, b)
        if slot:
            faces = slot.pop("faces")
            emit("slot", slot, faces)
    for series, shoulders in _steps(geometry, holes):
        emit(
            "stepped_bore",
            {
                "frame": series[0]["frame"],
                "depth_mm": math.fsum(item["length_mm"] for item in series),
                "members": [item["id"] for item in series],
                "shoulders": [seats[i] for i in shoulders],
                "diameters_mm": [2 * item["radius_mm"] for item in series],
            },
        )
    for ring in _rings(holes, geometry.axes):
        emit("flange_pattern", ring)

    return {
        "schema": "os-mech/recognition/1",
        "units": "mm",
        "design_id": part.design_id,
        "features": features,
        "frames": deepcopy(frames),
        "datums": deepcopy(datums),
    }
