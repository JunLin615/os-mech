"""Optional endpoint evidence for a straight approach to named planar faces."""

from __future__ import annotations

import math
from copy import copy

from . import engine, model
from .frames import _triple
from .mates import _bind, check_mate, land_names, seat_endpoint
from .planning import _corners

# For nominal contact and face measurements only. Never widen the solid support.
_WITNESS_MM = 1e-10
_NORMAL_ROUNDOFF = 2 * math.ulp(1.0)


def resolve_seats(obj, inventory):
    if "seats" not in obj:
        return {}
    seen, pairs = set(), {}
    for i, item in enumerate(model._array(obj["seats"], "seats")):
        path = f"seats[{i}]"
        raw = model._object(item, path)
        model._fields(raw, path, ("id", "moving", "fixed", "stations_mm"))
        name = model._new_id(raw, path, seen)
        seen.add(name)
        seat = {"id": name}
        location = path + ".stations_mm"
        stations = [
            list(_triple(p, f"{location}[{j}]"))
            for j, p in enumerate(model._array(raw["stations_mm"], location))
        ]
        for role in ("moving", "fixed"):
            location = path + "." + role
            end = seat_endpoint(raw[role], location, len(stations))
            if end["instance"] not in inventory[role]:
                raise model.ModelError("invalid_pair", location, f"Expected a {role} instance")
            seat[role] = end
        pair = seat["moving"]["instance"], seat["fixed"]["instance"]
        if pair in pairs:
            raise model.ModelError("duplicate_pair", path, "Supply all stations in one seat")
        seat["stations_mm"] = stations
        pairs[pair] = seat
    return pairs


def _terminal_only(result, removal):
    """Inspect the full partition, before any diagnostics are abbreviated."""
    samples = result["samples"][1:] if removal else result["samples"][:-1]
    pending = [i for i in result["intervals"] if i["status"] != "bounded"]
    return (
        result["status"] == "unknown"
        and result["reason"] == "unresolved_contact"
        and all(s["status"] == "pass" for s in samples)
        and len(pending) == 1
        and pending[0]["reason"] == "unresolved_contact"
        and (pending[0]["t0"] == 0 if removal else pending[0]["t1"] == 1)
    )


def _interior(binding, stations):
    """The trim distances in a seats mate also admit edge-only contact."""
    from ._swept_faces import interior

    _, _, face, inverse = binding
    return interior(face, inverse, stations)


def _select_trims(stage, seat, evidence):
    """Narrow an ambiguous plane only for this seat, never for a later pair."""
    from ._swept_faces import interior

    queries = {}
    for role in ("moving", "fixed"):
        end = seat[role]
        status, _ = _bind(stage.scene, stage.frames, end, role, stage.queries)
        name, datum = end["instance"], end["datum"]
        key = stage.scene._nodes[name]["part"]
        original = stage.queries[key]
        local = queries.setdefault(key, copy(original))
        if status != "ambiguous" or "interior_point_mm" in original._datums[datum]:
            continue
        _, candidates = original._binding(datum)
        inverse = stage.frames[name].inverse()
        matches = [
            face
            for face in candidates
            if face.support["type"] == "plane" and all(interior(face, inverse, seat["stations_mm"]))
        ]
        evidence.setdefault("trim_selection", {})[role] = {
            "candidate_count": len(candidates),
            "interior_matches": len(matches),
        }
        if len(matches) == 1:
            local._matches = {**local._matches, datum: matches}
    return queries


def _world_box(face, frame):
    from ._surfaces import bounds

    corners = [frame.point(p) for p in _corners(bounds(face.native))]
    return [(min(values), max(values)) for values in zip(*corners, strict=True)]


def _support_faces(stage, end, bindings, row, axis, direction, plane):
    """Cover all possible axial extremes, including faces outside the seat."""
    from ._swept_faces import advances

    name = end["instance"]
    frame = stage.frames[name]
    key = stage.scene._nodes[name]["part"]
    query = stage.queries[key]
    selected = {}
    for label, bound in bindings.items():
        land = row["lands"][label] if "lands" in row else row
        anchor = frame.point(query._datums[label]["point"])
        land["datum_coordinate_mm"] = anchor[axis]
        land["normal_residual"] = math.dist(bound[1], direction)
        if land["normal_residual"] > _NORMAL_ROUNDOFF:
            return None, "not_outward_normal"
        if land["datum_coordinate_mm"] != plane:
            return None, "datum_off_plane"
        selected[bound[2]] = (bound, anchor, land)

    faces = []
    for index, face in enumerate(query._catalog._faces):
        surface = face.support.copy()
        for field in ("normal", "axis"):
            if field in surface:
                surface[field] = frame.direction(surface[field])
        if not advances(surface, direction):
            continue
        box = _world_box(face, frame)
        extent = box[axis][1 if direction[axis] > 0 else 0]
        if face in selected:
            bound, anchor, land = selected[face]
            # Bound the distance of the entire trimmed plane from the common
            # nominal plane. Do not absorb any axial offset of parallel planes.
            p, normal = bound[:2]
            scale = max(1.0, *map(abs, p), *(abs(c) for span in box for c in span))
            deviation = abs(p[axis] - plane) + math.fsum(
                abs(normal[i] / normal[axis]) * max(abs(x - p[i]) for x in span)
                for i, span in enumerate(box)
                if i != axis
            )
            tilted = any(normal[k] for k in range(3) if k != axis)
            limit = min(_WITNESS_MM, 4 * math.ulp(scale)) if tilted else 0.0
            anchor_error = abs(
                math.fsum((q - c) * n for q, c, n in zip(p, anchor, normal, strict=True))
            )
            anchor_limit = min(limit, 2 * math.ulp(max(1.0, abs(plane))))
            land.update(
                face=index,
                plane_deviation_bound_mm=deviation,
                roundoff_limit_mm=limit,
                anchor_residual_mm=anchor_error,
                anchor_limit_mm=anchor_limit,
            )
            if deviation > limit or anchor_error > anchor_limit:
                return None, "support_not_established"
            extent = plane
        elif surface.get("normal") == tuple(direction):
            # A trim's edge boxes may protrude by an ulp beyond its own plane.
            extent = frame.point(surface["point"])[axis]
        faces.append((index, extent, box))
    row["facing_count"] = len(faces)
    if any("face" not in land for _, _, land in selected.values()):
        return None, "support_not_established"
    if "lands" in row:
        row["plane_deviation_bound_mm"] = max(
            land["plane_deviation_bound_mm"] for land in row["lands"].values()
        )
    return faces, None


def _local_support(stage, seat, bindings, support, axis, normal):
    """Prove axial order or a strictly positive lateral gap for every face pair."""
    plane = seat["stations_mm"][0][axis]
    if any(p[axis] != plane for p in seat["stations_mm"]):
        return "fail", "station_off_plane"
    support.update(method="opposed_faces", plane_coordinate_mm=plane, normal_limit=_NORMAL_ROUNDOFF)
    faces = {}
    for role, side in (("fixed", 1), ("moving", -1)):
        direction = [side * c for c in normal]
        faces[role], reason = _support_faces(
            stage, seat[role], bindings[role], support[role], axis, direction, plane
        )
        if reason:
            return "unknown", reason

    # A lower/upper endpoint of a solid on an axial line lies on one of
    # these facing patches (or their closure). If the two lines are laterally
    # close, every such pair must be in order before translating outward.
    cap = math.inf
    noise = sum(stage.noises[seat[role]["instance"]] for role in faces)
    support["lateral_pairs"] = 0
    for i, upper, a in faces["fixed"]:
        for j, lower, b in faces["moving"]:
            if (lower - upper) * normal[axis] >= 0:
                continue
            gap = max(max(b[k][0] - a[k][1], a[k][0] - b[k][1]) for k in range(3) if k != axis)
            scale = max(1.0, *(abs(x) for span in a + b for x in span))
            gap -= 2 * engine.CONTACT_GUARD_MM + noise + 64 * math.ulp(scale)
            if not math.isfinite(gap) or gap <= engine.CONTACT_GUARD_MM:
                support["unresolved_pair"] = {
                    "fixed_face": i,
                    "moving_face": j,
                    "fixed_extent_mm": upper,
                    "moving_extent_mm": lower,
                }
                return "unknown", "support_not_established"
            support["lateral_pairs"] += 1
            if gap < cap:
                cap = gap
                support["lateral_limit"] = {
                    "fixed_face": i,
                    "moving_face": j,
                    "lower_bound_mm": cap,
                }
    travel = abs(stage.approach["offset"][axis])
    formula = "t * travel_mm" if stage.removal else "(1 - t) * travel_mm"
    residual = sum(support[role]["plane_deviation_bound_mm"] for role in faces)
    if residual:
        support["plane_residual_mm"] = residual
        formula = f"max(0, {formula} - plane_residual_mm)"
    support.update(
        travel_mm=travel,
        t="(0,1]" if stage.removal else "[0,1)",
        gap_lower_bound_mm=f"min({formula}, lateral_limit.lower_bound_mm)"
        if cap < math.inf
        else formula,
    )
    return "pass", "nominal_seating_only"


def verify_seat(stage, seat, result):
    """Supplement a single endpoint unknown. A seat also requires actual contact."""
    approach, removal = stage.approach, stage.removal
    endpoint = result["samples"][0 if removal else -1]
    evidence = {"id": seat["id"], "endpoint": endpoint, "witness_limit_mm": _WITNESS_MM}

    def finish(status, reason):
        return {"status": status, "reason": reason, **evidence}

    if endpoint["status"] == "pass":
        return finish("fail", "missing_contact")
    offset = approach["offset"]
    if approach["angle_deg"] or offset.count(0) != 2:
        return finish("unknown", "unsupported_seat_motion")
    if stage.straight:
        others = result["samples"][1:] if removal else result["samples"][:-1]
        if result.get("sweep", {}).get("conflict"):
            return finish("unknown", "unresolved_sweep_conflict")
        if endpoint["reason"] != "unresolved_contact" or any(s["status"] != "pass" for s in others):
            return finish("unknown", "not_endpoint_only")
    elif not _terminal_only(result, removal):
        return finish("unknown", "not_endpoint_only")
    if (
        endpoint["reason"] != "unresolved_contact"
        or endpoint["interference_mm3"] != 0
        or not 0 <= endpoint["gap_mm"] <= _WITNESS_MM
    ):
        return finish("fail", "missing_contact")

    rule = {
        "id": seat["id"],
        "relation": "seats",
        "left": seat["fixed"],
        "right": seat["moving"],
        # Each plane still has to satisfy its own direction and trim-scale
        # tests. Their normals can differ by the sum of those roundoffs.
        "tolerance_deg": math.degrees(2 * _NORMAL_ROUNDOFF) if stage.straight else 0,
        "gap_mm": [-_WITNESS_MM, _WITNESS_MM],
        "trim_mm": _WITNESS_MM,
        "stations_mm": seat["stations_mm"],
    }
    # Explicit assignments must resolve without the single-seat trim fallback.
    grouped = any("station_datums" in seat[role] for role in ("fixed", "moving"))
    queries = (
        _select_trims(stage, seat, evidence) if stage.straight and not grouped else stage.queries
    )
    mate = evidence["mate"] = check_mate(
        stage.scene, stage.pose, stage.frames, rule, "seat", queries
    )
    if mate["status"] != "pass":
        return finish(mate["status"], "seat_mate")

    fixed = seat["fixed"]["instance"]
    moving = seat["moving"]["instance"]
    if stage.noises[fixed] + stage.noises[moving] > _WITNESS_MM:
        return finish("unknown", "placement_precision")
    axis = next(i for i, d in enumerate(offset) if d)
    sign = 1 if offset[axis] > 0 else -1
    normal = [sign if i == axis else 0 for i in range(3)]
    support = evidence["support"] = {"axis": "XYZ"[axis], "normal": normal}
    bindings = {}
    for role, side in (("fixed", 1), ("moving", -1)):
        end = seat[role]
        bindings[role] = {}
        box = stage.boxes[end["instance"]]
        extent = [box[k][axis] for k in ("min", "max")]
        row = support[role] = {
            "range_mm": extent,
            "support_mm": extent[1 if sign * side > 0 else 0],
        }
        assignments = {}
        for i, label in enumerate(land_names(end, len(seat["stations_mm"]))):
            assignments.setdefault(label, []).append(i)
        for label, indices in assignments.items():
            single = {"instance": end["instance"], "datum": label}
            _, bound = _bind(stage.scene, stage.frames, single, role, queries)
            bindings[role][label] = bound
            land = row
            if "station_datums" in end:
                land = row.setdefault("lands", {})[label] = {"station_indices": indices}
            land.update(
                world_normal=list(bound[1]),
                face_coordinate_mm=bound[0][axis],
                interior=_interior(bound, [seat["stations_mm"][i] for i in indices]),
            )
            if not stage.straight and land["world_normal"] != [side * c for c in normal]:
                return finish("unknown", "not_outward_normal")
            if not all(land["interior"]):
                return finish("unknown", "seat_trim_boundary")
            if not stage.straight:
                # One touching rail can hide a small step on a second rail.
                # In a multi-land seat require each plane at the exact support.
                allowance = 0 if grouped else _WITNESS_MM
                if abs(land["face_coordinate_mm"] - row["support_mm"]) > allowance:
                    return finish("unknown", "support_not_established")
                if grouped:
                    key = stage.scene._nodes[end["instance"]]["part"]
                    anchor = queries[key]._datums[label]["point"]
                    land["datum_coordinate_mm"] = stage.frames[end["instance"]].point(anchor)[axis]
                    if land["datum_coordinate_mm"] != row["support_mm"]:
                        return finish("unknown", "datum_off_plane")

    if stage.straight:
        return finish(*_local_support(stage, seat, bindings, support, axis, normal))

    # Equality is intentional. Even a small crossing may hide an early contact.
    plane = support["fixed"]["support_mm"]
    if support["moving"]["support_mm"] != plane:
        return finish("unknown", "support_not_established")
    if any(p[axis] != plane for p in seat["stations_mm"]):
        return finish("fail", "station_off_plane")
    support.update(
        plane_coordinate_mm=plane,
        travel_mm=abs(offset[axis]),
        t="(0,1]" if removal else "[0,1)",
        gap_lower_bound_mm="t * travel_mm" if removal else "(1 - t) * travel_mm",
    )
    return finish("pass", "nominal_seating_only")
