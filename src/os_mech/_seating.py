"""Optional endpoint evidence for a straight approach to named planar faces."""

from __future__ import annotations

from . import model
from .frames import _triple
from .mates import _bind, check_mate

# For nominal contact and face measurements only. Never widen the solid support.
_WITNESS_MM = 1e-10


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
        for role in ("moving", "fixed"):
            location = path + "." + role
            end = model._object(raw[role], location)
            model._fields(end, location, ("instance", "datum"))
            key = model._name(end["instance"], location + ".instance")
            if key not in inventory[role]:
                raise model.ModelError("invalid_pair", location, f"Expected a {role} instance")
            datum = model._name(end["datum"], location + ".datum")
            seat[role] = {"instance": key, "datum": datum}
        pair = seat["moving"]["instance"], seat["fixed"]["instance"]
        if pair in pairs:
            raise model.ModelError("duplicate_pair", path, "Supply all stations in one seat")
        location = path + ".stations_mm"
        seat["stations_mm"] = [
            list(_triple(p, f"{location}[{j}]"))
            for j, p in enumerate(model._array(raw["stations_mm"], location))
        ]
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
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.ElSLib import ElSLib
    from OCP.gp import gp_Pnt

    from ._kernel import _occt_errors
    from ._references import _inside

    _, _, face, inverse = binding
    with _occt_errors("seat_trim_failed"):
        plane = BRepAdaptor_Surface(face.native).Plane()
        return [
            _inside(face.native, *ElSLib.Parameters_s(plane, gp_Pnt(*inverse.point(p))))
            for p in stations
        ]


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
    if not _terminal_only(result, removal):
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
        "tolerance_deg": 0,
        "gap_mm": [-_WITNESS_MM, _WITNESS_MM],
        "trim_mm": _WITNESS_MM,
        "stations_mm": seat["stations_mm"],
    }
    mate = evidence["mate"] = check_mate(
        stage.scene, stage.pose, stage.frames, rule, "seat", stage.queries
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
    for role, side in (("fixed", 1), ("moving", -1)):
        _, bound = _bind(stage.scene, stage.frames, seat[role], role, stage.queries)
        box = stage.boxes[seat[role]["instance"]]
        extent = [box[k][axis] for k in ("min", "max")]
        row = support[role] = {
            "world_normal": list(bound[1]),
            "face_coordinate_mm": bound[0][axis],
            "range_mm": extent,
            "support_mm": extent[1 if sign * side > 0 else 0],
            "interior": _interior(bound, seat["stations_mm"]),
        }
        if row["world_normal"] != [side * c for c in normal]:
            return finish("unknown", "not_outward_normal")
        if not all(row["interior"]):
            return finish("unknown", "seat_trim_boundary")
        if abs(row["face_coordinate_mm"] - row["support_mm"]) > _WITNESS_MM:
            return finish("unknown", "support_not_established")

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
