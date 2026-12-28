"""Sheet stock, tangent lengths, punch coordinates and developed bend intervals."""

import math

from . import model


def _k(value, path, params):
    k = model._number(value, path, params)
    if not 0 <= k <= 1:
        raise model.ModelError("invalid_k_factor", path, "Neutral axis must lie in the stock")
    return k


def resolve_sheet(obj: dict, path: str, params: dict) -> dict:
    width = model._number(obj["width"], f"{path}.width", params, True)
    thickness = model._number(obj["thickness"], f"{path}.thickness", params, True)
    k = _k(obj["k_factor"], f"{path}.k_factor", params)
    state = obj.get("state", "formed")
    if type(state) is not str or state not in ("formed", "flat"):
        raise model.ModelError("invalid_state", f"{path}.state", "Expected formed or flat")
    lengths = [
        model._number(x, f"{path}.lengths[{i}]", params, True)
        for i, x in enumerate(model._array(obj["lengths"], f"{path}.lengths"))
    ]
    raw = model._array(obj["bends"], f"{path}.bends")
    if len(raw) + 1 != len(lengths):
        raise model.ModelError(
            "invalid_bends", f"{path}.bends", "Supply one bend between each pair of legs"
        )
    bends = []
    for i, item in enumerate(raw):
        loc = f"{path}.bends[{i}]"
        bend = model._object(item, loc)
        model._fields(bend, loc, ("inside_radius", "angle_deg"), ("k_factor",))
        radius = model._number(bend["inside_radius"], f"{loc}.inside_radius", params, True)
        angle = model._number(bend["angle_deg"], f"{loc}.angle_deg", params)
        if not 0 < abs(angle) <= 180:
            raise model.ModelError(
                "invalid_angle", f"{loc}.angle_deg", "Expected 0 < |angle| <= 180"
            )
        bends.append(
            {
                "inside_radius": radius,
                "angle_deg": angle,
                "k_factor": _k(bend.get("k_factor", k), f"{loc}.k_factor", params),
            }
        )

    fields = dict(
        width=width, thickness=thickness, k_factor=k, state=state, lengths=lengths, bends=bends
    )
    if "holes" in obj:
        holes = []
        for i, raw in enumerate(model._array(obj["holes"], f"{path}.holes")):
            loc = f"{path}.holes[{i}]"
            hole = model._object(raw, loc)
            model._fields(hole, loc, ("leg", "center", "radius"))
            leg = model._number(hole["leg"], f"{loc}.leg", params)
            if not leg.is_integer() or not 0 <= leg < len(lengths):
                raise model.ModelError(
                    "invalid_leg", f"{loc}.leg", "Expected a zero-based leg index"
                )
            center = model._vector(hole["center"], f"{loc}.center", params, 2)
            radius = model._number(hole["radius"], f"{loc}.radius", params, True)
            x, y = center
            if min(x, y, lengths[int(leg)] - x, width - y) <= radius:
                raise model.ModelError(
                    "invalid_hole", loc, "Punch crosses a tangent or a free edge"
                )
            if any(
                h["leg"] == leg and math.dist(center, h["center"]) <= radius + h["radius"]
                for h in holes
            ):
                raise model.ModelError("invalid_hole", loc, "Punches overlap or touch")
            holes.append({"leg": int(leg), "center": center, "radius": radius})
        fields["holes"] = holes
    develop(fields, path)
    return fields


def develop(sheet: dict, path: str) -> dict:
    """Develop the neutral line. Keep physical mid-thickness lengths separate."""
    t, width = sheet["thickness"], sheet["width"]
    starts = [0.0]
    intervals = []
    for i, bend in enumerate(sheet["bends"]):
        start = starts[-1] + sheet["lengths"][i]
        radians = math.radians(abs(bend["angle_deg"]))
        allowance = radians * (bend["inside_radius"] + bend["k_factor"] * t)
        end = start + allowance
        if not end > start > starts[-1] or not math.isfinite(end):
            raise model.ModelError(
                "invalid_bends", f"{path}.bends[{i}]", "Unrepresentable bend interval"
            )
        starts.append(end)
        intervals.append(
            {
                "angle_deg": bend["angle_deg"],
                "inside_radius_mm": bend["inside_radius"],
                "k_factor": bend["k_factor"],
                "allowance_mm": allowance,
                "start_mm": start,
                "center_mm": start + allowance / 2,
                "end_mm": end,
            }
        )
    length = starts[-1] + sheet["lengths"][-1]
    if not math.isfinite(length) or length <= starts[-1]:
        raise model.ModelError("invalid_bends", f"{path}.lengths", "Unrepresentable blank length")
    return {
        "schema": "os-mech/flat-pattern/1",
        "units": "mm",
        "length_mm": length,
        "width_mm": width,
        "thickness_mm": t,
        "outline_mm": [[0.0, 0.0], [length, 0.0], [length, width], [0.0, width]],
        "bends": intervals,
        "holes": [
            {
                "center_mm": [starts[h["leg"]] + h["center"][0], h["center"][1]],
                "radius_mm": h["radius"],
            }
            for h in sheet.get("holes", [])
        ],
    }


def flat_pattern(feature: dict, params: dict | None = None) -> dict:
    """Calculate the developed pattern in blank coordinates, independent of placement."""
    from .advanced import resolve_feature

    obj = model._object(feature, "feature")
    if model._required(obj, "op", "feature") != "sheet_metal":
        raise model.ModelError("unsupported_op", "feature.op", "Expected a sheet_metal feature")
    params = model._object({} if params is None else params, "params")
    return develop(resolve_feature(obj, "feature", params, set()), "feature")
