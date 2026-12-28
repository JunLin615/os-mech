"""Resolve advanced features and expose plain-data curve, surface and blank queries."""

import math
from itertools import pairwise

from . import interfaces, model, profiles
from .advanced_sheet import flat_pattern, resolve_sheet
from .advanced_splines import (
    curve_point,
    resolve_curve,
    resolve_surface,
    resolve_trim,
    surface_point,
)
from .frames import resolve_frame

__all__ = [
    "OPERATIONS",
    "OPTIONAL",
    "resolve_feature",
    "curve_point",
    "surface_point",
    "helix_point",
    "flat_pattern",
]

OPERATIONS = {
    "spline_extrude": ("curves", "z", "height"),
    "spline_sweep": ("path", "radius"),
    "surface_thicken": ("surface", "thickness"),
    "sew": ("patches",),
    "guided_loft": ("rails",),
    "helix": ("radius", "wire_radius", "pitch", "turns"),
    "thread": ("profile", "pitch", "turns"),
    "draft": ("source", "faces", "neutral", "angle_deg"),
    "offset": ("source", "distance"),
    "deform": ("source", "face", "center", "x", "size", "height"),
    "sheet_metal": ("width", "thickness", "lengths", "bends", "k_factor"),
}

OPTIONAL = {
    "surface_thicken": ("trim",),
    "helix": ("hand",),
    "thread": ("hand",),
    "offset": ("join",),
    "sheet_metal": ("state", "holes"),
}


def _choice(value, path, choices):
    if type(value) is not str or value not in choices:
        raise model.ModelError("invalid_option", path, f"Expected one of {choices}")
    return value


def _signed(value, path, params):
    size = model._number(value, path, params)
    if not size:
        raise model.ModelError("invalid_number", path, "Expected a nonzero dimension")
    return size


def _plane(obj, path, params):
    face = interfaces.resolve_selector(obj, path, params)
    if face["type"] != "plane":
        raise model.ModelError("unsupported_surface", f"{path}.type", "Expected a plane")
    return face


def helix_point(radius: float, pitch: float, turn: float, *, hand: str = "right") -> list[float]:
    """Exact local centreline in mm at a signed number of revolutions."""
    r = model._number(radius, "radius", {}, True)
    p = model._number(pitch, "pitch", {}, True)
    t = model._literal(turn, "turn")
    _choice(hand, "hand", ("right", "left"))
    theta = math.tau * math.remainder(t, 1)
    return [
        r * math.cos(theta),
        (1 if hand == "right" else -1) * r * math.sin(theta),
        model._literal(t * p, "turn"),
    ]


def _screw(obj, path, params):
    hand = _choice(obj.get("hand", "right"), f"{path}.hand", ("right", "left"))
    pitch = model._number(obj["pitch"], f"{path}.pitch", params, True)
    turns = model._number(obj["turns"], f"{path}.turns", params, True)
    if turns > 128 or not math.isfinite(pitch * turns):
        raise model.ModelError(
            "invalid_helix", f"{path}.turns", "Expected at most 128 turns of finite rise"
        )
    fields = {"hand": hand, "pitch": pitch, "turns": turns}
    if obj["op"] == "thread":
        profile = profiles.resolve_profile(obj["profile"], f"{path}.profile", params, revolve=True)
        return {**fields, "profile": profile}

    radius = model._number(obj["radius"], f"{path}.radius", params, True)
    wire = model._number(obj["wire_radius"], f"{path}.wire_radius", params, True)
    # For pi <= theta <= 2*pi the circular chord is at least
    # 2R(2*pi-theta)/pi. Minimize the sum of its square and the squared rise.
    separation = pitch / math.hypot(1, pitch / (4 * radius))
    if radius - wire <= 1e-7 or (turns > 0.5 and separation - 2 * wire <= 1e-7):
        raise model.ModelError(
            "invalid_helix", f"{path}.wire_radius", "Cannot establish turn clearance"
        )
    return {**fields, "radius": radius, "wire_radius": wire}


def _guided(rails, path):
    if len(rails) < 3:
        raise model.ModelError("invalid_rails", path, "Expected at least three cyclic rails")
    first = rails[0]
    heights = [p[2] for p in first["poles"]]
    if any(b <= a for a, b in pairwise(heights)):
        raise model.ModelError(
            "invalid_rails", f"{path}[0].poles", "Rail pole heights must increase"
        )
    for i, rail in enumerate(rails):
        if (
            any(rail[k] != first[k] for k in ("degree", "weights", "knots"))
            or [p[2] for p in rail["poles"]] != heights
        ):
            raise model.ModelError(
                "invalid_rails", f"{path}[{i}]", "Synchronize bases, weights and pole heights"
            )

    # All section vertices share the same nonnegative rational basis. For
    # every boundary edge, certify all other vertices stay on one side.
    # Only poles at most d slots apart have overlapping basis support.
    def cross(a, b):
        return a[0] * b[1] - a[1] * b[0]

    def difference(left, right):
        return [
            (x[0] - y[0], x[1] - y[1]) for x, y in zip(left["poles"], right["poles"], strict=True)
        ]

    sign = None
    for i, rail in enumerate(rails):
        following = (i + 1) % len(rails)
        edge = difference(rails[following], rail)
        for j, other in enumerate(rails):
            if j in (i, following):
                continue
            diagonal = difference(other, rail)
            for a in range(len(heights)):
                for b in range(a, min(len(heights), a + first["degree"] + 1)):
                    coefficient = cross(edge[a], diagonal[b]) + cross(edge[b], diagonal[a])
                    if sign is None:
                        sign = math.copysign(1, coefficient)
                    if not math.isfinite(coefficient) or coefficient * sign <= 0:
                        raise model.ModelError(
                            "invalid_rails",
                            path,
                            "Cannot certify strictly convex sections in cyclic order",
                        )


def _patch(obj, path, params):
    s = resolve_surface(obj["surface"], f"{path}.surface", params)
    result = {"surface": s}
    if "trim" in obj:
        result["trim"] = resolve_trim(obj["trim"], f"{path}.trim", params, s)
    return result


def _patches(obj, path, params):
    patches = []
    for i, item in enumerate(model._array(obj, path)):
        loc = f"{path}[{i}]"
        patch = model._object(item, loc)
        if "polygon" in patch:
            model._fields(patch, loc, ("polygon",))
            points = [
                model._vector(p, f"{loc}.polygon[{j}]", params, 3)
                for j, p in enumerate(model._array(patch["polygon"], f"{loc}.polygon"))
            ]
            if len(points) < 3 or len(set(map(tuple, points))) != len(points):
                raise model.ModelError(
                    "invalid_profile", f"{loc}.polygon", "Expected three or more distinct vertices"
                )
            patches.append({"polygon": points})
        else:
            model._fields(patch, loc, ("surface",), ("trim",))
            patches.append(_patch(patch, loc, params))
    return patches


def _modifier(obj, path, params, seen):
    result = {"source": model._reference(obj["source"], f"{path}.source", seen)}
    if obj["op"] == "offset":
        distance = _signed(obj["distance"], f"{path}.distance", params)
        join = _choice(obj.get("join", "round"), f"{path}.join", ("round", "intersection"))
        return {**result, "distance": distance, "join": join}
    if obj["op"] == "draft":
        neutral = _plane(obj["neutral"], f"{path}.neutral", params)
        angle = _signed(obj["angle_deg"], f"{path}.angle_deg", params)
        if abs(angle) >= 90:
            raise model.ModelError(
                "invalid_angle", f"{path}.angle_deg", "Expected |angle| < 90 degrees"
            )
        faces = []
        for i, value in enumerate(model._array(obj["faces"], f"{path}.faces")):
            loc = f"{path}.faces[{i}]"
            face = interfaces.resolve_selector(value, loc, params)
            if face["type"] == "plane":
                skew = abs(interfaces._dot(face["normal"], neutral["normal"]))
            else:
                skew = interfaces._cross_length(face["axis"], neutral["normal"])
            if skew > 1e-9:
                raise model.ModelError(
                    "invalid_draft", loc, "Pull direction must run along the face"
                )
            faces.append(face)
        return {**result, "faces": faces, "neutral": neutral, "angle_deg": angle}

    face = _plane(obj["face"], f"{path}.face", params)
    center = model._vector(obj["center"], f"{path}.center", params, 3)
    x = resolve_frame({"origin": center, "x": obj["x"], "z": face["normal"]}, path, {})["x"]
    return {
        **result,
        "face": face,
        "x": x,
        "center": center,
        "size": model._vector(obj["size"], f"{path}.size", params, 2, True),
        "height": _signed(obj["height"], f"{path}.height", params),
    }


def resolve_feature(obj: dict, path: str, params: dict, seen: set[str]) -> dict:
    """Validate the feature-specific fields. Placement is resolved by the design."""
    obj = model._object(obj, path)
    op = model._required(obj, "op", path)
    if type(op) is not str or op not in OPERATIONS:
        raise model.ModelError("unsupported_op", f"{path}.op", "Unsupported advanced operation")
    model._fields(obj, path, ("op", *OPERATIONS[op]), ("id", "frame", *OPTIONAL.get(op, ())))
    if op in ("helix", "thread"):
        return _screw(obj, path, params)
    if op in ("offset", "draft", "deform"):
        return _modifier(obj, path, params, seen)
    if op == "sheet_metal":
        return resolve_sheet(obj, path, params)
    if op == "surface_thicken":
        return {
            **_patch(obj, path, params),
            "thickness": _signed(obj["thickness"], f"{path}.thickness", params),
        }
    if op == "sew":
        return {"patches": _patches(obj["patches"], f"{path}.patches", params)}
    if op == "spline_sweep":
        return {
            "path": resolve_curve(obj["path"], f"{path}.path", params, 3),
            "radius": model._number(obj["radius"], f"{path}.radius", params, True),
        }

    key, dim = ("curves", 2) if op == "spline_extrude" else ("rails", 3)
    location = f"{path}.{key}"
    curves = [
        resolve_curve(c, f"{location}[{i}]", params, dim)
        for i, c in enumerate(model._array(obj[key], location))
    ]
    if op == "guided_loft":
        _guided(curves, location)
        return {"rails": curves}
    for i, (a, b) in enumerate(pairwise(curves), 1):
        if a["poles"][-1] != b["poles"][0]:
            raise model.ModelError(
                "invalid_profile", f"{location}[{i}].poles[0]", "Curve endpoints must coincide"
            )
    return {
        "curves": curves,
        "z": model._number(obj["z"], f"{path}.z", params),
        "height": model._number(obj["height"], f"{path}.height", params, True),
    }
