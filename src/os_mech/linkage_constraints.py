"""Compile geometric closure and algebraic coupling constraints on assembly poses."""

import math
from dataclasses import dataclass

from . import _solve, constraints, model
from .assembly import Assembly
from .constraints import Constraint
from .errors import KernelError
from .frames import Frame, _cross, _dot

_SIGNATURES = {
    "coincident": ("point", "point"),
    "distance": ("point", "point"),
    "point_on_line": ("point", "line"),
    "point_on_plane": ("point", "plane"),
    "parallel": ("direction", "direction"),
    "perpendicular": ("direction", "direction"),
    "angle": ("direction", "direction"),
    "coaxial": ("line", "line"),
    "coplanar": ("plane", "plane"),
}
_XYZ = ("mm",) * 3
_ANGLES = ("deg",) * 3


def _delta(a, b):
    return tuple(y - x for x, y in zip(a, b, strict=True))


def _angle(a, b):
    return math.degrees(math.atan2(math.hypot(*_cross(a, b)), _dot(a, b)))


def _parallel(a, b):
    # An unoriented axis may be reversed. The vector form has two independent
    # first derivatives at alignment, unlike the scalar angle at zero.
    cross = _cross(a, b)
    sine = math.hypot(*cross)
    factor = math.degrees(math.atan2(sine, abs(_dot(a, b)))) / sine if sine else 0
    return tuple(factor * c for c in cross)


@dataclass(slots=True)
class Pose:
    positions: dict[str, float]
    frames: dict[str, Frame]
    tolerance: float

    def point(self, ref: dict) -> tuple:
        source = tuple(ref["point"])
        frame = self.frames.get(ref.get("instance"))
        try:
            world = frame.point(source) if frame else source
        except model.ModelError as exc:
            raise _solve.Undefined("nonfinite_placement") from exc
        # Avoid claiming sub-ULP closure at a remote, rounded world location.
        extent = (*source, *world, *(frame.origin if frame else ()))
        if 8 * max(map(math.ulp, extent)) > self.tolerance:
            raise _solve.Undefined("placement_precision")
        return world

    def axis(self, ref: dict) -> tuple:
        source = tuple(ref["axis"] if "axis" in ref else ref["normal"])
        frame = self.frames.get(ref.get("instance"))
        return frame.direction(source) if frame else source


class Bindings:
    """Use measured supports only when a part datum identifies exactly one face."""

    def __init__(self, assembly: Assembly):
        self._parts = assembly.parts
        self._nodes = assembly.instances
        self._datums = {}
        self.joints = {name: node["joint"] for name, node in self._nodes.items() if "joint" in node}

    def _support(self, obj: dict, path: str, role: str) -> dict:
        model._fields(obj, path, ("instance", "datum"))
        if role == "point":
            raise model.ModelError(
                "invalid_reference", path, "A support has no unique anchor point"
            )
        name = model._name(obj["datum"], f"{path}.datum")
        part = self._nodes[obj["instance"]]["part"]
        if part not in self._datums:
            self._datums[part] = self._parts[part].inspect().get("datums", {})
        item = self._datums[part].get(name)
        if item is None:
            raise model.ModelError("unknown_datum", f"{path}.datum", f"No datum named {name!r}")
        if item["status"] == "unknown":
            raise KernelError("datum_query_failed", f"Unresolved support at {path}.datum")
        if item["status"] != "resolved":
            raise model.ModelError(
                "unresolved_datum", f"{path}.datum", f"Datum {name!r} is {item['status']}"
            )
        face = item["candidates"][0]
        cylinder = face["type"] == "cylinder"
        if role != "direction" and (role == "line") != cylinder:
            raise model.ModelError("invalid_reference", path, f"Expected a {role} support")
        direction = "axis" if cylinder else "normal"
        return {**obj, "point": face["point"], direction: face[direction]}

    def attachment(self, raw: object, path: str, role: str, params: dict) -> dict:
        obj = model._object(raw, path)
        result = {}
        if "instance" in obj:
            instance = model._name(obj["instance"], f"{path}.instance")
            if instance not in self._nodes:
                raise model.ModelError("unknown_instance", f"{path}.instance", "Unknown instance")
            result["instance"] = instance
        if "datum" in obj:
            return self._support(obj, path, role)
        fields = {
            "point": ("point",),
            "direction": ("axis",),
            "plane": ("point", "normal"),
            "line": ("point", "axis"),
        }[role]
        model._fields(obj, path, fields, ("instance",))
        for key in fields:
            vector = model._vector(obj[key], f"{path}.{key}", params, 3)
            if key != "point":
                length = math.hypot(*vector)
                if abs(length - 1) > 1e-9:
                    raise model.ModelError(
                        "invalid_axis", f"{path}.{key}", "Expected a unit vector"
                    )
                vector = [v / length for v in vector]
            result[key] = vector
        return result


def _coupling(obj: dict, path: str, params: dict, joints: dict) -> Constraint:
    kind = obj["kind"]
    refs, units = [], []
    for i, raw in enumerate(obj["refs"]):
        location = f"{path}.refs[{i}]"
        joint = model._name(raw, location)
        if joint not in joints:
            raise model.ModelError("unknown_joint", location, f"No joint named {joint!r}")
        if joint in refs:
            raise model.ModelError(
                "duplicate_id", location, "A joint can occur only once per coupling"
            )
        refs.append(joint)
        units.append("deg" if joints[joint]["type"] == "revolute" else "mm")
    fields = ("id", "kind", "refs")
    if kind == "ratio":
        model._fields(obj, path, (*fields, "ratio"), ("offset",))
        driver, follower = constraints.refs(obj, path, 2)
        ratio = model._number(obj["ratio"], f"{path}.ratio", params)
        offset = model._number(obj.get("offset", 0), f"{path}.offset", params)
        data = {**obj, "refs": refs, "ratio": ratio, "offset": offset}

        def ratio_error(pose):
            q = pose.positions
            return (math.fsum((q[follower], -ratio * q[driver], -offset)),)

        return Constraint(data, (units[1],), ratio_error)
    model._fields(obj, path, (*fields, "weights", "value"))
    if len(set(units)) > 1:
        raise model.ModelError("mixed_units", f"{path}.refs", "Linear coupling requires like units")
    weights = model._vector(obj["weights"], f"{path}.weights", params, len(refs))
    if not any(weights):
        raise model.ModelError("invalid_number", f"{path}.weights", "Expected a nonzero weight")
    target = model._number(obj["value"], f"{path}.value", params)
    data = {**obj, "refs": refs, "weights": weights, "value": target}

    def linear_error(pose):
        terms = [w * pose.positions[name] for name, w in zip(refs, weights, strict=True)]
        return (math.fsum([*terms, -target]),)

    return Constraint(data, (units[0],), linear_error)


def compile_constraint(obj: dict, path: str, params: dict, bindings: Bindings) -> Constraint:
    kind = obj["kind"]
    if kind in ("ratio", "linear"):
        return _coupling(obj, path, params, bindings.joints)
    if kind not in _SIGNATURES:
        raise model.ModelError(
            "unsupported_constraint", f"{path}.kind", "Unknown linkage constraint"
        )
    fields, optional = ("id", "kind", "refs"), ()
    if kind in ("distance", "angle"):
        fields += ("value",)
    elif kind in ("point_on_plane", "coplanar"):
        optional = ("value",)
    model._fields(obj, path, fields, optional)
    raw = constraints.refs(obj, path, 2)
    a, b = (
        bindings.attachment(ref, f"{path}.refs[{i}]", _SIGNATURES[kind][i], params)
        for i, ref in enumerate(raw)
    )
    data = {"id": obj["id"], "kind": kind, "refs": [a, b]}
    value = 0.0
    if "value" in obj:
        value = model._number(obj["value"], f"{path}.value", params)
        if kind == "angle" and not 0 <= value <= 180:
            raise model.ModelError("invalid_number", f"{path}.value", "Expected 0 to 180 degrees")
        if kind == "distance" and value < 0:
            raise model.ModelError(
                "invalid_number", f"{path}.value", "Expected nonnegative distance"
            )
        data["value"] = value

    if kind == "coincident" or (kind == "distance" and value == 0):
        return Constraint(data, _XYZ, lambda p: _delta(p.point(a), p.point(b)))
    if kind == "distance":
        return Constraint(data, ("mm",), lambda p: (math.dist(p.point(a), p.point(b)) - value,))
    if kind == "point_on_line":
        return Constraint(data, _XYZ, lambda p: _cross(_delta(p.point(b), p.point(a)), p.axis(b)))
    if kind == "point_on_plane":
        return Constraint(
            data, ("mm",), lambda p: (_dot(_delta(p.point(b), p.point(a)), p.axis(b)) - value,)
        )
    if kind == "parallel":
        return Constraint(data, _ANGLES, lambda p: _parallel(p.axis(a), p.axis(b)))
    if kind == "angle" and value in (0, 180):
        sign = 1 if value == 0 else -1

        def aligned(p):
            u, v = p.axis(a), tuple(sign * t for t in p.axis(b))
            delta = _delta(u, v)
            length = math.hypot(*delta)
            scale = _angle(u, v) / length if length else 0
            return tuple(scale * c for c in delta)

        return Constraint(data, _ANGLES, aligned)
    if kind in ("angle", "perpendicular"):
        target = 90 if kind == "perpendicular" else value
        return Constraint(data, ("deg",), lambda p: (_angle(p.axis(a), p.axis(b)) - target,))

    def supports(p):
        u, v = p.axis(a), p.axis(b)
        delta = _delta(p.point(a), p.point(b))
        offset = _cross(delta, u) if kind == "coaxial" else (_dot(delta, u) - value,)
        return (*_parallel(u, v), *offset)

    return Constraint(data, _ANGLES + (_XYZ if kind == "coaxial" else ("mm",)), supports)
