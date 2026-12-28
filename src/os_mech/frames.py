"""Right-handed, local-to-parent rigid frames, independent of the CAD backend."""

from __future__ import annotations

import math
from dataclasses import dataclass

from . import model

_Vector = tuple[float, float, float]
_ZERO = (0.0, 0.0, 0.0)
_AXIS_TOL = 1e-9


def _triple(value: object, path: str) -> _Vector:
    items = model._array(value, path)
    if len(items) != 3:
        raise model.ModelError("invalid_type", path, "Expected 3 coordinates")
    return tuple(model._literal(v, f"{path}[{i}]") or 0.0 for i, v in enumerate(items))


def _dot(a: _Vector, b: _Vector) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: _Vector, b: _Vector) -> _Vector:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _unit(v: _Vector) -> _Vector:
    length = math.hypot(*v)
    return tuple(c / length or 0.0 for c in v)


def _axes(x: object, z: object, path: str) -> tuple[_Vector, _Vector]:
    x = _triple(x, model._child(path, "x"))
    z = _triple(z, model._child(path, "z"))
    length_error = 0.0
    for name, axis in (("x", x), ("z", z)):
        length_error = max(length_error, abs(math.hypot(*axis) - 1))
        if length_error > _AXIS_TOL:
            raise model.ModelError(
                "invalid_frame", model._child(path, name), "Expected a unit axis"
            )
    skew = abs(_dot(x, z))
    if skew > _AXIS_TOL:
        raise model.ModelError("invalid_frame", path, "Expected orthogonal x and z axes")
    # Keep z normal to the workplane. Avoid changing already resolved coordinates
    # on repeated reads, while removing small rounding errors in supplied axes.
    if max(skew, length_error) > 4 * math.ulp(1.0):
        z = _unit(z)
        x = _unit(_cross(_cross(z, x), z))
    return x, z


def _definition(value: object, path: str) -> dict:
    obj = model._object(value, path)
    model._fields(obj, path, ("origin", "x", "z"))
    return obj


def resolve_frame(value: object, path: str, params: dict) -> dict:
    """Validate one inline frame and expand parameter references in its origin."""
    obj = _definition(value, path)
    origin = model._vector(obj["origin"], model._child(path, "origin"), params, 3)
    x, z = _axes(obj["x"], obj["z"], path)
    return {"origin": [v or 0.0 for v in origin], "x": list(x), "z": list(z)}


def resolve_frames(value: object, path: str, params: dict) -> dict:
    """Resolve named frames in the design coordinate system."""
    frames = {}
    for name, raw in model._object(value, path).items():
        location = model._child(path, name)
        model._name(name, location)
        frames[name] = resolve_frame(raw, location, params)
    return frames


@dataclass(frozen=True, slots=True)
class Frame:
    """A rigid map from local coordinates to parent coordinates, in millimetres."""

    origin: _Vector = _ZERO
    x: _Vector = (1.0, 0.0, 0.0)
    z: _Vector = (0.0, 0.0, 1.0)

    def __post_init__(self) -> None:
        origin = _triple(self.origin, "frame.origin")
        x, z = _axes(self.x, self.z, "frame")
        object.__setattr__(self, "origin", origin)
        object.__setattr__(self, "x", x)
        object.__setattr__(self, "z", z)

    @property
    def y(self) -> _Vector:
        """The local y direction in parent coordinates."""
        return _cross(self.z, self.x)

    @classmethod
    def identity(cls) -> Frame:
        return cls()

    @classmethod
    def from_dict(cls, value: dict) -> Frame:
        """Read a resolved frame with literal coordinates."""
        return cls(**_definition(value, "frame"))

    def to_dict(self) -> dict:
        """Return independent, JSON-compatible coordinates."""
        return {"origin": list(self.origin), "x": list(self.x), "z": list(self.z)}

    @classmethod
    def axis_angle(cls, axis: _Vector, angle_deg: float, origin: _Vector = _ZERO) -> Frame:
        """Rotate about a nonzero axis by right-hand degrees, then translate by origin."""
        axis = _triple(axis, "axis")
        scale = max(map(abs, axis))
        if not scale:
            raise model.ModelError("invalid_frame", "axis", "Expected a nonzero rotation axis")
        u, v, w = _unit(tuple(c / scale for c in axis))
        angle = math.remainder(model._literal(angle_deg, "angle_deg"), 360.0)
        if angle % 90 == 0:
            # Exact quarter turns also give exact axis-aligned workplanes.
            c, s = ((1, 0), (0, 1), (-1, 0), (0, -1))[int(angle / 90) % 4]
        else:
            c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        d = 1 - c
        # First and third columns of Rodrigues' rotation matrix.
        return cls(
            origin,
            (c + d * u * u, d * u * v + s * w, d * u * w - s * v),
            (d * w * u + s * v, d * w * v - s * u, c + d * w * w),
        )

    def _apply(self, xyz: _Vector, offset: _Vector, path: str) -> _Vector:
        vector = _triple(xyz, path)
        rows = zip(self.x, self.y, self.z, strict=True)
        result = tuple(_dot(row, vector) + t for row, t in zip(rows, offset, strict=True))
        return _triple(result, path)

    def direction(self, xyz: _Vector) -> _Vector:
        """Rotate a vector, preserving its length. Translation has no effect."""
        return self._apply(xyz, _ZERO, "direction")

    def point(self, xyz: _Vector) -> _Vector:
        """Rotate a local point, then add the origin in parent coordinates."""
        return self._apply(xyz, self.origin, "point")

    def compose(self, child: Frame) -> Frame:
        """Return self × child, applying child first for column vectors."""
        return Frame(self.point(child.origin), self.direction(child.x), self.direction(child.z))

    def inverse(self) -> Frame:
        """Map parent coordinates back to local coordinates."""
        columns = self.x, self.y, self.z
        origin = tuple(-_dot(axis, self.origin) for axis in columns)
        x, _, z = zip(*columns, strict=True)
        return Frame(origin, x, z)
