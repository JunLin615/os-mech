"""Evaluate and differentiate the two branches of a kinematic closure."""

import math
from dataclasses import dataclass

from . import _solve, model
from . import _solve_diff as diff
from .frames import Frame, _cross, _dot


def _turn(frame, vector):
    axes = (frame.x, frame.y, frame.z)
    if any(isinstance(v, diff.Dual) for v in vector):
        # An attachment expressed using the inverse frame can pick up a
        # transverse component on the way back. Measure the actual loss of
        # orthogonality, allowing one pass in each direction. Exact zero
        # entries do not couple the corresponding coordinates.
        defect = max(
            abs(_dot(u, v) - (i == j))
            for i, u in enumerate(axes)
            for j, v in enumerate(axes)
            if i <= j
        )
        if defect:
            axes = tuple(
                tuple(diff.Dual(c, {}, 2 * defect) if c else c for c in axis) for axis in axes
            )
    return tuple(_dot(row, vector) for row in zip(*axes, strict=True))


def _translate(vector, offset, origin, tracking):
    def shifted(x, a, b):
        if a == b:
            return x
        if tracking:
            return diff.fsum((x, diff.coordinate(a), diff.coordinate(-b)))
        return math.fsum((x, a, -b))

    return tuple(shifted(*part) for part in zip(vector, offset, origin, strict=True))


def _rotate(axis, angle, arm):
    degrees = diff.real(angle)
    if isinstance(angle, diff.Dual):
        # d(Rr) = R (dr + dtheta * (axis x r)). Form the cross product
        # before rotation, while the original axial cancellations are visible.
        # An ulp of transverse roundoff in Rr would act like an eccentricity.
        omega = tuple(math.radians(a) * (angle - degrees) for a in axis)
        motion = _cross(omega, arm)
        arm = tuple(x + diff.resolved(v) for x, v in zip(arm, motion, strict=True))
    return _turn(Frame.axis_angle(axis, degrees), arm)


class Kinematics:
    def __init__(self, nodes: dict):
        self.nodes = nodes
        self.local = {name: Frame.from_dict(node["frame"]) for name, node in nodes.items()}

    def common_parent(self, a, b):
        parents = set()
        while a is not None:
            parents.add(a)
            a = self.nodes[a].get("parent")
        while b is not None and b not in parents:
            b = self.nodes[b].get("parent")
        return b


@dataclass(slots=True)
class RelativePose:
    """Transport both attachments relative to their nearest common ancestor.

    Motion of that ancestor and its parents is a rigid displacement of both
    references. Drop it before calculating relative velocities, then express
    the derivatives in the current world axes of the residual vector.
    """

    positions: dict
    frames: dict[str, Frame]
    tree: Kinematics
    tolerance: float
    parent: str | None = None
    origin: tuple = (0.0, 0.0, 0.0)

    def pair(self, a, b):
        first, second = a.get("instance"), b.get("instance")
        parent = self.tree.common_parent(first, second)
        origin = (0.0, 0.0, 0.0)
        if parent is None:
            # For a world reference or two roots, remove the same reference
            # origin before applying the final translations. A small lever arm
            # should retain its precision at a distant mounting location.
            if first is not None:
                origin = self.frames[first].origin
            elif second is not None:
                origin = self.frames[second].origin
        return RelativePose(self.positions, self.frames, self.tree, self.tolerance, parent, origin)

    def point(self, ref):
        source = tuple(ref["point"])
        frame = self.frames.get(ref.get("instance"))
        try:
            world = frame.point(source) if frame else source
        except model.ModelError as exc:
            raise _solve.Undefined("nonfinite_placement") from exc
        # A precise relative computation still has to survive export to world
        # coordinates at the requested tolerance.
        extent = (*source, *world, *(frame.origin if frame else ()))
        if 8 * max(map(math.ulp, extent)) > self.tolerance:
            raise _solve.Undefined("placement_precision")
        return self._transport(ref.get("instance"), source, point=True)

    def axis(self, ref):
        values = ref["axis"] if "axis" in ref else ref["normal"]
        return self._transport(ref.get("instance"), tuple(values), point=False)

    def world_residual(self, residuals):
        # Rotate whole XYZ residuals *after* forming relative positions. This
        # preserves the world reporting convention without subtracting large
        # rotated coordinates. Coplanarity also has a scalar offset at the end.
        if self.parent is None or len(residuals) < 3:
            return residuals
        frame = self.frames[self.parent]
        vectors = tuple(
            component
            for start in range(0, len(residuals) - 2, 3)
            for component in _turn(frame, residuals[start : start + 3])
        )
        return (*vectors, *residuals[len(vectors) :])

    def _transport(self, name, vector, *, point):
        tracking = any(isinstance(q, diff.Dual) for q in self.positions.values())
        if name is None:
            if point:
                return _translate((0.0, 0.0, 0.0), vector, self.origin, tracking)
            return tuple(map(diff.coordinate, vector)) if tracking else vector
        if tracking:
            vector = tuple(map(diff.coordinate, vector))
        while name != self.parent:
            node, local = self.tree.nodes[name], self.tree.local[name]
            joint, parent = node.get("joint"), node.get("parent")
            vector = _turn(local, vector)
            rotating = joint is not None and joint["type"] == "revolute"
            shift = self.origin if parent is None else (0.0, 0.0, 0.0)
            if point:
                center = joint["pivot"] if rotating else shift
                vector = _translate(vector, local.origin, center, tracking)
            if rotating:
                vector = _rotate(joint["axis"], self.positions[name], vector)
                if point:
                    vector = _translate(vector, joint["pivot"], shift, tracking)
            elif joint and point:
                vector = tuple(
                    x + a * self.positions[name] for x, a in zip(vector, joint["axis"], strict=True)
                )
            name = parent
        return vector
