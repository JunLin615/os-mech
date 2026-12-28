"""Independent joint coordinates and rigid placements in an assembly forest."""

from __future__ import annotations

import math
from copy import deepcopy

from . import engine, model
from .errors import KernelError
from .frames import Frame, _cross, _triple, resolve_frame


def _coordinate(value: object, limits: list, path: str) -> float:
    number = model._literal(value, path)
    if not limits[0] <= number <= limits[1]:
        raise model.ModelError("joint_limit", path, f"Coordinate outside limits {limits}")
    return number


def _joint(value: object, path: str) -> dict:
    obj = model._object(value, path)
    kind = model._required(obj, "type", path)
    if type(kind) is not str or kind not in ("prismatic", "revolute"):
        raise model.ModelError("unsupported_joint", f"{path}.type", "Unsupported joint type")
    fields = ("type", "axis", "limits", "value")
    model._fields(obj, path, fields + ("pivot",) if kind == "revolute" else fields)
    axis = _triple(obj["axis"], f"{path}.axis")
    length = math.hypot(*axis)
    if abs(length - 1) > 1e-9:
        raise model.ModelError("invalid_axis", f"{path}.axis", "Expected a unit joint axis")
    raw = model._array(obj["limits"], f"{path}.limits")
    if len(raw) != 2:
        raise model.ModelError("invalid_limits", f"{path}.limits", "Expected two limits")
    limits = [model._literal(n, f"{path}.limits[{i}]") for i, n in enumerate(raw)]
    if limits[0] >= limits[1]:
        raise model.ModelError("invalid_limits", f"{path}.limits", "Expected increasing limits")
    joint = {
        "type": kind,
        "axis": [v / length for v in axis],
        "limits": limits,
        "value": _coordinate(obj["value"], limits, f"{path}.value"),
    }
    if kind == "revolute":
        joint["pivot"] = list(_triple(obj["pivot"], f"{path}.pivot"))
    return joint


def _instances(value: object, parts: dict) -> tuple[dict, list[str]]:
    nodes, paths = {}, {}
    for i, raw in enumerate(model._array(value, "instances")):
        path = f"instances[{i}]"
        obj = model._object(raw, path)
        model._fields(obj, path, ("id", "part"), ("frame", "parent", "joint"))
        name = model._new_id(obj, path, nodes.keys())
        part = model._name(obj["part"], f"{path}.part")
        if part not in parts:
            raise model.ModelError("unknown_part", f"{path}.part", f"No part named {part!r}")
        frame = (
            resolve_frame(obj["frame"], f"{path}.frame", {})
            if "frame" in obj
            else Frame.identity().to_dict()
        )
        nodes[name] = {"id": name, "part": part, "frame": frame}
        if "parent" in obj:
            nodes[name]["parent"] = model._name(obj["parent"], f"{path}.parent")
        if "joint" in obj:
            nodes[name]["joint"] = _joint(obj["joint"], f"{path}.joint")
        paths[name] = f"{path}.parent"

    # Resolve parent references in either order without recursive graph traversal.
    order, done = [], set()
    for name in sorted(nodes):
        chain, active = [], set()
        while name is not None and name not in done:
            chain.append(name)
            active.add(name)
            parent = nodes[name].get("parent")
            if parent is not None and parent not in nodes:
                raise model.ModelError(
                    "unknown_instance", paths[name], f"No instance named {parent!r}"
                )
            if parent in active:
                raise model.ModelError("parent_cycle", paths[name], "Cyclic assembly parent")
            name = parent
        order.extend(reversed(chain))
        done.update(chain)
    return {name: nodes[name] for name in sorted(nodes)}, order


def _build_part(name: str, design: dict, builder=None) -> engine.Part:
    try:
        return engine.build(design) if builder is None else builder(name, design)
    except model.ModelError as exc:
        path = f"parts.{name}"
        if exc.path != "$":
            path = model._child(path, exc.path)
        raise model.ModelError(exc.code, path, str(exc)) from exc
    except KernelError as exc:
        raise KernelError(exc.code, f"Could not build part {name!r} ({exc})", exc.feature) from exc


def _motion(joint: dict, value: float) -> Frame:
    axis = joint["axis"]
    if joint["type"] == "prismatic":
        return Frame(origin=tuple(c * value for c in axis))
    # About a parent-space pivot p, R(x - p) + p = Rx + (p - Rp).
    pivot = joint["pivot"]
    turn = Frame.axis_angle(axis, value)
    shift = tuple(a - b for a, b in zip(pivot, turn.direction(pivot), strict=True))
    return Frame(shift, turn.x, turn.z)


def _compose(
    parent: Frame, residual: tuple, local: Frame, joint: dict | None, value: float
) -> tuple[Frame, tuple]:
    """Keep joint travel separate from large cancelling placement offsets."""
    x, z = local.x, local.z
    offsets = [local.origin]
    if joint and joint["type"] == "prismatic":
        offsets.append(tuple(c * value for c in joint["axis"]))
    elif joint:
        pivot = joint["pivot"]
        turn = Frame.axis_angle(joint["axis"], value)
        delta = tuple(c - p for c, p in zip(local.origin, pivot, strict=True))
        # Subtracting a remote pivot can itself erase the small coordinate,
        # even for zero rotation or points parallel to the axis.
        low = tuple(
            math.fsum((c, -p, -d)) for c, p, d in zip(local.origin, pivot, delta, strict=True)
        )
        offsets = [pivot, turn.direction(delta), turn.direction(low)]
        x, z = turn.direction(x), turn.direction(z)

    # Carry the low part down the chain. A grandchild can cancel an offset
    # that is still too large to show its parent's motion in one float.
    origin, tail = [], []
    for i, row in enumerate(zip(parent.x, parent.y, parent.z, strict=True)):
        terms = [parent.origin[i], residual[i]]
        for offset in offsets:
            terms.extend(c * v for c, v in zip(row, offset, strict=True))
        total = math.fsum(terms)
        origin.append(total)
        tail.append(math.fsum([*terms, -total]))
    return Frame(tuple(origin), parent.direction(x), parent.direction(z)), tuple(tail)


class Mechanism:
    """A fixed assembly definition. Each query starts from its declared joint values."""

    def __init__(self, document: dict):
        self._initialize(document)

    def _initialize(self, document: dict, builder=None):
        doc = model._document(document, "", "os-mech/assembly/1", ("parts", "instances"))
        parts = model._object(doc["parts"], "parts")
        for name in parts:
            model._name(name, f"parts.{name}")
        self._nodes, self._order = _instances(doc["instances"], parts)
        self._parts = {name: _build_part(name, parts[name], builder) for name in sorted(parts)}
        self._local = {k: Frame.from_dict(n["frame"]) for k, n in self._nodes.items()}
        self._joints = {k: n["joint"] for k, n in self._nodes.items() if "joint" in n}
        self._assembly_id = engine._identity(
            {
                **doc,
                "instances": list(self._nodes.values()),
                "parts": {k: p._design for k, p in self._parts.items()},
            }
        )
        members = {}
        for name, node in self._nodes.items():
            members.setdefault(node["part"], []).append(name)
        self._bom = [
            {
                "part": part,
                "quantity": len(members[part]),
                "instances": members[part],
                "design_id": engine._identity(self._parts[part]._design),
            }
            for part in sorted(members)
        ]
        self._balls = {}

    @property
    def parts(self) -> dict[str, engine.Part]:
        """One built Part per definition, shared by all its occurrences."""
        return self._parts.copy()

    @property
    def instances(self) -> dict[str, dict]:
        """Detached definitions with local frames and declared joint coordinates."""
        return deepcopy(self._nodes)

    def positions(self, overrides: dict | None = None, path: str = "positions") -> dict[str, float]:
        """Validate a partial pose and supply the declared values of omitted joints."""
        result = {name: joint["value"] for name, joint in self._joints.items()}
        if overrides is not None:
            for name, value in model._object(overrides, path).items():
                location = model._child(path, name)
                model._name(name, location)
                if name not in self._joints:
                    raise model.ModelError("unknown_joint", location, f"No joint named {name!r}")
                result[name] = _coordinate(value, self._joints[name]["limits"], location)
        return result

    def _world(self, pose: dict, *, order=None) -> dict[str, Frame]:
        world, residuals = {}, {}
        identity = Frame.identity()
        for name in self._order if order is None else order:
            parent = self._nodes[name].get("parent")
            try:
                world[name], residuals[name] = _compose(
                    world.get(parent, identity),
                    residuals.get(parent, identity.origin),
                    self._local[name],
                    self._joints.get(name),
                    pose.get(name, 0.0),
                )
            except (ArithmeticError, model.ModelError) as exc:
                raise KernelError(
                    "placement_failed", f"Unrepresentable frame for {name!r}"
                ) from exc
        return world

    def frames(self, positions: dict | None = None) -> dict[str, Frame]:
        """Return part-to-world maps at one absolute pose."""
        return self._world(self.positions(positions))

    def summary(self, positions: dict | None = None) -> dict:
        """Report the structural joint count, part occurrences and current world frames."""
        pose = self.positions(positions)
        frames = self._world(pose)
        nodes = self.instances
        for name, node in nodes.items():
            node["frame"] = frames[name].to_dict()
            if name in pose:
                node["joint"]["value"] = pose[name]
        return {
            "assembly_id": self._assembly_id,
            "positions": pose,
            "dof": len(self._joints),
            "bom": deepcopy(self._bom),
            "instances": list(nodes.values()),
        }

    def _instance(self, name: str) -> dict:
        model._name(name, "instance")
        if name not in self._nodes:
            raise model.ModelError("unknown_instance", "instance", f"No instance named {name!r}")
        return self._nodes[name]

    def _shape_at(self, instance_id: str, positions: dict | None = None):
        """Return an independent placed shape for internal geometry queries."""
        from ._placement import place

        part = self._parts[self._instance(instance_id)["part"]]
        # A narrow-phase measurement may query two occurrences in a large scene.
        # Compose only their ancestors, keeping the same rounding residuals.
        chain = reversed(self._chain(instance_id))
        frame = self._world(self.positions(positions), order=chain)[instance_id]
        return place(part._shape, frame.to_dict())

    def _ball(self, part: str) -> tuple[tuple, float]:
        """Enclose the local solid in a ball from its exact-geometry bounding box."""
        if part not in self._balls:
            from ._surfaces import bounds

            box = bounds(self._parts[part]._shape)
            low, high = box["min"], box["max"]
            center = tuple(a / 2 + b / 2 for a, b in zip(low, high, strict=True))
            radius = math.hypot(
                *(max(c - a, b - c) for a, b, c in zip(low, high, center, strict=True))
            )
            self._balls[part] = center, radius
        return self._balls[part]

    def _chain(self, instance_id: str) -> list[str]:
        chain = []
        name = instance_id
        while name is not None:
            chain.append(name)
            name = self._nodes[name].get("parent")
        return chain

    def _roundoff(self, chain: list[str], a: dict, b: dict) -> float:
        """Reserve space for position rounding even if large offsets cancel."""
        center, radius = self._ball(self._nodes[chain[0]]["part"])
        extent = max(1.0, math.hypot(*center) + radius)
        angle_noise = 0.0
        for n in chain:
            extent += math.hypot(*self._local[n].origin)
            if n in self._joints:
                size = max(abs(a[n]), abs(b[n]))
                if self._joints[n]["type"] == "prismatic":
                    extent += size
                else:
                    extent += 2 * math.hypot(*self._joints[n]["pivot"])
                    if a[n] != b[n]:
                        angle_noise += math.radians(math.ulp(size))
        padding = 16 * (len(chain) * math.ulp(extent) + angle_noise * extent)
        if not math.isfinite(padding):
            raise KernelError("motion_bound_failed", "Unrepresentable placement precision")
        return padding

    def _pose_noise(self, instance_id: str, pose: dict) -> float:
        return self._roundoff(self._chain(instance_id), pose, pose)

    def motion_bound(self, instance_id: str, start: dict, end: dict) -> float:
        """Bound point displacement in mm between *any* two poses of a linear interval."""
        node = self._instance(instance_id)
        a = self.positions(model._object(start, "start"), "start")
        b = self.positions(model._object(end, "end"), "end")
        chain = self._chain(instance_id)
        travel = {n: abs(b[n] - a[n]) for n in chain if n in a and b[n] != a[n]}
        if not travel:
            return 0.0
        try:
            padding = self._roundoff(chain, a, b)
            if all(self._joints[n]["type"] == "prismatic" for n in travel):
                distance = math.fsum(travel.values())
            else:
                center, radius = self._ball(node["part"])
                distance = 0.0
                for name in chain:
                    center = self._local[name].point(center)
                    if name not in self._joints:
                        continue
                    joint = self._joints[name]
                    delta = travel.get(name, 0.0)
                    # Transport an enclosing ball up the chain at each midpoint.
                    # It must contain the complete motion of all descendants.
                    if joint["type"] == "prismatic":
                        distance += delta
                        radius += delta / 2
                    else:
                        offset = tuple(c - p for c, p in zip(center, joint["pivot"], strict=True))
                        radial = math.hypot(*_cross(offset, joint["axis"]))
                        arc = math.radians(delta)
                        distance += (radial + radius) * min(arc, 2.0)
                        radius += radial * min(arc / 2, 2.0)
                    center = _motion(joint, a[name] / 2 + b[name] / 2).point(center)
            distance += padding
        except (ArithmeticError, model.ModelError) as exc:
            raise KernelError("motion_bound_failed", "Unrepresentable motion bound") from exc
        if not math.isfinite(distance):
            raise KernelError("motion_bound_failed", "Expected a finite motion bound")
        return distance
