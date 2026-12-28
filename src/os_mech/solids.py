"""Composing features, tool arrays and explicitly named bodies in a shared design."""

from copy import deepcopy
from math import hypot

OPERATIONS = {
    "sphere": ("center", "radius"),
    "cone": ("origin", "radii", "height"),
    "mirror": ("source", "point", "normal"),
    "scale": ("source", "center", "factor"),
    "combine": ("source", "mode", "tools"),
    "pattern": ("source", "mode", "tool", "placements"),
    "fragment": ("source", "mode", "tools", "point"),
}


def dependencies(node: dict) -> dict[str, str]:
    """All geometric inputs, retaining every edge role for cache identity."""
    edges = {k: node[k] for k in ("source", "left", "right", "tool") if k in node}
    if node["op"] in {"combine", "fragment"}:
        edges.update((f"tools[{i}]", key) for i, key in enumerate(node["tools"]))
    return edges


def resolve_feature(obj: dict, path: str, params: dict, seen: set, frames: dict) -> dict:
    from . import model

    op = obj["op"]
    result = {}
    for key in OPERATIONS[op]:
        raw, loc = obj[key], f"{path}.{key}"
        if key in ("source", "tool"):
            value = model._reference(raw, loc, seen)
        elif key in ("origin", "center", "point", "normal"):
            value = model._vector(raw, loc, params, 3)
            if key == "normal" and abs(hypot(*value) - 1) > 1e-9:
                raise model.ModelError("invalid_axis", loc, "Expected a unit plane normal")
        elif key == "radii":
            value = model._vector(raw, loc, params, 2)
            if min(value) < 0 or value[0] == value[1]:
                raise model.ModelError("invalid_cone", loc, "Use two unequal nonnegative radii")
        elif key == "mode":
            if raw not in ("cut", "fuse", "common"):
                raise model.ModelError("unsupported_op", loc, "Expected cut, fuse or common")
            value = raw
        elif key == "tools":
            value = [
                model._reference(v, f"{loc}[{i}]", seen)
                for i, v in enumerate(model._array(raw, loc))
            ]
            if len(set(value)) != len(value):
                raise model.ModelError("duplicate_tool", loc, "Supply each tool once")
        elif key == "placements":
            value = [
                model._placement(v, f"{loc}[{i}]", params, frames)
                for i, v in enumerate(model._array(raw, loc))
            ]
        else:
            value = model._number(raw, loc, params, positive=True)
        result[key] = value
    if result.get("source") in result.get("tools", ()):
        raise model.ModelError("recursive_tool", path, "A tool cannot be its own stock")
    return result


def array_frames(
    count: int, *, step=(0, 0, 0), axis=(0, 0, 1), angle_deg=0, pivot=(0, 0, 0)
) -> list[dict]:
    """Generate linear, radial or screw arrays, including the initial pose."""
    from . import model
    from .frames import Frame, _triple

    count = model._scalar(count, "count")
    if type(count) is not int or not 1 <= count <= 100_000:
        raise model.ModelError("invalid_count", "count", "Expected 1 to 100000 placements")
    delta = _triple(step, "step")
    pivot = _triple(pivot, "pivot")
    angle = model._literal(angle_deg, "angle_deg")
    result = []
    for i in range(count):
        rotation = Frame.axis_angle(axis, angle * i)
        target = rotation.direction(pivot)
        shift = [i * d + (p - q) for d, p, q in zip(delta, pivot, target, strict=True)]
        result.append(Frame(tuple(shift), rotation.x, rotation.z).to_dict())
    return result


def _outputs(doc, outputs):
    from . import model

    choices = model._object(outputs, "outputs")
    if not choices:
        raise model.ModelError("missing_body", "outputs", "Name at least one output body")
    names = {f["id"] for f in doc["features"]}
    return {
        model._name(label, "outputs"): model._reference(key, "outputs." + label, names)
        for label, key in choices.items()
    }


def build_bodies(design: dict, outputs: dict, *, overrides=None) -> dict:
    """Evaluate one history once and expose independent named solids, including intermediates."""
    from . import _cache, _kernel, engine, model

    doc = model.resolve(design, overrides)
    choices = _outputs(doc, outputs)
    shapes = {}
    for f in doc["features"]:
        shapes[f["id"]] = _kernel._evaluate(f, shapes)
    bodies = {}
    for label, key in choices.items():
        resolved = {**doc, "result": key}
        if key != doc["result"]:
            resolved.pop("datums", None)
        shape = _cache.copy_shape(shapes[key], key)
        bodies[label] = engine.Part(shape, deepcopy(resolved), _kernel.volume(shape))
    return bodies


def body_assembly(design: dict, outputs: dict, *, overrides=None) -> dict:
    """Lift selected outputs into independent editable definitions at their built poses."""
    from . import model

    doc = model.resolve(design, overrides)
    choices = _outputs(doc, outputs)
    source = model.normalize_numbers(design)
    if overrides:
        source["parameters"].update(model.normalize_numbers(overrides, "overrides"))
    parts = {}
    instances = []
    for label, key in choices.items():
        instances.append({"id": label, "part": key})
        if key in parts:
            continue
        part = deepcopy(source)
        if part["result"] != key:
            part.pop("datums", None)
        part["result"] = key
        keep = {key}
        for node in reversed(doc["features"]):
            if node["id"] in keep:
                keep.update(dependencies(node).values())
        part["features"] = [node for node in part["features"] if node["id"] in keep]
        parts[key] = part
    return {"schema": "os-mech/assembly/1", "units": "mm", "parts": parts, "instances": instances}
