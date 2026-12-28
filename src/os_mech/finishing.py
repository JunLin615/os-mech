"""Resolve finishing dimensions and physical landmarks without loading the kernel."""

from . import interfaces, model


def resolve_feature(obj: dict, path: str, params: dict) -> dict:
    """Return the operation-specific fields of a shell, fillet or chamfer."""
    op = obj["op"]
    if op == "shell":
        key, amount = "openings", "thickness"
    elif op in ("fillet", "chamfer"):
        key, amount = "edges", "radius" if op == "fillet" else "distance"
    else:
        raise model.ModelError("unsupported_op", f"{path}.op", "Unsupported finishing operation")

    size = model._number(obj[amount], f"{path}.{amount}", params, positive=True)
    landmarks = []
    for index, raw in enumerate(model._array(obj[key], f"{path}.{key}")):
        location = f"{path}.{key}[{index}]"
        if op == "shell":
            face = interfaces.resolve_selector(raw, location, params)
            if face["type"] != "plane":
                raise model.ModelError(
                    "unsupported_surface", f"{location}.type", "Expected a planar opening"
                )
            landmarks.append(face)
        else:
            landmarks.append(model._vector(raw, location, params, 3))
    return {key: landmarks, amount: size}
