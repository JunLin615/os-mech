"""Neutral world-space meshes and revision-checked picks on exact geometry."""

import math

from . import model
from .assembly import Assembly
from .engine import Part, _identity, _versions
from .frames import Frame

_SCHEMA = "os-mech/observation/1"


def _controls(deflection_mm, angle_deg, path=""):
    linear = model._child(path, "deflection_mm")
    angular = model._child(path, "angle_deg")
    deflection = model._literal(deflection_mm, linear)
    angle = model._literal(angle_deg, angular)
    if deflection < 1e-7:
        raise model.ModelError("invalid_number", linear, "Expected at least 1e-7 mm")
    if math.radians(angle) <= 1e-12 or angle > 180:
        raise model.ModelError(
            "invalid_number", angular, "Expected at most 180 degrees and more than 1e-12 radians"
        )
    return {"deflection_mm": deflection, "angle_deg": angle}


def _source(subject, positions):
    if isinstance(subject, Part):
        if positions is not None:
            raise model.ModelError("invalid_type", "positions", "A single part has no joint pose")
        return (
            {
                "subject": "part",
                "design_id": subject.design_id,
                "assembly_id": None,
                "pose_id": None,
                "positions": {},
            },
            [(None, None, [], Frame.identity().to_dict(), subject)],
        )
    if not isinstance(subject, Assembly):
        raise model.ModelError("invalid_type", "subject", "Expected a Part or Assembly")

    summary = subject.summary(positions)
    pose = {"assembly_id": summary["assembly_id"], "positions": summary["positions"]}
    source = {"subject": "assembly", "design_id": None, **pose, "pose_id": _identity(pose)}
    parts = subject.parts
    parents = {item["id"]: item.get("parent") for item in summary["instances"]}
    instances = []
    for item in summary["instances"]:
        name, part = item["id"], item["part"]
        path = [name]
        while parents[path[-1]] is not None:
            path.append(parents[path[-1]])
        instances.append((name, part, path[::-1], item["frame"], parts[part]))
    return source, instances


def _generate(source, instances, controls):
    from . import _mesh

    records, faces = [], {}
    for name, part_name, path, frame, part in instances:
        mesh, faces[name] = _mesh.triangulate(part._shape, frame, **controls)
        records.append(
            {
                "id": name,
                "part": part_name,
                "instance_path": path,
                "design_id": part.design_id,
                "frame": frame,
                **mesh,
            }
        )
    packet = {
        "schema": _SCHEMA,
        "units": "mm",
        "versions": _versions(),
        "coordinates": "world",
        "winding": "ccw_outward",
        **source,
        **controls,
        "instances": records,
    }
    return {**packet, "observation_id": _identity(packet)}, faces


def observe(
    subject: Part | Assembly,
    *,
    positions: dict | None = None,
    deflection_mm: float = 0.05,
    angle_deg: float = 15.0,
) -> dict:
    """Return a neutral JSON packet. All indices are local to one instance in this packet."""
    controls = _controls(deflection_mm, angle_deg)
    packet, _ = _generate(*_source(subject, positions), controls)
    return packet


def _weights(value):
    raw = model._array(value, "weights")
    if len(raw) != 3:
        raise model.ModelError("invalid_weights", "weights", "Expected three barycentric weights")
    numbers = [model._literal(w, f"weights[{i}]") for i, w in enumerate(raw)]
    if any(w < 0 or w > 1 for w in numbers) or abs(math.fsum(numbers) - 1) > 1e-12:
        raise model.ModelError(
            "invalid_weights", "weights", "Expected weights in [0,1] summing to 1"
        )
    total = math.fsum(numbers)
    return [w / total for w in numbers]


def _verify(packet, source):
    raw = model._object(packet, "packet").copy()
    if raw.get("schema") != _SCHEMA:
        raise model.ModelError("unsupported_schema", "packet.schema", f"Expected {_SCHEMA!r}")
    claimed = model._required(raw, "observation_id", "packet")
    del raw["observation_id"]
    try:
        raw = model.normalize_numbers(raw, "packet")
        actual = _identity(raw)
    except (TypeError, ValueError, OverflowError, RecursionError) as exc:
        raise model.ModelError(
            "invalid_observation", "packet", "Expected finite JSON data"
        ) from exc
    if type(claimed) is not str or claimed != actual:
        raise model.ModelError("invalid_observation", "packet", "Observation content has changed")
    if any(raw.get(key) != value for key, value in {**source, "versions": _versions()}.items()):
        raise model.ModelError(
            "stale_observation", "packet", "Revision, pose or backend changed. Refresh observation"
        )
    controls = _controls(
        model._required(raw, "deflection_mm", "packet"),
        model._required(raw, "angle_deg", "packet"),
        "packet",
    )
    return claimed, controls


def pick(
    subject: Part | Assembly,
    packet: dict,
    *,
    instance: str | None,
    triangle: int,
    weights: list | tuple,
    positions: dict | None = None,
) -> dict:
    """Recreate the packet and project a barycentric location onto its actual trimmed face."""
    source, instances = _source(subject, positions)
    claimed, controls = _verify(packet, source)
    if isinstance(subject, Assembly):
        model._name(instance, "instance")
    elif instance is not None:
        raise model.ModelError("unknown_instance", "instance", "A single part requires null")
    if instance not in {row[0] for row in instances}:
        raise model.ModelError("unknown_instance", "instance", "Expected a current instance ID")
    triangle = model._scalar(triangle, "triangle")
    if type(triangle) is not int or triangle < 0:
        raise model.ModelError(
            "invalid_triangle", "triangle", "Expected a zero-based triangle index"
        )
    weights = _weights(weights)

    # Rebuild even when the supplied content ID checks out. An external caller
    # can edit the mesh, its face mapping and the digest together.
    current, faces = _generate(source, instances, controls)
    if current["observation_id"] != claimed:
        raise model.ModelError(
            "stale_observation",
            "packet",
            "Mesh or face correspondence changed. Refresh observation",
        )
    item = next(row for row in current["instances"] if row["id"] == instance)
    if triangle >= len(item["triangles"]):
        raise model.ModelError("invalid_triangle", "triangle", "Triangle index out of range")
    from . import _mesh

    return {
        "schema": "os-mech/pick/1",
        "units": "mm",
        "observation_id": claimed,
        "instance": instance,
        "triangle": triangle,
        "weights": weights,
        "face": item["triangle_faces"][triangle],
        **_mesh.project(item, faces[instance], triangle, weights),
    }
