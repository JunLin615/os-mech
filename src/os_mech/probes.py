"""Attribute finite world-space paths to the material of posed assembly instances."""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass
from itertools import pairwise

from . import engine, model
from ._probe_bounds import stock_for
from ._probe_intervals import MIN_SPAN, measure
from .assembly import Assembly
from .errors import KernelError
from .frames import Frame, _dot, _triple

_STATES = ("blocked", "unknown", "clear")


@dataclass
class _Path:
    name: str
    world: list[tuple]
    roundoff: list[float]


def _names(values, path: str) -> list[str]:
    result = []
    seen = set()
    for i, raw in enumerate(model._array(values, path)):
        name = model._name(raw, f"{path}[{i}]")
        if name in seen:
            raise model.ModelError("duplicate_id", f"{path}[{i}]", f"Duplicate ID {name!r}")
        result.append(name)
        seen.add(name)
    return result


def _path(name, vertices, frame, path) -> _Path:
    if len(vertices) < 2:
        raise model.ModelError("invalid_probe", path, "Expected at least two vertices")
    world = [frame.point(v) for v in vertices]
    roundoff = []
    for i, (a, b) in enumerate(pairwise(vertices)):
        length = math.dist(a, b)
        if not math.isfinite(length) or length <= MIN_SPAN:
            raise model.ModelError(
                "invalid_probe", path, f"Segment {i} must have finite length above {MIN_SPAN} mm"
            )
        # Include the original coordinates even if the frame cancels them.
        scale = max(map(abs, (*a, *b, *frame.origin, *world[i], *world[i + 1], length)))
        roundoff.append(64 * math.ulp(scale))
    return _Path(name, world, roundoff)


def _packet(packet) -> tuple[list[_Path], Frame]:
    doc = model._document(
        packet,
        "packet",
        "os-mech/polyline-set/1",
        ("source", "frame", "path_ids", "paths"),
        ("metadata",),
    )
    model._name(doc["source"], "packet.source")
    model._object(doc.get("metadata", {}), "packet.metadata")
    try:
        frame = Frame.from_dict(doc["frame"])
    except model.ModelError as exc:
        raise model.ModelError(exc.code, f"packet.{exc.path}", str(exc)) from exc
    manifest = _names(doc["path_ids"], "packet.path_ids")
    paths = {}
    for i, row in enumerate(model._array(doc["paths"], "packet.paths")):
        path = f"packet.paths[{i}]"
        model._fields(model._object(row, path), path, ("id", "vertices_mm"))
        name = model._new_id(row, path, paths.keys())
        path += ".vertices_mm"
        vertices = [
            _triple(v, f"{path}[{j}]") for j, v in enumerate(model._array(row["vertices_mm"], path))
        ]
        paths[name] = _path(name, vertices, frame, path)
    if set(manifest) != paths.keys():
        raise model.ModelError(
            "path_manifest", "packet.path_ids", "List all and only the supplied paths"
        )
    return [paths[name] for name in manifest], frame


def _assembly(assembly, accelerate) -> Assembly:
    if type(accelerate) is not bool:
        raise model.ModelError("invalid_type", "accelerate", "Expected a boolean")
    if isinstance(assembly, Assembly):
        return assembly
    return Assembly(model._object(assembly, "assembly"))


def _local(point, origin, axes):
    # Subtract the translation first to avoid rotating two large, almost
    # equal coordinates independently. The axes are the inverse rotation rows.
    delta = point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]
    return _dot(axes[0], delta), _dot(axes[1], delta), _dot(axes[2], delta)


def _separate(a, b, low, high):
    for i in (2, 0, 1):
        if (a[i] < low[i] and b[i] < low[i]) or (a[i] > high[i] and b[i] > high[i]):
            return True
    return False


def _coordinates(point):
    return list(point) if all(map(math.isfinite, point)) else None


def _scan(scene, pose, name, frame, paths, findings, accelerate, use_gauge, omissions):
    part = scene._nodes[name]["part"]
    reason = None
    pose_noise = 0
    try:
        stock = stock_for(scene, part)
        pose_noise = scene._pose_noise(name, pose)
        low = tuple(x - MIN_SPAN for x in stock.low)
        high = tuple(x + MIN_SPAN for x in stock.high)
    except KernelError as exc:
        reason = exc.code
    counts = Counter()
    axes = frame.x, frame.y, frame.z
    bore = None
    for path in paths:
        local = [_local(point, frame.origin, axes) for point in path.world]
        for i, (a, b) in enumerate(pairwise(local)):
            noise = path.roundoff[i] + pose_noise
            if reason or noise > engine.CONTACT_GUARD_MM or math.dist(a, b) <= MIN_SPAN + noise:
                event = {
                    "status": "unknown",
                    "reason": reason or "insufficient_precision",
                    "intervals": [],
                }
            elif accelerate and _separate(a, b, low, high):
                counts["box_culled"] += 1
                counts["clear"] += 1
                continue
            else:
                if use_gauge:
                    bore = stock.bore
                    if bore and bore.contains(a, b):
                        counts["bore_culled"] += 1
                        counts["clear"] += 1
                        continue
                counts["probed"] += 1
                omitted = [] if omissions is not None else None
                event = measure(stock, frame, a, b, noise, omitted=omitted)
                if event is None:
                    counts["clear"] += 1
                    continue
                if omitted:
                    omissions[(path.name, i, name)] = omitted
                if event.get("rechecked", event.get("reason")) == "endpoint_not_outside":
                    counts["rechecks"] += 1
            counts[event["status"]] += 1
            findings[path.name].append(
                {
                    "instance": name,
                    "part": part,
                    "segment": i,
                    "start_mm": list(path.world[i]),
                    "end_mm": list(path.world[i + 1]),
                    "local_start_mm": _coordinates(a),
                    "local_end_mm": _coordinates(b),
                    **event,
                }
            )
    return counts, bore


def _counts(counts):
    return {k: counts[k] for k in _STATES}


def _event_order(event):
    spans = event["intervals"]
    return event["segment"], spans[0]["start_mm"] if spans else -1, event["instance"]


def _report(
    scene, paths, instances, positions, accelerate, schema, input_id, *, omissions=None, **context
):
    pose = scene.positions(positions)
    frames = scene.frames(pose)
    pose_id = engine._identity({"assembly_id": scene._assembly_id, "positions": pose})
    settings = {
        "schema": schema,
        "units": "mm",
        "versions": engine._versions(),
        "assembly_id": scene._assembly_id,
        "pose_id": pose_id,
        "input_id": input_id,
        "instances": instances,
        "accelerate": accelerate,
        "minimum_span_mm": MIN_SPAN,
        **context,
    }
    findings = {path.name: [] for path in paths}
    segments = sum(len(path.world) - 1 for path in paths)
    # Avoid the cost of two solid/solid gauge checks for small requests.
    use_gauge = accelerate and segments >= 8
    counts, by_instance, bores = Counter(), {}, {}
    for name in instances:
        pairs, bore = _scan(
            scene, pose, name, frames[name], paths, findings, accelerate, use_gauge, omissions
        )
        counts.update(pairs)
        part = scene._nodes[name]["part"]
        by_instance[name] = {
            "part": part,
            "design_id": scene._parts[part].design_id,
            "frame": frames[name].to_dict(),
            "pairs": _counts(pairs),
        }
        if bore:
            bores[part] = bore.evidence()
    rows, by_path = [], Counter()
    for path in paths:
        events = sorted(findings[path.name], key=_event_order)
        status = "clear"
        if events:
            status = "blocked" if any(e["status"] == "blocked" for e in events) else "unknown"
        by_path[status] += 1
        rows.append(
            {"id": path.name, "segments": len(path.world) - 1, "status": status, "events": events}
        )
    return {
        **settings,
        "query_id": engine._identity(settings),
        "positions": pose,
        "status": next(k for k in _STATES if by_path[k]),
        "by_path": _counts(by_path),
        "coverage": {
            "scope": "finite_segments_only",
            "continuous_region": "unchecked",
            "convergence": "unchecked",
            "unresolved_pairs": counts["unknown"],
        },
        "paths": rows,
        "segments": segments,
        "by_instance": by_instance,
        "pairs": {
            "total": len(instances) * segments,
            **_counts(counts),
            **{k: counts[k] for k in ("box_culled", "bore_culled", "probed", "rechecks")},
        },
        "bore_bounds": bores,
        "scope": "Only the supplied finite centerlines against selected instances at this pose.",
    }


def check_paths(
    assembly: Assembly | dict,
    packet: dict,
    roles: dict,
    *,
    positions: dict | None = None,
    accelerate: bool = True,
) -> dict:
    """Check a polyline-set/1 packet against all explicitly designated obstacles."""
    packet = model.normalize_numbers(packet, "packet")
    paths, frame = _packet(packet)
    scene = _assembly(assembly, accelerate)
    roles = model._object(roles, "roles")
    if roles.keys() != scene._nodes.keys():
        raise model.ModelError(
            "instance_roles", "roles", "Classify every assembly instance exactly once"
        )
    for name, role in roles.items():
        if type(role) is not str or role not in ("obstacle", "optical", "reference"):
            raise model.ModelError(
                "invalid_role", f"roles.{name}", "Expected obstacle, optical or reference"
            )
    instances = sorted(name for name in roles if roles[name] == "obstacle")
    if not instances:
        raise model.ModelError("instance_roles", "roles", "Expected at least one obstacle")
    return _report(
        scene,
        paths,
        instances,
        positions,
        accelerate,
        "os-mech/path-report/1",
        engine._identity(packet),
        source=packet["source"],
        frame=frame.to_dict(),
        roles=roles.copy(),
    )


def _segment_paths(segments, prefix="segments"):
    frame = Frame.identity()
    paths = {}
    for i, row in enumerate(model._array(segments, prefix)):
        path = f"{prefix}[{i}]"
        model._fields(model._object(row, path), path, ("id", "start_mm", "end_mm"))
        name = model._new_id(row, path, paths.keys())
        vertices = [_triple(row[k], f"{path}.{k}") for k in ("start_mm", "end_mm")]
        paths[name] = _path(name, vertices, frame, path)
    return paths


def _segment_report(scene, segments, paths, selected, positions, accelerate, *, omissions=None):
    return _report(
        scene,
        list(paths.values()),
        sorted(selected),
        positions,
        accelerate,
        "os-mech/probe-report/1",
        engine._identity(segments),
        omissions=omissions,
    )


def probe_segments(
    assembly: Assembly | dict,
    segments: list,
    *,
    instances: list[str] | None = None,
    positions: dict | None = None,
    accelerate: bool = True,
) -> dict:
    """Probe named world-space segments against all or selected occurrences."""
    segments = model.normalize_numbers(segments, "segments")
    paths = _segment_paths(segments)
    scene = _assembly(assembly, accelerate)
    selected = list(scene._nodes) if instances is None else _names(instances, "instances")
    for i, name in enumerate(selected):
        if name not in scene._nodes:
            raise model.ModelError(
                "unknown_instance", f"instances[{i}]", f"No instance named {name!r}"
            )
    return _segment_report(scene, segments, paths, selected, positions, accelerate)
