"""Finite directed material measurements and criteria on one assembly pose."""

from __future__ import annotations

from . import model, probes
from .assembly import Assembly

REQUEST_SCHEMA = "os-mech/interval-analysis/1"
REPORT_SCHEMA = "os-mech/interval-report/1"
LIMITS = {"segments": 1024, "instances": 256, "groups": 128, "checks": 256, "evaluations": 65536}
_SINGLE = ("span_count", "total_mm", "continuous_mm", "shortest_mm", "start_mm", "end_mm")
_MULTIPLE = ("union_mm", "union_continuous_mm", "common_mm", "common_continuous_mm")
METRICS = (*_SINGLE, *_MULTIPLE, "gap_mm", "ordered")


def _limit(key, count, path):
    if count > LIMITS[key]:
        raise model.ModelError("interval_limit", path, f"At most {LIMITS[key]} {key}")


def _members(values, path, available):
    names = probes._names(values, path)
    for i, name in enumerate(names):
        if name not in available:
            raise model.ModelError(
                "unknown_instance", f"{path}[{i}]", f"No selected instance named {name!r}"
            )
    return names


def _groups(request, instances, scene):
    groups = model._object(request.get("groups", {}), "request.groups")
    _limit("groups", len(groups), "request.groups")
    for name, members in groups.items():
        path = f"request.groups.{name}"
        model._name(name, path)
        if name in scene._nodes:
            raise model.ModelError("duplicate_id", path, "A group cannot shadow an instance")
        _members(members, path, instances)
    return groups


def _targets(check, metric, path, layers):
    targets = model._array(check["targets"], path)
    if (
        (metric in _SINGLE and len(targets) != 1)
        or (metric in _MULTIPLE and len(targets) < 2)
        or (metric == "gap_mm" and len(targets) != 2)
    ):
        raise model.ModelError("invalid_targets", path, f"Wrong target count for {metric!r}")
    seen, owners = {}, {}
    for i, target in enumerate(targets):
        loc = f"{path}[{i}]"
        index = None
        if type(target) is dict and metric != "ordered":
            model._fields(target, loc, ("id", "span"))
            index = target["span"]
            if type(index) is not int or index < 0:
                raise model.ModelError(
                    "invalid_index", loc + ".span", "Expected a zero-based index"
                )
            target = target["id"]
            loc += ".id"
        name = model._name(target, loc)
        if name not in layers:
            raise model.ModelError("unknown_layer", loc, f"No selected layer named {name!r}")
        indices = seen.setdefault(name, set())
        if metric != "ordered":
            if index in indices:
                raise model.ModelError("duplicate_id", loc, "Duplicate layer and span")
            if indices and (index is None or None in indices):
                raise model.ModelError("overlapping_targets", loc, "Layer includes this span")
        indices.add(index)
        # A shared member would supply its own overlap or appear twice in a stack.
        for member in layers[name]:
            if not metric.startswith("union") and owners.setdefault(member, name) != name:
                raise model.ModelError("overlapping_targets", loc, f"Repeated member {member!r}")


def _bounds(check, metric, path):
    for key in ("minimum", "maximum"):
        if key not in check:
            continue
        value = model.finite_number(check[key], f"{path}.{key}")
        if (metric == "span_count" and type(check[key]) is not int) or (
            metric != "gap_mm" and value < 0
        ):
            raise model.ModelError("invalid_limits", f"{path}.{key}", "Invalid metric bound")
    if "minimum" in check and "maximum" in check and check["minimum"] > check["maximum"]:
        raise model.ModelError("invalid_limits", path, "Minimum exceeds maximum")


def _validate_checks(request, paths, instances, groups):
    checks = model._array(request.get("checks", []), "request.checks", allow_empty=True)
    _limit("checks", len(checks), "request.checks")
    layers = {**{name: [name] for name in instances}, **groups}
    evaluations = len(paths) * sum(map(len, layers.values()))
    _limit("evaluations", evaluations, "request.groups")
    seen = set()
    for i, raw in enumerate(checks):
        path = f"request.checks[{i}]"
        check = model._object(raw, path)
        metric = model._name(model._required(check, "metric", path), path + ".metric")
        if metric not in METRICS:
            raise model.ModelError(
                "invalid_metric", path + ".metric", f"Unsupported metric {metric!r}"
            )
        optional = ("segments",) if metric == "ordered" else ("segments", "minimum", "maximum")
        model._fields(check, path, ("id", "metric", "targets"), optional)
        seen.add(model._new_id(check, path, seen))
        segments = paths
        if "segments" in check:
            segments = probes._names(check["segments"], path + ".segments")
            for j, name in enumerate(segments):
                if name not in paths:
                    raise model.ModelError(
                        "unknown_segment", f"{path}.segments[{j}]", f"No segment named {name!r}"
                    )
        targets = model._array(check["targets"], path + ".targets")
        count = len(targets) + (len(instances) if metric == "ordered" else 0)
        evaluations += len(segments) * count
        _limit("evaluations", evaluations, path)
        _targets(check, metric, path + ".targets", layers)
        _bounds(check, metric, path)


def analyze_intervals(
    assembly: Assembly | dict, request: dict, *, positions: dict | None = None
) -> dict:
    """Measure directed material spans and check layer thickness, overlap, order and gaps."""
    from ._interval_precision import refine_paths
    from ._interval_reduce import reduce_report

    doc = model._document(
        model.normalize_numbers(request, "request"),
        "request",
        REQUEST_SCHEMA,
        ("segments",),
        ("source", "instances", "groups", "checks", "accelerate"),
    )
    if "source" in doc:
        model._name(doc["source"], "request.source")
    segments = model._array(doc["segments"], "request.segments")
    _limit("segments", len(segments), "request.segments")
    paths = probes._segment_paths(segments, "request.segments")
    accelerate = doc.get("accelerate", True)
    if type(accelerate) is not bool:
        raise model.ModelError("invalid_type", "request.accelerate", "Expected a boolean")
    scene = probes._assembly(assembly, accelerate)
    selected = doc.get("instances", list(scene._nodes))
    instances = _members(selected, "request.instances", scene._nodes)
    _limit("instances", len(instances), "request.instances")
    groups = _groups(doc, set(instances), scene)
    _validate_checks(doc, paths, instances, groups)
    omissions = {}
    probe = probes._segment_report(
        scene, segments, paths, instances, positions, accelerate, omissions=omissions
    )
    return reduce_report(
        probe, doc, omissions=omissions, refined=refine_paths(scene, probe, omissions)
    )
