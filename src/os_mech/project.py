"""Resolve a single source graph into replayable designs and assemblies."""

from copy import deepcopy

from . import engine, model
from .assembly import Assembly
from .errors import KernelError
from .parameters import dependencies, resolve_parameters
from .solids import dependencies as operands

PROJECT = "os-mech/project/1"
DESIGN = "os-mech/design/1"
ASSEMBLY = "os-mech/assembly/1"
AUDIT = "os-mech/audit/1"


def _bind(value, params, profiles, path, depth=0):
    if depth > 128:
        raise model.ModelError("nested_document", path, "Nested object limit exceeded")
    if type(value) is dict:
        for key, table, label in (("$", params, "parameter"), ("$profile", profiles, "profile")):
            if set(value) == {key}:
                ref = model._name(value[key], path)
                if ref not in table:
                    raise model.ModelError(
                        "unknown_" + label, path, f"Unknown project {label} {ref!r}"
                    )
                return deepcopy(table[ref])
        return {
            k: _bind(v, params, profiles, f"{path}.{k}", depth + 1)
            for k, v in model._object(value, path).items()
        }
    if type(value) in (list, tuple):
        return [_bind(v, params, profiles, f"{path}[{i}]", depth + 1) for i, v in enumerate(value)]
    if type(value) in (int, float):
        model._literal(value, path)
    elif value is not None and type(value) not in (bool, str):
        raise model.ModelError("invalid_type", path, "Expected a JSON value")
    return value


def _sketches(raw, values):
    profiles, provenance = {}, {}
    for name, sketch in model._object(raw, "sketches").items():
        from .sketch import solve_sketch

        key = model._name(name, "sketches")
        path = "sketches." + key
        bound = model._object(_bind(sketch, values, {}, path), path)
        if type(bound.get("search_branches", True)) is not bool:
            raise model.ModelError("invalid_type", path + ".search_branches", "Expected a Boolean")
        # A seed-local solution is useful for exploration, but cannot justify
        # binding a profile. Always probe for alternative branches at this gate.
        report = solve_sketch({**bound, "search_branches": True})
        if not report["solved"] or report["ambiguous"] or report["dof"] != 0:
            raise model.ModelError(
                "unresolved_sketch",
                path,
                "Expected a unique fully constrained profile. Inspect solve_sketch diagnostics",
            )
        if not report.get("profile"):
            raise model.ModelError("missing_profile", path, "Expected a closed sketch profile")
        profiles[key] = report["profile"]
        provenance[key] = engine._identity(report)
    return profiles, provenance


def compile_project(document: dict, *, overrides=None) -> dict:
    """Expand shared expressions and solved profiles once. Preserve local parameters."""
    item = model._document(document, "", PROJECT, ("parameters", "model"), ("sketches",))
    item = model.normalize_numbers(item)
    raw = model._object(item["model"], "model")
    if raw.get("schema") not in (DESIGN, ASSEMBLY):
        raise model.ModelError("unsupported_schema", "model.schema", "Expected part or assembly")
    values = resolve_parameters(item["parameters"], overrides)
    profiles, solved = _sketches(item.get("sketches", {}), values)
    bound = _bind(raw, values, profiles, "model")
    context = {
        "project_id": engine._identity(item),
        "parameters": values,
        "sketches": solved,
        "document_id": engine._identity(bound),
    }
    return {
        "schema": "os-mech/compiled/1",
        "units": "mm",
        "document": bound,
        "context": {**context, "revision_id": engine._identity(context)},
    }


def materialize(document: dict, overrides=None) -> tuple[dict, dict]:
    item = model._object(document, "document")
    schema = item.get("schema")
    if schema == PROJECT:
        built = compile_project(item, overrides=overrides)
        return built["document"], built["context"]
    if schema == ASSEMBLY:
        if overrides is not None and model._object(overrides, "overrides"):
            raise model.ModelError(
                "unknown_parameter", "overrides", "Use a project for shared drives"
            )
    elif schema == DESIGN:
        if overrides is not None:
            resolve_parameters(item.get("parameters", {}), overrides)
            if overrides:
                item = {**item, "parameters": {**item["parameters"], **overrides}}
    else:
        raise model.ModelError(
            "unsupported_schema", "document.schema", "Expected a project, part or assembly"
        )
    return model.normalize_numbers(item), {}


def instantiate(document: dict, *, overrides=None):
    """Build a Part or Assembly from any of the three supported source schemas."""
    concrete, _ = materialize(document, overrides)
    return Assembly(concrete) if concrete["schema"] == ASSEMBLY else engine.build(concrete)


def evaluate(document: dict, requirements: dict | None = None, *, overrides=None, positions=None):
    """One evaluation entry for normal checks, auditing, studies and team edits."""
    _, report = _evaluate_source(document, requirements, overrides=overrides, positions=positions)
    return report


def _evaluate_source(document, requirements, *, overrides, positions, builder=None):
    concrete, info = materialize(document, overrides)
    if builder is None:
        subject = Assembly(concrete) if concrete["schema"] == ASSEMBLY else engine.build(concrete)
    else:
        subject = builder(concrete)
    if (
        requirements is not None
        and model._object(requirements, "requirements").get("schema") == AUDIT
    ):
        from .audit import audit

        report = audit(subject, requirements, positions=positions)
    elif concrete["schema"] == ASSEMBLY:
        report = subject.report(requirements, positions=positions)
    else:
        if positions is not None and model._object(positions, "positions"):
            raise model.ModelError("unknown_joint", "positions", "A part has no joints")
        report = subject.report(requirements)
    if info:
        report["project"] = info
    return subject, report


def attempt(document: dict, requirements=None, *, overrides=None, positions=None) -> dict:
    """Report candidate-specific failures explicitly, preserving the failing input location."""
    try:
        return evaluate(document, requirements, overrides=overrides, positions=positions)
    except model.ModelError as exc:
        return {
            "status": "error",
            "error": {"code": exc.code, "path": exc.path, "message": str(exc)},
        }
    except KernelError as exc:
        return {
            "status": "unknown",
            "error": {"code": exc.code, "feature": exc.feature, "message": str(exc)},
        }


def _refs(value, names):
    if isinstance(value, dict):
        if set(value) == {"$"}:
            return {value["$"]}
        if set(value) == {"$profile"}:
            return names.get(("sketch", value["$profile"]), set())
        return set().union(*(_refs(v, names) for v in value.values()))
    if isinstance(value, (list, tuple)):
        return set().union(*(_refs(v, names) for v in value))
    if isinstance(value, str) and value.startswith("$"):
        return names.get(value[1:], set())
    return set()


def _lineage(raw, global_names, prefix, assembly):
    local = {}
    params = raw.get("parameters", {})
    for name in params:
        if assembly or global_names is not None:
            local[name] = _refs(params[name], {})
        else:
            local[name] = {name}
    # All definitions are validated before tracing. This fixed point accounts for
    # formula references in either order, including local parameters bound to drives.
    for _ in range(len(params)):
        changed = False
        for name, expr in params.items():
            discovered = _refs(expr, local)
            if not discovered <= local[name]:
                local[name].update(discovered)
                changed = True
        if not changed:
            break
    names = {**(global_names or {}), **local}
    frames = {key: _refs(definition, names) for key, definition in raw.get("frames", {}).items()}
    feature_inputs, rows = {}, []
    for node in raw["features"]:
        inputs = _refs(node, names).copy()
        if isinstance(node.get("frame"), str):
            inputs.update(frames[node["frame"]])
        if node["op"] == "pattern":
            for placement in node["placements"]:
                if type(placement) is str:
                    inputs.update(frames[placement])
        for ref in operands(node).values():
            inputs.update(feature_inputs[ref])
        feature_inputs[node["id"]] = inputs
        rows.append(
            {
                "part": prefix,
                "feature": node["id"],
                "operands": operands(node),
                "parameters": sorted(inputs),
            }
        )
    return rows


def explain(document: dict) -> dict:
    """List structural influence, including unchanged values and upstream formula inputs."""
    concrete, context = materialize(document)
    raw = document["model"] if context else document
    values = context.get("parameters") if context else resolve_parameters(raw.get("parameters", {}))
    graph = dependencies(document.get("parameters", {}))
    globals_ = None
    if context:
        globals_ = {("sketch", k): _refs(v, {}) for k, v in document.get("sketches", {}).items()}
    assembly = concrete["schema"] == ASSEMBLY
    if assembly:
        scene = Assembly(concrete)
        pieces = raw["parts"].items()
    else:
        model.resolve(concrete)
        pieces = [(None, raw)]
    features = [row for key, part in pieces for row in _lineage(part, globals_, key, assembly)]
    instances = {}
    if assembly:
        by_id = {node["id"]: node for node in raw["instances"]}
        for name in scene._order:
            node = by_id[name]
            inputs = _refs(node, {})
            if "parent" in node:
                inputs.update(instances[node["parent"]])
            instances[name] = sorted(inputs)
    for row in features:
        row["parameters"] = sorted(
            set(row["parameters"]).union(*(graph[p] for p in row["parameters"] if p in graph))
        )
    for key, refs in instances.items():
        instances[key] = sorted(set(refs).union(*(graph[p] for p in refs if p in graph)))
    definitions = concrete["parts"] if assembly else {"part": concrete}
    locals_ = {}
    for key, part in definitions.items():
        if not part.get("parameters"):
            continue
        locals_[key] = {
            "parameters": resolve_parameters(part["parameters"]),
            "upstream": dependencies(part["parameters"]),
            "features": _lineage(part, None, key, False),
        }
    return {
        "schema": "os-mech/influence/1",
        "locals": locals_,
        "status": "ok",
        "document_id": context["project_id"] if context else engine._identity(concrete),
        "parameters": values,
        "upstream": graph,
        "features": features,
        "placements": instances,
        "adjustable": sorted(
            k for k, v in document.get("parameters", {}).items() if type(v) is not dict
        ),
    }
