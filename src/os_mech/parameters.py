"""Finite, declarative parameter expressions and their dependency graph."""

import math
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from operator import neg, sub, truediv

from . import model


def _trig(op: str, value: float) -> float:
    angle = math.remainder(value, 360.0)
    if angle % 90 == 0:
        cosine, sine = ((1, 0), (0, 1), (-1, 0), (0, -1))[int(angle / 90) % 4]
        if op == "tan":
            return sine / cosine
        return sine if op == "sin" else cosine
    return getattr(math, op)(math.radians(angle))


def _atan2(y: float, x: float) -> float:
    if x == y == 0:
        raise ValueError("The zero vector has no direction")
    return math.degrees(math.atan2(y, x))


# (minimum arity, maximum arity or None, evaluator). Arguments are always floats.
_OPERATORS: dict[str, tuple[int, int | None, Callable[..., float]]] = {
    "add": (2, None, lambda *values: math.fsum(values)),
    "mul": (2, None, lambda *values: math.prod(values)),
    "sub": (2, 2, sub),
    "div": (2, 2, truediv),
    "pow": (2, 2, math.pow),
    "min": (2, None, min),
    "max": (2, None, max),
    "hypot": (2, None, math.hypot),
    "neg": (1, 1, neg),
    "abs": (1, 1, abs),
    "sqrt": (1, 1, math.sqrt),
    "sin": (1, 1, lambda x: _trig("sin", x)),
    "cos": (1, 1, lambda x: _trig("cos", x)),
    "tan": (1, 1, lambda x: _trig("tan", x)),
    "asin": (1, 1, lambda x: math.degrees(math.asin(x))),
    "acos": (1, 1, lambda x: math.degrees(math.acos(x))),
    "atan": (1, 1, lambda x: math.degrees(math.atan(x))),
    "atan2": (2, 2, _atan2),
}


@dataclass(frozen=True, slots=True)
class _Expression:
    op: str
    args: tuple
    path: str

    def evaluate(self, values: dict[str, float]) -> float:
        args = []
        for arg in self.args:
            if isinstance(arg, _Expression):
                arg = arg.evaluate(values)
            elif isinstance(arg, str):
                arg = values[arg]
            args.append(arg)
        try:
            value = _OPERATORS[self.op][2](*args)
        except (ArithmeticError, ValueError) as exc:
            raise model.ModelError(
                "expression_domain", self.path, f"Undefined or unrepresentable {self.op!r} result"
            ) from exc
        return model._literal(value, self.path)


def _parse(raw: dict, refs: dict[str, str], path: str, depth: int = 1) -> _Expression:
    # Limit the depth of a single expression, independent of the number of
    # interdependent parameters. This also rejects circular Python containers.
    if depth > 64:
        raise model.ModelError("expression_depth", path, "Expression exceeds 64 levels")
    obj = model._object(raw, path)
    model._fields(obj, path, ("op", "args"))
    op = obj["op"]
    if type(op) is not str or op not in _OPERATORS:
        raise model.ModelError("unsupported_op", f"{path}.op", "Unsupported parameter operation")
    source = model._array(obj["args"], f"{path}.args")
    low, high, _ = _OPERATORS[op]
    if len(source) < low or high is not None and len(source) > high:
        count = str(low) if high is not None else f"at least {low}"
        raise model.ModelError("invalid_arity", f"{path}.args", f"{op} expects {count} arguments")
    args = []
    for i, arg in enumerate(source):
        location = f"{path}.args[{i}]"
        if type(arg) is dict:
            args.append(_parse(arg, refs, location, depth + 1))
        elif type(arg) is str and arg.startswith("$"):
            refs.setdefault(arg[1:], location)
            args.append(arg[1:])
        else:
            args.append(model._literal(arg, location))
    return _Expression(op, tuple(args), path)


def _order(edges: dict[str, dict[str, str]]) -> list[str]:
    """Visit prerequisites first, recording the exact input edge that closes a cycle."""
    done, order = set(), []
    for root in edges:
        if root in done:
            continue
        stack: list[tuple[str, Iterator[str]]] = [(root, iter(edges[root]))]
        active = {root: 0}
        while stack:
            node, children = stack[-1]
            child = next(children, None)
            if child is None:
                order.append(node)
                done.add(node)
                del active[node]
                stack.pop()
            elif child not in edges:
                raise model.ModelError(
                    "unknown_parameter", edges[node][child], f"Undeclared parameter {child!r}"
                )
            elif child in active:
                cycle = [n for n, _ in stack[active[child] :]] + [child]
                raise model.ModelError(
                    "parameter_cycle",
                    edges[node][child],
                    f"Cyclic dependency: {' -> '.join(cycle)}",
                )
            elif child not in done:
                active[child] = len(stack)
                stack.append((child, iter(edges[child])))
    return order


def _graph(raw: object, path: str) -> tuple[dict, dict, list[str]]:
    nodes, edges = {}, {}
    for name, value in model._object(raw, path).items():
        location = model._child(path, name)
        model._name(name, location)
        if "=" in name:
            raise model.ModelError("invalid_id", location, "Parameter names cannot contain '='")
        edges[name] = {}
        if type(value) is dict:
            nodes[name] = _parse(value, edges[name], location)
        else:
            nodes[name] = model._literal(value, location)
    return nodes, edges, _order(edges)


def resolve_parameters(
    raw: dict, overrides: dict | None = None, path: str = "parameters"
) -> dict[str, float]:
    """Apply declared independent inputs, then evaluate in dependency order."""
    nodes, _, order = _graph(raw, path)
    if overrides is not None:
        for name, value in model._object(overrides, "overrides").items():
            location = f"overrides.{name}"
            if name not in nodes:
                raise model.ModelError("unknown_parameter", location, "Undeclared parameter")
            if isinstance(nodes[name], _Expression):
                raise model.ModelError("derived_parameter", location, "Cannot override a formula")
            nodes[name] = model._literal(value, location)
    values = {}
    for name in order:
        node = nodes[name]
        values[name] = node.evaluate(values) if isinstance(node, _Expression) else node
    return {name: values[name] for name in nodes}


def dependencies(raw: dict) -> dict[str, list[str]]:
    """List all upstream parameters of each declaration, sorted and deduplicated."""
    _, edges, order = _graph(raw, "parameters")
    ancestors = {}
    for name in order:
        upstream = set(edges[name])
        for ref in edges[name]:
            upstream.update(ancestors[ref])
        ancestors[name] = sorted(upstream)
    return {name: ancestors[name] for name in edges}
