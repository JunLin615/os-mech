"""The parameter graph is data, with no execution or inference from text."""

import math
from copy import deepcopy

import pytest

from os_mech.model import ModelError
from os_mech.parameters import dependencies, resolve_parameters


def op(name, *args):
    return {"op": name, "args": list(args)}


def test_shared_inputs_forward_references_and_closed_overrides():
    raw = {
        "housing.bore": op("add", "$shaft.r", "$gap"),
        "bolt.circle": op("mul", 2, op("add", "$housing.bore", "$gap")),
        "shaft.r": op("div", "$轴径", 2),
        "轴径": 10,
        "gap": 0.1,
    }
    saved = deepcopy(raw)
    overrides = {"轴径": 14}
    assert dependencies(raw) == {
        "housing.bore": ["gap", "shaft.r", "轴径"],
        "bolt.circle": ["gap", "housing.bore", "shaft.r", "轴径"],
        "shaft.r": ["轴径"],
        "轴径": [],
        "gap": [],
    }
    values = resolve_parameters(raw, overrides)
    assert values == pytest.approx(
        {"housing.bore": 7.1, "bolt.circle": 14.4, "shaft.r": 7, "轴径": 14, "gap": 0.1}
    )
    assert list(values) == list(raw)
    assert all(type(x) is float for x in values.values())
    values["gap"] = 123
    assert resolve_parameters(raw)["housing.bore"] == 5.1
    assert raw == saved and overrides == {"轴径": 14}


def test_numeric_operations_and_degree_convention():
    expression = {
        "sum": op("add", 1e20, 1, -1e20, -0.25),
        "product": op("mul", 2, 3, 4),
        "min": op("min", 5, 2, -1),
        "max": op("max", 3, 6, 5),
        "length": op("hypot", 3, 4),
        "r": op("sqrt", op("add", op("pow", 3, 2), op("pow", 4, 2))),
        "offset": op("sub", op("abs", -1), op("neg", 3)),
        "cos": op("cos", -60),
        "sin": op("sin", 30),
        "tan": op("tan", -45),
        "asin": op("asin", 0.5),
        "acos": op("acos", -1),
        "atan": op("atan", 1),
        "atan2": op("atan2", 3, -3),
    }
    expected = [0.75, 24, -1, 6, 5, 5, 4, 0.5, 0.5, -1, 30, 180, 45, 135]
    assert list(resolve_parameters(expression).values()) == pytest.approx(expected)
    assert resolve_parameters({"x": op("cos", 450), "y": op("sin", -180), "z": op("tan", 360)}) == {
        "x": 0,
        "y": 0,
        "z": 0,
    }


def test_long_forward_chain_does_not_depend_on_python_recursion_limit():
    raw = {str(i): op("add", f"${i + 1}", 1) for i in range(3000)}
    raw["3000"] = 0
    assert resolve_parameters(raw)["0"] == 3000


def test_cycles_report_the_precise_back_edge_and_chain():
    raw = {"a": op("neg", "$b"), "b": op("mul", 2, op("abs", "$a"))}
    with pytest.raises(ModelError, match="a -> b -> a") as raised:
        resolve_parameters(raw, path="checks[2].against.parameters")
    assert raised.value.code == "parameter_cycle"
    assert raised.value.path == "checks[2].against.parameters.b.args[1].args[0]"
    with pytest.raises(ModelError, match="a -> a"):
        dependencies({"a": op("abs", "$a")})


def test_self_referencing_container_is_a_model_error():
    recursive = op("neg")
    recursive["args"].append(recursive)
    with pytest.raises(ModelError) as raised:
        resolve_parameters({"x": recursive})
    assert raised.value.code == "expression_depth"


@pytest.mark.parametrize(
    ("value", "replacement", "code", "path"),
    [
        ("$x", {}, "invalid_number", "parameters.x"),
        (True, {"x": 3}, "invalid_number", "parameters.x"),
        (1, {"x": False}, "invalid_number", "overrides.x"),
        (1, {"x": 10**500}, "invalid_number", "overrides.x"),
        (1, {"a": 1}, "unknown_parameter", "overrides.a"),
        (op("abs", 2), {"x": 1}, "derived_parameter", "overrides.x"),
        (op("add", 1, {"op": "neg"}), {}, "missing_field", "parameters.x.args[1].args"),
        (op("add", 1, True), {}, "invalid_number", "parameters.x.args[1]"),
        (op("add", 2), {}, "invalid_arity", "parameters.x.args"),
        (op("sin", 1, 2), {}, "invalid_arity", "parameters.x.args"),
        (op(None, 1), {}, "unsupported_op", "parameters.x.op"),
        (op("exec", "1+2"), {}, "unsupported_op", "parameters.x.op"),
        (op("abs", "2"), {}, "invalid_number", "parameters.x.args[0]"),
        (op("abs", "$z"), {}, "unknown_parameter", "parameters.x.args[0]"),
        (op("abs", math.inf), {}, "invalid_number", "parameters.x.args[0]"),
        ({**op("neg", 3), "text": ""}, {}, "unknown_field", "parameters.x.text"),
        (op("mul", 1e300, 1e300), {}, "invalid_number", "parameters.x"),
        (op("sub", 1, op("div", 1, 0)), {}, "expression_domain", "parameters.x.args[1]"),
        (op("pow", -1, 0.5), {}, "expression_domain", "parameters.x"),
        (op("tan", 270), {}, "expression_domain", "parameters.x"),
        (op("atan2", 0, 0), {}, "expression_domain", "parameters.x"),
        (op("sqrt", -1), {}, "expression_domain", "parameters.x"),
    ],
)
def test_expression_errors_are_local(value, replacement, code, path):
    with pytest.raises(ModelError) as raised:
        resolve_parameters({"x": value}, replacement)
    assert (raised.value.code, raised.value.path) == (code, path)


def test_formula_domain_is_checked_after_overriding_inputs():
    raw = {"d": 0, "ratio": op("div", 12, "$d")}
    assert dependencies(raw) == {"d": [], "ratio": ["d"]}
    assert resolve_parameters(raw, {"d": 2})["ratio"] == 6
