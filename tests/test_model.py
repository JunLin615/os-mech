"""The model accepts plain data, with all validation independent of the CAD kernel."""

from copy import deepcopy

import pytest

from os_mech.model import BASE_OPERATIONS, ModelError, loads, resolve, resolve_requirements


def box(**fields):
    return {"id": "body", "op": "box", "origin": [0, 0, 0], "size": [3, 4, 5], **fields}


def design(**fields):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": [box()],
        "result": "body",
        **fields,
    }


def check(**fields):
    return {"id": "shaft", "kind": "clearance", "against": design(), "minimum_mm": 0, **fields}


def requirements(*checks):
    return {"schema": "os-mech/requirements/1", "units": "mm", "checks": list(checks)}


def invalid(code, path, function, *args):
    with pytest.raises(ModelError) as raised:
        function(*args)
    assert (raised.value.code, raised.value.path) == (code, path)
    assert str(raised.value)


def test_strict_json():
    assert loads('{"text":"NaN","array":[false,null,3]}') == {
        "text": "NaN",
        "array": [False, None, 3],
    }
    invalid("duplicate_key", "$", loads, r'{"a":[{"x":1,"\u0078":2}]}')
    for text in ("[NaN]", "Infinity", "-Infinity", "1e1000"):
        invalid("invalid_number", "$", loads, text)
    for text in ("{} {}", "{", "[1,]", b"{}"):
        invalid("invalid_json", "$", loads, text)


def test_every_operation_resolves_to_independent_plain_data():
    origin = (0, 1, "$offset")
    profile = ((0, 0), ("$width", 0), (0, 2))
    features = (
        box(origin=origin, size=("$width", 2, 1)),
        {"id": "bore", "op": "cylinder", "origin": origin, "radius": 1, "height": "$width"},
        {"id": "rib", "op": "extrude", "profile": profile, "z": "$offset", "height": 3},
        {"id": "cone", "op": "revolve", "profile": profile},
        {"id": "cut", "op": "cut", "left": "body", "right": "bore"},
        {"id": "fused", "op": "fuse", "left": "cut", "right": "rib"},
        {"id": "out", "op": "common", "left": "fused", "right": "cone"},
        {
            "id": "moved",
            "op": "transform",
            "source": "out",
            "frame": {"origin": [1, 2, 3], "x": [1, 0, 0], "z": [0, 0, 1]},
        },
        {
            "id": "loft",
            "op": "loft",
            "ruled": True,
            "sections": [
                {"z": 0, "profile": [[0, 0], [2, 0], [0, 1]]},
                {"z": 5, "profile": [[0, 0], [2, 0], [0, 2]]},
            ],
        },
        {
            "id": "pipe",
            "op": "sweep",
            "profile": [[0, 0], [2, 0], [0, 1]],
            "path": {"start": [0, 0, 0], "segments": [{"line": [0, 0, 5]}]},
        },
        {
            "id": "wall",
            "op": "shell",
            "source": "body",
            "thickness": 0.2,
            "openings": [{"type": "plane", "point": [0, 0, 5], "normal": [0, 0, 1]}],
        },
        {"id": "round", "op": "fillet", "source": "body", "edges": [[0, 0, 3]], "radius": 0.1},
        {"id": "bevel", "op": "chamfer", "source": "body", "edges": [[0, 0, 3]], "distance": 0.1},
    )
    source = design(parameters={"width": 3, "offset": -1}, features=features, result="out")
    original = deepcopy(source)
    overrides = {"width": 4.5}
    result = resolve(source, overrides)
    assert result["parameters"] == {"width": 4.5, "offset": -1}
    assert result["result"] == "out"
    nodes = result["features"]
    assert isinstance(nodes, list)
    assert {node["op"]: tuple(sorted(node.keys() - {"op", "id"})) for node in nodes} == {
        op: tuple(sorted(fields)) for op, fields in BASE_OPERATIONS.items()
    }
    assert nodes[0]["size"] == [4.5, 2, 1]
    assert nodes[0]["origin"] == nodes[1]["origin"] == [0, 1, -1]
    assert nodes[1]["height"] == 4.5
    assert nodes[2]["z"] == -1
    assert nodes[2]["profile"] == nodes[3]["profile"] == [[0, 0], [4.5, 0], [0, 2]]
    assert nodes[4:] == list(features[4:])
    assert resolve(result) == result
    nodes[2]["profile"][1][0] = 99
    result["parameters"]["width"] = 100
    assert nodes[3]["profile"][1][0] == 4.5
    assert source == original
    assert overrides == {"width": 4.5}


@pytest.mark.parametrize(
    ("source", "code", "path"),
    [
        ([], "invalid_type", "$"),
        ({}, "missing_field", "schema"),
        (design(schema="os-mech/design/2"), "unsupported_schema", "schema"),
        (design(units="in"), "unsupported_units", "units"),
        (design(metadata={}), "unknown_field", "metadata"),
        (design(features=[]), "invalid_type", "features"),
        (design(features=["box"]), "invalid_type", "features[0]"),
        (design(features=[{"id": "body", "op": "box"}]), "missing_field", "features[0].origin"),
        (design(features=[box(id=" ")]), "invalid_id", "features[0].id"),
        (design(features=[box(), box()]), "duplicate_id", "features[1].id"),
        (design(features=[box(op="run")]), "unsupported_op", "features[0].op"),
        (design(features=[box(op=[])]), "unsupported_op", "features[0].op"),
        (design(features=[box(radius=1)]), "unknown_field", "features[0].radius"),
        (design(features=[box(size=[2, 1])]), "invalid_type", "features[0].size"),
        (design(result="missing"), "unknown_feature", "result"),
        (design(parameters={"a=b": 1}), "invalid_id", "parameters.a=b"),
        (design(parameters={1: 2}), "invalid_type", "parameters"),
        (design(parameters={"a": "$b", "b": 1}), "invalid_number", "parameters.a"),
    ],
)
def test_document_contract(source, code, path):
    invalid(code, path, resolve, source)


def test_graph_cannot_reference_current_or_later_nodes():
    for right in ("out", "later"):
        op = {"id": "out", "op": "cut", "left": "body", "right": right}
        source = design(features=[box(), op, box(id="later")])
        invalid("unknown_feature", "features[1].right", resolve, source)


@pytest.mark.parametrize(
    "value", [True, False, "3", None, [], {}, 0, -1, float("nan"), float("inf"), 10**400]
)
def test_invalid_dimensions(value):
    invalid(
        "invalid_number", "features[0].size[2]", resolve, design(features=[box(size=[2, 1, value])])
    )
    source = design(
        features=[
            {"id": "body", "op": "cylinder", "origin": [1, 2, 3], "radius": value, "height": 1}
        ]
    )
    invalid("invalid_number", "features[0].radius", resolve, source)


def test_only_exact_references_and_declared_numeric_overrides():
    source = design(parameters={"宽-度": 2}, features=[box(size=["$宽-度", 1, 2])])
    assert resolve(source, {"宽-度": 6})["features"][0]["size"][0] == 6
    invalid("invalid_number", "features[0].size[0]", resolve, source, {"宽-度": -1})
    invalid("invalid_number", "overrides.宽-度", resolve, source, {"宽-度": True})
    invalid("unknown_parameter", "overrides.bad", resolve, source, {"bad": 2})
    invalid("invalid_type", "overrides", resolve, source, [])
    source["features"][0]["size"][0] = "$宽-度 + 2"
    invalid("unknown_parameter", "features[0].size[0]", resolve, source)
    source["features"][0]["size"][0] = "1 / 0"
    invalid("invalid_number", "features[0].size[0]", resolve, source)
    invalid("invalid_number", "parameters.x", resolve, design(parameters={"x": False}), {"x": 3})


def test_profile_sanity_preserves_order_and_accepts_negative_extrusion_coordinates():
    profile = [[-1, 0], [0, 1], [1, 0]]
    rib = {"id": "body", "op": "extrude", "profile": profile, "z": -1, "height": 2}
    assert resolve(design(features=[rib]))["features"][0] == rib
    bad = {"id": "body", "op": "revolve", "profile": profile}
    invalid("invalid_number", "features[0].profile[0][0]", resolve, design(features=[bad]))
    for points in (profile[:2], profile + [profile[0]], [[1, 1], [2, 2], [3, 3]]):
        source = design(features=[{**rib, "profile": points}])
        invalid("invalid_profile", "features[0].profile", resolve, source)
    invalid(
        "invalid_number", "features[0].height", resolve, design(features=[{**rib, "height": 0}])
    )


def test_independent_requirement_scopes_and_full_nested_error_paths():
    first = design(parameters={"w": 4}, features=[box(size=["$w", 1, 1])])
    second = design(parameters={"w": 6}, features=[box(size=["$w", 2, 2])])
    source = requirements(check(against=first), check(id="nut", against=second))
    original = deepcopy(source)
    resolved = resolve_requirements(source)
    assert [c["against"]["features"][0]["size"][0] for c in resolved["checks"]] == [4, 6]
    resolved["checks"][0]["against"]["features"][0]["size"][0] = 42
    assert source == original
    del second["parameters"]
    invalid(
        "unknown_parameter", "checks[1].against.features[0].size[0]", resolve_requirements, source
    )


@pytest.mark.parametrize(
    ("source", "code", "path"),
    [
        (requirements(), "invalid_type", "checks"),
        (requirements(check(), check()), "duplicate_id", "checks[1].id"),
        (requirements(check(against="part.json")), "invalid_type", "checks[0].against"),
        (
            requirements(check(against=design(units="m"))),
            "unsupported_units",
            "checks[0].against.units",
        ),
        (requirements(check(kind="custom")), "unsupported_check", "checks[0].kind"),
        (requirements(check(tolerance=1)), "unknown_field", "checks[0].tolerance"),
        (requirements(check(minimum_mm=-0.1)), "invalid_number", "checks[0].minimum_mm"),
        (requirements(check(minimum_mm="$w")), "invalid_number", "checks[0].minimum_mm"),
        (requirements(check(minimum_mm=False)), "invalid_number", "checks[0].minimum_mm"),
    ],
)
def test_invalid_requirements(source, code, path):
    invalid(code, path, resolve_requirements, source)
