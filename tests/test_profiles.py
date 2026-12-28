"""Validation of profiles, loft sections and sweep paths before native construction."""

from copy import deepcopy

import pytest

from os_mech.model import ModelError
from os_mech.profiles import resolve_feature, resolve_profile

TRIANGLE = [[0, 0], [2, 0], [1, 1]]


def _chain(*segments, start=(0, 0)):
    return {"start": start, "segments": list(segments)}


def _arc(through, end):
    return {"arc": {"through": through, "to": end}}


def _loft(**changes):
    return {
        "id": "transition",
        "op": "loft",
        "ruled": True,
        "sections": [{"z": 0, "profile": TRIANGLE}, {"z": 1, "profile": TRIANGLE}],
        **changes,
    }


def _sweep(path):
    return {"op": "sweep", "profile": TRIANGLE, "path": path}


def test_polygon_contract_is_preserved_and_arc_coordinates_resolve_independently():
    triangle = ((0, 0), ("$width", 0), (1, 1))
    assert resolve_profile(triangle, "p", {"width": 2}) == TRIANGLE
    profile = _chain({"line": ("$width", 0)}, _arc(["$width", 1], [0, "$height"]))
    source = _loft(sections=[{"z": -1, "profile": profile}, {"z": "$height", "profile": profile}])
    original = deepcopy(source)
    normalized = resolve_feature(source, "node", {"width": 2, "height": 3})
    assert set(normalized) == {"sections", "ruled"}
    assert normalized["sections"][1]["z"] == 3
    first, second = normalized["sections"]
    expected = _chain({"line": [2, 0]}, _arc([2, 1], [0, 3]), start=[0, 0])
    assert first["profile"] == second["profile"] == expected
    assert resolve_feature({"op": "loft", **normalized}, "node", {}) == normalized
    first["profile"]["segments"][1]["arc"]["through"][0] = 42
    assert second["profile"] == expected
    assert source == original


def test_open_3d_path_uses_the_same_segment_syntax():
    path = _chain({"line": [0, 0, "$h"]}, _arc([1, 0, 4], [2, 0, 5]), start=[0, 0, 0])
    result = resolve_feature(_sweep(path), "node", {"h": 2})
    assert set(result) == {"profile", "path"}
    assert result["path"]["segments"][0]["line"] == [0.0, 0.0, 2.0]
    assert result["path"]["segments"][1] == path["segments"][1]


@pytest.mark.parametrize(
    ("profile", "code", "location"),
    [
        (_chain(), "invalid_type", ".segments"),
        (_chain({"circle": 2}), "invalid_segment", ".segments[0]"),
        (_chain({"line": [2, 0], "arc": {}}), "unknown_field", ".segments[0].arc"),
        (_chain({"arc": {"to": [2, 0]}}), "missing_field", ".segments[0].arc.through"),
        (_chain(_arc([1, 1], [1, 2, 3])), "invalid_type", ".segments[0].arc.to"),
        (_chain(_arc([True, 1], [2, 0])), "invalid_number", ".segments[0].arc.through[0]"),
        (_chain(_arc([1, "$q"], [2, 0])), "unknown_parameter", ".segments[0].arc.through[1]"),
        (_chain(_arc([1, 1], [float("nan"), 1])), "invalid_number", ".segments[0].arc.to[0]"),
        (_chain(_arc([1, 1], [2, 2])), "invalid_arc", ".segments[0].arc"),
        (_chain(_arc([0, 0], [2, 0])), "invalid_arc", ".segments[0].arc"),
        (_chain(_arc([1, 1], [0, 0])), "invalid_arc", ".segments[0].arc"),
        (_chain({"line": [0, 0]}), "invalid_profile", ".segments[0]"),
        (_chain({"line": [1, 0]}), "invalid_profile", ""),
        (
            _chain(_arc([1, 1], [2, 0]), {"line": [0, 0]}, {"line": [2, -1]}),
            "invalid_profile",
            ".segments[1]",
        ),
    ],
)
def test_strict_profile_diagnostics(profile, code, location):
    with pytest.raises(ModelError) as caught:
        resolve_profile(profile, "shape.profile", {})
    assert (caught.value.code, caught.value.path) == (code, f"shape.profile{location}")


def test_revolve_checks_literal_and_parameterized_radii():
    for data, location in [
        (_chain(_arc(["$r", 1], [0, 2])), ".segments[0].arc.through[0]"),
        ([[-1, 1], [0, 1], [1, 5]], "[0][0]"),
    ]:
        with pytest.raises(ModelError) as caught:
            resolve_profile(data, "p", {"r": -1}, revolve=True)
        assert (caught.value.code, caught.value.path) == ("invalid_number", f"p{location}")


@pytest.mark.parametrize(
    ("source", "code", "location"),
    [
        (_loft(ruled=1), "invalid_type", "ruled"),
        (_loft(sections=[{}]), "invalid_loft", "sections"),
        (_loft(sections=[{"z": 0}, {}]), "missing_field", "sections[0].profile"),
        (
            _loft(sections=[{"z": 0, "profile": TRIANGLE, "x": 1}, {}]),
            "unknown_field",
            "sections[0].x",
        ),
        (_loft(sections=[{"z": 1, "profile": TRIANGLE}] * 2), "invalid_loft", "sections[1].z"),
        (
            _loft(sections=[{"z": z, "profile": TRIANGLE} for z in (0, 2, 1)]),
            "invalid_loft",
            "sections[2].z",
        ),
        (_sweep(_chain({"line": [0, 0, 1]})), "invalid_type", "path.start"),
        (
            _sweep(_chain({"line": [0, 0]}, start=[0, 0, 0])),
            "invalid_type",
            "path.segments[0].line",
        ),
        (
            _sweep(_chain(_arc([0, 0, 1], [0, 0, 2]), start=[0, 0, 0])),
            "invalid_arc",
            "path.segments[0].arc",
        ),
        (
            _sweep(_chain({"line": [0, 0, 1]}, {"line": [0, 0, 0]}, start=[0, 0, 0])),
            "invalid_path",
            "path.segments[1]",
        ),
    ],
)
def test_loft_and_sweep_diagnostics(source, code, location):
    with pytest.raises(ModelError) as caught:
        resolve_feature(source, "features[3]", {})
    assert (caught.value.code, caught.value.path) == (code, f"features[3].{location}")
