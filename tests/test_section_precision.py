"""Adversarial sections can look plausible after a whole cavity goes missing."""

import math

import pytest

from os_mech import Frame, build, section


def blank(width=20.0, x=-10.0):
    return {"id": "stock", "op": "box", "origin": [x, -6, -5], "size": [width, 12, 10]}


def solid(*features):
    return build(
        {
            "schema": "os-mech/design/1",
            "units": "mm",
            "features": features,
            "result": features[-1]["id"],
        }
    )


def hollow(profile):
    tool = {"id": "tool", "op": "revolve", "profile": profile}
    return solid(blank(), tool, {"id": "hole", "op": "cut", "left": "stock", "right": "tool"})


def test_spherical_void_near_tangency_cannot_vanish_from_a_cut():
    part = hollow({"start": [0, -3], "segments": [{"arc": {"through": [3, 0], "to": [0, 3]}}]})
    for y in [3, 3 - 5e-8, 3 + 5e-8]:
        cut = section(part, Frame((0, y, 0), z=(0, -1, 0)))
        assert cut["status"] == "unknown" and cut["reason"] == "tangent_section"
        assert cut["area_mm2"] is None
    good = section(part, Frame((0, 2, 0), z=(0, -1, 0)))
    assert good["area_mm2"] == pytest.approx(200 - 5 * math.pi)


def test_toroidal_void_keeps_two_contours_or_reports_unresolved():
    part = hollow(
        {
            "start": [3, 0],
            "segments": [
                {"arc": {"through": [4, 1], "to": [5, 0]}},
                {"arc": {"through": [4, -1], "to": [3, 0]}},
            ],
        }
    )
    for z in [1, 1 - 2e-7, -1]:
        cut = section(part, Frame((0, 0, z)))
        assert cut["status"] == "unknown" and cut["reason"] == "tangent_section"
    cut = section(part, Frame((0, 0, 0.5)))
    assert cut["area_mm2"] == pytest.approx(240 - 16 * math.pi * math.sqrt(0.75))
    assert cut["perimeter_mm"] == pytest.approx(64 + 16 * math.pi)
    # Tangency in a vertical plane at the inner equator.
    assert section(part, Frame((0, 3, 0), z=(0, 1, 0)))["reason"] == "tangent_section"


def test_plane_tangent_to_a_cone_inside_the_stock_is_unresolved():
    part = hollow([[0, -2], [1, -2], [4, 1], [0, 1]])
    # Cone radius = z + 3. At y = z + 3 a generator lies in the plane.
    normal = (0, 2**-0.5, -(2**-0.5))
    assert section(part, Frame((0, 3, 0), z=normal))["reason"] == "tangent_section"


@pytest.mark.parametrize("minimum,maximum,delta", [(2, None, -1), (1, 2, 1)])
def test_remote_endpoints_cannot_change_wall_failure_to_success(minimum, maximum, delta):
    width = 2 + delta * math.ulp(1e9) / 3
    part = solid(blank(width, 0))
    check = {
        "id": "wall",
        "kind": "wall",
        "start": [-12, 0, 0],
        "end": [10, 0, 0],
        "interval_count": 1,
        "minimum_mm": minimum,
    }
    if maximum is not None:
        check["maximum_mm"] = maximum
    criteria = {"schema": "os-mech/requirements/1", "units": "mm", "checks": [check]}
    assert part.report(criteria)["status"] == "fail"
    check["start"] = [-1e9, 0, 0]
    result = part.report(criteria)["checks"][0]
    assert result["status"] in ("fail", "unknown")
    if result["status"] == "unknown":
        assert result["reason"] == "probe_precision"
