"""Kit allowances use the same positive support evidence as static assemblies."""

from types import SimpleNamespace

import pytest
from os_mech import build, engine

import os_mech_kit as kit
from os_mech_kit._base import clearance, tube


def test_passage_and_blind_floor_keep_opposed_supports(box):
    through = kit.cut_hole(box(), "drill", dict(kind="drill", depth_mm=14, diameter_mm=8))
    assert through["status"] == "pass"
    passage = next(c for c in through["checks"] if c["kind"] == "through")["footprint"][0]
    assert passage["reason"] == "nominal_contact_allowed"
    assert passage["contact_evidence"]["faces"] == {"cylinder": 1}
    blind = kit.cut_hole(
        box(), "pocket", dict(kind="drill", depth_mm=7, diameter_mm=8), end="blind"
    )
    check = kit.process_check(
        blind["design"],
        "milling",
        dict(cutter_mm=8, flute_mm=9, probe_xy_mm=[0, 0], section_z_mm=-4),
    )
    assert check["status"] == "pass"
    floor = next(c for c in check["checks"] if c["kind"] == "floor_entry")["measurement"]
    assert floor["contact_evidence"]["faces"] == {"plane": 1, "cylinder": 1}


def test_nominal_wall_does_not_excuse_an_oversize_cutter():
    part = build(tube(4, 8, -6, 0))
    for radius in [4 + 2e-8, 4.001]:
        cut = clearance(part, "cut", tube(0, radius, -7, 1), nominal_contact="bore")
        assert cut["status"] != "pass" and "allowance" not in cut
    assert (
        clearance(part, "cut", tube(0, 4, -7, 1), 0.01, nominal_contact="bore")["status"] == "fail"
    )


@pytest.mark.parametrize("evidence", [None, {}, {"method": "unresolved", "reason": "miss"}])
def test_missing_or_ambiguous_evidence_stays_unknown(evidence):
    check = {
        "status": "unknown",
        "reason": "unresolved_contact",
        "minimum_mm": 0,
        "interference_mm3": 0,
        "gap_mm": 0,
        "nearest_mm": [[0, 0, 0], [0, 0, 0]],
    }
    if evidence is not None:
        check["contact_evidence"] = evidence
    part = SimpleNamespace(
        design_id="d", report=lambda req: {"requirements_id": "r", "checks": [check]}
    )
    result = clearance(part, "test", {}, nominal_contact="bore")
    assert result["status"] == "unknown" and "allowance" not in result


def test_engine_without_contact_verifier_is_conservative(box, monkeypatch):
    monkeypatch.delattr(engine, "can_allow_contact")
    check = clearance(build(box()), "stop", box(origin=(-24, -17, 0)), nominal_contact="seat")
    assert check["status"] == "unknown"
