"""Rebuild, re-pose and remeasure each sample without state carry-over."""

import json
from copy import deepcopy

import pytest

import os_mech as m


def test_parametric_pad_compression_and_station_switch():
    task = m.example("run_stations")
    args = task["args"]
    original = deepcopy(args)
    output = m.run_task(task)
    assert output["status"] == "pass" and output["counts"]["pass"] == 2
    assert output["continuous_transition_checked"] is False
    free, pressed = output["stations"]
    assert free["part_ids"]["base"] != pressed["part_ids"]["base"]
    assert free["part_ids"]["plate"] == pressed["part_ids"]["plate"]
    assert pressed["positions"] == {"lid": 1.5}
    assert args == original
    args["plan"]["stations"].insert(
        1, dict(id="fault", overrides={"height": 2.25}, positions={"lid": 2.5})
    )
    args["plan"]["include_documents"] = True
    with_fault = m.run_stations(**args)
    assert with_fault["first_problem"] == "fault" and with_fault["status"] == "fail"
    assert with_fault["stations"][2]["pose_id"] == pressed["pose_id"]
    for item in with_fault["stations"]:
        assert item["checks"][0]["report"]["pose_id"] == item["pose_id"]
        assert (
            m.Assembly(item["document"]).report(positions=item["positions"])["pose_id"]
            == item["pose_id"]
        )
    json.dumps(with_fault, allow_nan=False)


def pad_variants():
    args = m.example("check_contacts")["args"]
    doc = args["assembly"]
    thin = deepcopy(doc["parts"]["base"])
    thin["features"][0]["size"][2] = 1.5
    thin["datums"]["top"]["point"][2] = 1.5
    plan = dict(
        schema="os-mech/stations/1",
        units="mm",
        include_documents=True,
        configurations={
            "rest": dict(at={"positions": {"lid": 2}}, parts={"base": "original"}),
            "loaded": dict(at={"positions": {"lid": 1.5}}, parts={"base": thin}),
        },
        always=dict(contacts=[dict(left="lid", right="base", reason="loaded pad")]),
        stations=[
            dict(id="A", configuration="rest"),
            dict(id="B", configuration="loaded", positions={"lid": 1.5}),
            dict(id="C", configuration="rest"),
        ],
    )
    return doc, plan


def test_discrete_shape_guards_do_not_fall_back_to_nominal():
    doc, plan = pad_variants()
    ref = deepcopy(doc)
    result = m.run_stations(doc, plan)
    assert result["status"] == "pass"
    a, b, c = result["stations"]
    assert a["part_ids"] == c["part_ids"] != b["part_ids"]
    assert a["pose_id"] == c["pose_id"] != b["pose_id"]
    assert doc == ref
    plan["stations"][1]["configuration"] = "rest"
    failed = m.run_stations(doc, plan)
    mismatch = failed["stations"][1]
    assert mismatch["reason"] == "configuration_mismatch"
    assert mismatch["mismatch"] == [dict(group="positions", name="lid", expected=2, actual=1.5)]
    assert not mismatch["checks"] and failed["counts"] == {"fail": 1, "pass": 2, "unknown": 0}


def test_named_fixture_and_additive_obligations():
    doc, plan = pad_variants()
    fixture = plan["configurations"]["loaded"]
    fixture.update(
        add_parts={"key": doc["parts"]["block"]},
        add_instances=[dict(id="driver", part="key", frame=m.Frame(origin=(0, 0, 2.5)).to_dict())],
    )
    plan["stations"][1]["checks"] = {
        "contacts": [dict(left="lid", right="driver", reason="tool in contact")]
    }
    a, b, c = m.run_stations(doc, plan)["stations"]
    assert b["status"] == "pass" and [r["source"] for r in b["checks"]] == ["always", "station"]
    assert "key" in b["part_ids"] and "key" not in c["part_ids"]
    assert a["document"] == c["document"] == doc
    fixture["add_instances"][0]["frame"]["origin"] = [0, 0, 2.6]
    assert m.run_stations(doc, plan)["status"] == "fail"


def test_linkage_uses_current_document_and_no_previous_solution():
    linkage = m.example("solve_linkage")["args"]["document"]
    doc = linkage.pop("assembly")
    target = m.example("analyze_intervals")["args"]["request"]
    stations = [
        dict(id="first", linkage=linkage),
        dict(id="out", linkage={**linkage, "parameters": {"lift": 100}}),
    ]
    plan = dict(
        schema="os-mech/stations/1", units="mm", always={"intervals": target}, stations=stations
    )
    result = m.run_stations(doc, plan)
    assert result["status"] == "unknown" and result["first_problem"] == "out"
    first, out = result["stations"]
    assert first["positions"]["ring"] == pytest.approx(8)
    assert first["status"] == "pass" and first["linkage"]["pose_id"] == first["pose_id"]
    assert out["reason"] == "unresolved_linkage" and not out["checks"]
    assert first["branch_search"] is linkage.get("search_branches", True)
    linkage["search_branches"] = False
    assert m.run_stations(doc, plan)["stations"][0]["branch_search"] is False
    stations[0]["positions"] = {"ring": 2}
    with pytest.raises(m.ModelError, match="linkage"):
        m.run_stations(doc, plan)


def test_guard_matches_parameters_and_joint_drives_and_subchecks():
    args = m.example("run_stations")["args"]
    plan = args["plan"]
    plan["configurations"] = {
        "free": dict(at={"parameters": {"height": 2}}, parts={"plate": "original"}),
        "pressed": dict(at={"parameters": {"height": 1.5}}, parts={"plate": "original"}),
    }
    for row in plan["stations"]:
        row["configuration"] = row["id"]
        row["positions"] = {"lid": {"$": "height"}}
    plan["stations"][0]["checks"] = dict(service=m.example("check_service")["args"]["plan"])
    result = m.run_stations(**args)
    assert result["status"] == "pass"
    assert result["stations"][0]["checks"][1]["report"]["completed_steps"] == 2
    plan["stations"][0]["configuration"] = "pressed"
    assert m.run_stations(**args)["stations"][0]["reason"] == "configuration_mismatch"


@pytest.mark.parametrize(
    "change",
    [
        {"configuration": "missing"},
        {"checks": {"custom": {}}},
        {"positions": None},
        {"checks": False},
        {"id": "C"},
        {"linkage": {"assembly": {}}},
        {"extra": False},
    ],
)
def test_invalid_station(change):
    doc, plan = pad_variants()
    plan["stations"][0].update(change)
    with pytest.raises(m.ModelError):
        m.run_stations(doc, plan)


def test_missing_checks_or_binding_is_not_implicit_success():
    doc, plan = pad_variants()
    for key in ("parts", "at"):
        broken = deepcopy(plan)
        broken["configurations"]["rest"][key] = {}
        with pytest.raises(m.ModelError):
            m.run_stations(doc, broken)
    plan["configurations"]["rest"]["at"] = {"parameters": {"pressure": 2}}
    with pytest.raises(m.ModelError, match="same follower"):
        m.run_stations(doc, plan)
    with pytest.raises(m.ModelError):
        m.run_stations(doc, dict(schema=plan["schema"], units="mm", stations=[dict(id="empty")]))


@pytest.mark.parametrize("key", ["parts", "instances"])
@pytest.mark.parametrize("fault", ["missing", "null", "wrong_type"])
def test_fixtures_cannot_hide_malformed_assembly_fields(key, fault):
    doc, plan = pad_variants()
    plan["configurations"]["rest"]["add_instances"] = doc["instances"]
    plan["stations"] = plan["stations"][:1]
    if fault == "missing":
        del doc[key]
    else:
        doc[key] = None if fault == "null" else ({} if key == "instances" else [])
    task = m.example("run_stations")
    task["args"].update(document=doc, plan=plan)
    with pytest.raises(m.ModelError) as error:
        m.run_task(task)
    assert error.value.path == "assembly." + key
    assert error.value.code == ("missing_field" if fault == "missing" else "invalid_type")


@pytest.mark.parametrize("fault", ["null", "size", "units", "unknown_part"])
def test_replacement_cannot_hide_invalid_base_solid_or_instance(fault):
    doc, plan = pad_variants()
    plan["stations"] = [plan["stations"][1]]
    base = doc["parts"]["base"]
    if fault == "null":
        doc["parts"]["base"] = None
    elif fault == "size":
        del base["features"][0]["size"]
    elif fault == "units":
        base["units"] = "cm"
    else:
        doc["instances"].append(dict(id="new_tip", part="unknown"))
        plan["configurations"]["loaded"]["add_parts"] = {"unknown": doc["parts"]["block"]}
    with pytest.raises(m.ModelError) as error:
        m.run_stations(doc, plan)
    assert error.value.code in {
        "invalid_type",
        "missing_field",
        "unsupported_units",
        "unknown_part",
    }
