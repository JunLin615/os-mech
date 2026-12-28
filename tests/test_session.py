"""Cold-equivalence and transaction checks across large and moving assemblies."""

from copy import deepcopy
from pathlib import Path
from random import Random

import pytest

from os_mech import (
    Assembly,
    DesignSession,
    ModelError,
    audit,
    evaluate,
    evaluate_series,
    loads,
    motion,
    run_task,
)


def read(name):
    return loads(
        (Path(__file__).parents[1] / "examples" / (name + ".json")).read_text(encoding="utf8")
    )


def policy(**extra):
    return dict(schema="os-mech/audit/1", units="mm", **extra)


def frame(x, y=0, z=0):
    return dict(origin=[x, y, z], x=[1, 0, 0], z=[0, 0, 1])


def array(centers):
    cube = dict(
        schema="os-mech/design/1",
        units="mm",
        features=[dict(id="basic", op="box", origin=[-1, -1, -1], size=[2, 2, 2])],
        result="basic",
    )
    return dict(
        schema="os-mech/assembly/1",
        units="mm",
        parts={"brick": cube},
        instances=[dict(id=str(i), part="brick", frame=frame(*p)) for i, p in enumerate(centers)],
    )


def test_large_scene_full_pair_count_with_known_foreign_body():
    n = 2000
    source = array([(4 * (i % 100), 4 * (i // 100), 0) for i in range(n)])
    result = audit(source, policy(minimum_mm=1))["checks"][0]
    assert result["status"] == "pass"
    assert result["culled_count"] == result["pair_count"] == n * (n - 1) // 2
    assert result["narrow_count"] == 0
    source["instances"][-1]["frame"] = frame(1.5)
    report = audit(source, policy(minimum_mm=0.4))["checks"][0]
    assert report["status"] == "fail" and report["narrow_count"] == 1
    assert report["witnesses"][0]["interference_mm3"] == pytest.approx(2)
    assert report["witnesses"][0]["left"] == "0"


def test_random_rotated_scene_screen_matches_brute_force():
    from os_mech import Frame

    rng = Random(53)
    doc = array([tuple(rng.uniform(-4, 4) for i in range(3)) for _ in range(14)])
    for entry in doc["instances"]:
        entry["frame"] = Frame.axis_angle(
            [0, 0, 1], rng.uniform(-180, 180), entry["frame"]["origin"]
        ).to_dict()
    scene = Assembly(doc)
    pairs = audit(scene, policy(minimum_mm=0.75))["checks"][0]
    expected = {}
    ids = sorted(scene.instances)
    for i, left in enumerate(ids):
        for right in ids[i + 1 :]:
            record = motion._measure(scene, dict(left=left, right=right, minimum_mm=0.75), {})
            if record["status"] != "pass":
                expected[(left, right)] = record["status"]
    assert expected and expected == {
        (r["left"], r["right"]): r["status"] for r in pairs["witnesses"]
    }
    assert pairs["narrow_count"] < pairs["pair_count"]


def test_pose_study_uses_one_body_per_definition_and_measures_again():
    doc = read("barrel")
    rules = policy(minimum_mm=0.25)
    batch = [dict(id=f"pose{i}", positions={"ring": x}) for i, x in enumerate([8, 17, 25, 8])]
    original = deepcopy(doc)
    result = evaluate_series(doc, batch, rules)
    assert result["counts"] == {"pass": 3, "fail": 1}
    for i, (row, candidate) in enumerate(zip(result["results"], batch, strict=True)):
        assert row["report"] == evaluate(doc, rules, positions=candidate["positions"])
        assert row["cache"]["reused"] == (2 if i else 0)
        assert row["cache"]["published"] == (i != 1)
    assert doc == original
    task = dict(
        schema="os-mech/task/1",
        units="mm",
        op="evaluate_series",
        args=dict(document=doc, candidates=batch, requirements=rules),
    )
    assert run_task(task) == result


def test_reject_entire_project_cache_on_failure_and_invalid_input():
    source = array([(0, 0, 0), (5, 0, 0)])
    cube = source["parts"]["brick"]
    source["parts"]["other"] = deepcopy(cube)
    source["instances"][1]["part"] = "other"
    cube["features"][0]["size"][0] = {"$": "length"}
    p = dict(schema="os-mech/project/1", units="mm", parameters={"length": 2}, model=source)
    session = DesignSession(max_features=3)
    for value, expected_reuse, expected_pass in [
        (2, 1, True),
        (6, 1, False),
        (6, 1, False),
        (2, 2, True),
        (3, 1, True),
        (3, 2, True),
    ]:
        data, stats = session.evaluate(p, policy(), overrides={"length": value})
        assert stats["published"] == expected_pass and stats["reused"] == expected_reuse
        assert data == evaluate(p, policy(), overrides={"length": value})
    with pytest.raises(ModelError):
        session.evaluate(p, overrides={"length": -1})
    assert session.evaluate(p, overrides={"length": 3})[1]["reused"] == 2
    session.clear()
    assert session.evaluate(p, overrides={"length": 3})[1]["built"] == 2
    cold = DesignSession(0)
    assert cold.evaluate(p)[1]["entries"] == 0


def test_unknown_datum_and_oversized_caches():
    """Unresolved local references withhold staging."""
    p = read("bracket")
    session = DesignSession()
    p["datums"]["seat"]["point"][2] = 10
    assert not session.evaluate(p)[1]["published"]
    assert session.evaluate(p)[1]["reused"] == 0
    with pytest.raises(ModelError):
        DesignSession(True)


def test_path_held_joint_is_checked_at_explicit_start_not_installed_pose():
    d = array([(0, 0, 0), (5, 0, 0), (30, 0, 0)])
    for i in (0, 2):
        d["instances"][i]["joint"] = dict(type="prismatic", axis=[1, 0, 0], limits=[0, 7], value=0)
    path = dict(id="sweep", start={"0": 5, "2": 0}, end={"0": 5, "2": 7}, segments=2)
    report = audit(d, policy(paths=[path]))
    static, trajectory = report["checks"][:2]
    assert static["status"] == "pass" and trajectory["status"] == "fail"
    assert trajectory["stationary_pairs"] == trajectory["moving_instances"] == 1
    assert trajectory["witnesses"][0]["witness"]["interference_mm3"] == pytest.approx(8)


def test_default_survey_cannot_be_silenced_when_limit_was_required():
    with pytest.raises(ModelError):
        audit(read("plate"), policy(screen={"sample_walls": False, "minimum_wall_mm": 1}))


def test_mixed_errors_preserve_rows_and_do_not_replace_accepted_state():
    source = read("plate")
    batch = [
        dict(id="nom"),
        dict(id="bad", overrides={"fake": 1}),
        dict(id="cut", overrides={"bore": 100}),
        dict(id="ok"),
    ]
    report = evaluate_series(source, batch, read("shaft"))
    assert report["counts"] == {"pass": 2, "error": 1, "unknown": 1}
    assert report["results"][-1]["cache"]["built"] == 0
    assert report["status"] == "error"
    with pytest.raises(ModelError):
        evaluate_series(source, batch + [batch[0]])
