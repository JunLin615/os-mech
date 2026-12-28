"""Cold parity, dependency invalidation, LRU transactions and native isolation."""

import json
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import pytest
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.gp import gp_Pnt, gp_Vec
from OCP.TopAbs import TopAbs_FACE, TopAbs_VERTEX
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from os_mech import KernelError, ModelError, _cache, _kernel, engine, loads
from os_mech.cache import FeatureCache

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
FRAME = {"origin": [0, 0, 0], "x": [1, 0, 0], "z": [0, 0, 1]}


def _example(name):
    return loads((EXAMPLES / f"{name}.json").read_text(encoding="utf-8"))


def _box(name="box", x=0, width=1):
    return {"id": name, "op": "box", "origin": [x, 0, 0], "size": [width, 1, 1]}


def _design(*features, **options):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": list(features),
        "result": features[-1]["id"],
        **options,
    }


def _requirements(x, minimum=0):
    return {
        "schema": "os-mech/requirements/1",
        "units": "mm",
        "checks": [
            {
                "id": "gap",
                "kind": "clearance",
                "against": _design(_box("obstacle", x)),
                "minimum_mm": minimum,
            }
        ],
    }


def _compare(cache, design, overrides=None, requirements=None):
    cold = engine.build(design, overrides=overrides).report(requirements)
    report, stats = cache.evaluate(design, overrides=overrides, requirements=requirements)
    assert report == cold
    json.dumps([report, stats], allow_nan=False)
    return stats


@pytest.mark.parametrize("invalid", [-1, 0.5, True, False, None, "1"])
def test_limit_is_an_integer(invalid):
    with pytest.raises(ModelError) as caught:
        FeatureCache(invalid)
    assert (caught.value.code, caught.value.path) == ("invalid_number", "max_features")


def test_zero_capacity_calls_independent_engine_build(monkeypatch):
    design = _design(_box("a", width="$width"), parameters={"width": 1})
    cache = FeatureCache(0)
    calls = []
    build = engine.build

    def record(source, *, overrides):
        calls.append((source, overrides))
        return build(source, overrides=overrides)

    monkeypatch.setattr(engine, "build", record)
    monkeypatch.setattr(_cache, "copy_shape", lambda *args: pytest.fail("cold copy"))
    for _ in range(2):
        report, stats = cache.evaluate(design, overrides={"width": 2})
        assert report["volume_mm3"] == pytest.approx(2)
        assert stats == {"reused": [], "built": ["a"], "entries": 0}
    assert calls == [(design, {"width": 2})] * 2


def test_shared_branches_rebuild_only_affected_nodes_and_match_cold_checks():
    cache = FeatureCache()
    design, requirements = _example("bracket"), _example("mount")
    ids = [f["id"] for f in design["features"]]
    baseline = _compare(cache, design, requirements=requirements)
    assert baseline == {"reused": [], "built": ids, "entries": len(ids)}
    hole = _compare(cache, design, {"bolt_radius": 2.5}, requirements)
    assert hole["built"] == ["drill", "plate", "mounted"]
    assert hole["reused"] == ["blank", "pilot_tool", "bored", "pin_tool", "located"]
    thickness = _compare(cache, design, {"thickness": 7}, requirements)
    assert thickness["built"] == ["blank", "bored", "located", "plate", "mounted"]
    assert thickness["reused"] == ["pilot_tool", "pin_tool", "drill"]
    for _ in range(2):
        rejected = _compare(cache, design, {"shift": 3}, requirements)
        assert rejected["built"] == ["mounted"]
        assert rejected["entries"] == thickness["entries"]
    assert _compare(cache, design, requirements=requirements)["reused"] == ids


def test_named_frames_result_changes_and_independent_commands():
    cache = FeatureCache()
    design = _design(
        _box("stock"),
        {"id": "stage", "op": "transform", "source": "stock", "frame": "fixture"},
        {"id": "out", "op": "transform", "source": "stage", "frame": FRAME},
        _box("spare", width="$spare"),
        parameters={"x": 2, "spare": 3, "unused": 1},
        frames={"fixture": {**FRAME, "origin": ["$x", 0, 0]}},
        result="out",
    )
    _compare(cache, design)
    assert _compare(cache, design, {"x": 8})["built"] == ["stage", "out"]
    assert _compare(cache, design, {"spare": 6})["built"] == ["spare"]
    assert _compare(cache, design, {"unused": 10})["built"] == []
    alternative = {**design, "result": "spare"}
    report, stats = cache.evaluate(alternative)
    assert stats["built"] == []
    assert report["volume_mm3"] == pytest.approx(3)
    with pytest.raises(KernelError) as caught:
        cache.evaluate(design, overrides={"spare": 1e-12})
    assert caught.value.feature == "spare"
    with pytest.raises(ModelError):
        cache.evaluate(design, overrides={"spare": 0})


def test_boolean_role_order_is_significant_and_aliases_match_cold():
    cache = FeatureCache()
    a, b = _box("a", width=4), _box("b", x=2, width=3)
    cut = {"id": "cut", "op": "cut", "left": "a", "right": "b"}
    _compare(cache, _design(a, b, cut))
    flipped = _design(a, b, {**cut, "left": "b", "right": "a"})
    assert _compare(cache, flipped)["built"] == ["cut"]
    shared = _design(a, {**cut, "op": "fuse", "right": "a"})
    assert _compare(cache, shared)["built"] == ["cut"]


def test_same_geometry_is_rechecked_against_different_fixed_requirements(monkeypatch):
    cache = FeatureCache()
    design = _design(_box())
    passes, _ = cache.evaluate(design, requirements=_requirements(2, 1))
    fails, stats = cache.evaluate(design, requirements=_requirements(2, 1.1))
    contact, _ = cache.evaluate(design, requirements=_requirements(1))
    assert [r["status"] for r in (passes, fails, contact)] == ["pass", "fail", "unknown"]
    assert len({r["requirements_id"] for r in (passes, fails, contact)}) == 3
    assert stats == {"reused": ["box"], "built": [], "entries": 1}
    monkeypatch.setattr(engine, "_verdict", lambda *args: "insufficient_gap")
    rerun, _ = cache.evaluate(design, requirements=_requirements(2, 1))
    assert rerun["requirements_id"] == passes["requirements_id"]
    assert rerun["status"] == "fail"


def test_fail_unknown_unresolved_datum_and_exceptions_do_not_publish_or_evict():
    cache = FeatureCache(1)
    good = _design(_box("baseline"))
    _compare(cache, good)
    for x, verdict in [(1, "unknown"), (2, "fail")]:
        candidate = _design(_box("changed", x))
        for _ in range(2):
            report, stats = cache.evaluate(candidate, requirements=_requirements(2))
            assert report["status"] == verdict
            assert stats == {"reused": [], "built": ["changed"], "entries": 1}
    stale = {"seat": {"type": "plane", "point": [0, 0, 4], "normal": [0, 0, 1]}}
    for _ in range(2):
        report, stats = cache.evaluate(_design(_box("stale"), datums=stale))
        assert report["datums"]["seat"]["status"] == "not_found"
        assert stats["built"] == ["stale"]
    with pytest.raises(KernelError):
        cache.evaluate(_design(_box("first"), _box("bad", width=1e-12)))
    with pytest.raises(ModelError):
        cache.evaluate(_design(_box("other")), requirements=_requirements(10, -1))
    assert _compare(cache, good) == {"reused": ["baseline"], "built": [], "entries": 1}


def test_failed_hit_does_not_change_lru_recency():
    cache = FeatureCache(2)
    a, b, c = [_design(_box(name)) for name in ("a", "b", "c")]
    cache.evaluate(a)
    cache.evaluate(b)
    bad, touched = cache.evaluate(a, requirements=_requirements(0))
    assert bad["status"] == "fail" and touched["reused"] == ["a"]
    cache.evaluate(c)
    assert _compare(cache, b)["reused"] == ["b"]
    assert _compare(cache, a)["built"] == ["a"]
    # Above, the successful read of b moved it ahead of c.
    assert _compare(cache, b)["reused"] == ["b"]
    assert _compare(cache, c)["built"] == ["c"]
    cache.clear()
    assert _compare(cache, c) == {"reused": [], "built": ["c"], "entries": 1}


def test_earlier_misses_do_not_discard_later_hits_in_the_same_candidate():
    cache = FeatureCache(2)
    design = _design(_box("a"), _box("b"), _box("c"))
    assert _compare(cache, design)["entries"] == 2
    assert _compare(cache, design) == {"reused": ["b", "c"], "built": ["a"], "entries": 2}


def _damage(shape):
    # Mutate both a native topology object and its underlying geometric surface.
    vertex = TopoDS.Vertex(TopExp_Explorer(shape, TopAbs_VERTEX).Current())
    face = TopoDS.Face(TopExp_Explorer(shape, TopAbs_FACE).Current())
    BRep_Builder().UpdateVertex(vertex, gp_Pnt(20, 20, 20), 1e-7)
    BRep_Tool.Surface_s(face).Translate(gp_Vec(10, 10, 10))


def test_mutating_then_failing_native_consumer_cannot_damage_the_snapshot(monkeypatch):
    cache = FeatureCache()
    source = _box("stock")
    design = _design(source)
    old, _ = cache.evaluate(design)
    placed = _design(source, {"id": "out", "op": "transform", "source": "stock", "frame": FRAME})

    def fail_build(feature, operands):
        _damage(operands["stock"])
        raise KernelError("injected", "Operation failed", feature["id"])

    def fail_report(part, requirements):
        _damage(part._shape)
        raise RuntimeError("Report failed")

    with monkeypatch.context() as patch:
        patch.setattr(_kernel, "_evaluate", fail_build)
        with pytest.raises(KernelError, match="Operation failed"):
            cache.evaluate(placed)
    with monkeypatch.context() as patch:
        patch.setattr(engine.Part, "report", fail_report)
        with pytest.raises(RuntimeError, match="Report failed"):
            cache.evaluate(design)
    again, stats = cache.evaluate(design)
    assert again == old
    assert stats == {"reused": ["stock"], "built": [], "entries": 1}
    assert _compare(cache, placed)["built"] == ["out"]


def test_copy_failure_rolls_back_staged_replacements(monkeypatch):
    cache = FeatureCache(1)
    source = _design(_box("base"))
    cache.evaluate(source)

    def broken(*args, **kwargs):
        raise RuntimeError("Copy failed")

    with monkeypatch.context() as patch:
        patch.setattr(_cache, "BRepBuilderAPI_Copy", broken)
        with pytest.raises(KernelError) as caught:
            cache.evaluate(_design(_box("new")))
        assert (caught.value.code, caught.value.feature) == ("cache_copy_failed", "new")
    assert _compare(cache, source)["reused"] == ["base"]


def test_version_and_precision_are_part_of_the_geometry_key(monkeypatch):
    cache = FeatureCache()
    design = _design(_box())
    cache.evaluate(design)
    with monkeypatch.context() as patch:
        patch.setattr(engine, "_versions", lambda: {"os-mech": "other"})
        assert _compare(cache, design)["built"] == ["box"]
    for setting in ("BRepBuilderAPI", "BRepLib"):
        with monkeypatch.context() as patch:
            patch.setattr(_cache, setting, SimpleNamespace(Precision_s=lambda: 1e-5))
            assert _compare(cache, design)["built"] == ["box"]
    assert _compare(cache, design)["reused"] == ["box"]


def test_mutable_inputs_outputs_and_nested_profiles_are_independent():
    design = _example("sleeve")
    original = deepcopy(design)
    cache = FeatureCache()
    report, stats = cache.evaluate(design)
    report["parameters"]["outer"] = 1
    stats["built"].clear()
    assert design == original
    design["features"][0]["profile"][0][0] = 10
    assert _compare(cache, design)["built"] == ["sleeve"]
    assert _compare(cache, original)["reused"] == ["sleeve"]
