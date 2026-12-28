"""Optional NumPy boundary tests. No NumPy import is needed to discover OS Mech."""

import json
import math
import subprocess
import sys
from decimal import Decimal
from fractions import Fraction

import pytest

import os_mech as mech
from os_mech.model import normalize_numbers


@pytest.fixture(scope="module")
def np():
    return pytest.importorskip("numpy")


def native(value):
    """json.dumps alone also accepts some float subclasses."""
    if type(value) is dict:
        for key, item in value.items():
            assert type(key) is str
            native(item)
    elif type(value) in (tuple, list):
        for item in value:
            native(item)
    else:
        assert type(value) in (bool, float, int, str, type(None))


def same(actual, expected):
    native(actual)
    assert json.dumps(actual, sort_keys=True, allow_nan=False) == json.dumps(
        expected, sort_keys=True, allow_nan=False
    )


@pytest.mark.parametrize(
    "operation",
    ["check_paths", "probe_segments", "check_group_motion", "check_gauges", "axial_profile"],
)
def test_mechanical_queries_accept_numpy_samples_and_keep_native_identity(operation, np):
    def convert(value):
        if type(value) is int:
            return np.int64(value)
        if type(value) is float:
            return np.float64(value)
        if isinstance(value, list):
            return [convert(x) for x in value]
        if isinstance(value, dict):
            return {k: convert(v) for k, v in value.items()}
        return value

    task = mech.example(operation)
    if operation == "check_paths":
        task["args"]["packet"]["metadata"].update(count=3, weight=0.75)
    if operation == "axial_profile":
        task["args"]["radius_mm"] = 8.5
    expected = mech.run_task(task)
    converted = convert(task)
    same(mech.run_task(converted), expected)
    args = converted["args"]
    if operation == "axial_profile":
        part = mech.build(args["document"])
        direct = mech.axial_profile(part, radius_mm=args["radius_mm"])
    else:
        direct = getattr(mech, operation)(**args)
    same(direct, expected)


def block(width=4):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "parameters": {"width": width},
        "features": [{"id": "box", "op": "box", "origin": [0, 0, 0], "size": ["$width", 4, 4]}],
        "result": "box",
    }


def wall(count=1):
    return {
        "schema": "os-mech/requirements/1",
        "units": "mm",
        "checks": [
            {
                "id": "band",
                "kind": "wall",
                "start": [2, 2, -1],
                "end": [2, 2, 5],
                "interval_count": count,
                "minimum_mm": 1,
            }
        ],
    }


def test_discovery_and_standard_calls_do_not_import_numpy():
    code = (
        "import sys, os_mech as m; m.capabilities(); m.Frame().point([0,1,2]); "
        "assert m.guide('numbers')['topic'] == 'numbers'; "
        "assert 'numpy' not in sys.modules and 'OCP' not in sys.modules"
    )
    subprocess.run([sys.executable, "-I", "-B", "-c", code], check=True)


def test_closed_json_and_foreign_scalars():
    class Impostor:
        __module__ = "numpy"

        def __float__(self):
            pytest.fail("external conversion was invoked")

        __int__ = __index__ = item = __float__

    Impostor.__name__ = "float64"

    class Mimic(type):
        def __eq__(cls, other):
            return True

    class Foreign(Impostor, metaclass=Mimic):
        pass

    for value in (Impostor(), Foreign(), Decimal("2"), Fraction(2), 2j, type("F", (float,), {})(2)):
        for operation in (normalize_numbers, mech.array_frames, lambda x: mech.Frame((0, x, 0))):
            with pytest.raises(mech.ModelError):
                operation(value)
    cycle = []
    cycle.append(cycle)
    for value in (cycle, {1: "a"}, {"a": "\ud800"}, {"x": 10**400}):
        with pytest.raises(mech.ModelError):
            normalize_numbers(value)
    for token in ("NaN", "Infinity", "1e1000", '{"a":1,"a":2}'):
        with pytest.raises(mech.ModelError):
            mech.loads(token)


def test_all_concrete_numpy_scalars_and_exact_range(np):
    for code in np.typecodes["AllInteger"] + np.typecodes["Float"]:
        x = np.dtype(code).type(2)
        integer = x.dtype.kind in ("i", "u")
        assert type(normalize_numbers(x)) is (int if integer else float)
        same(mech.Frame().direction((0, x, 0)), (0.0, 2.0, 0.0))
        if integer:
            same(mech.array_frames(x), mech.array_frames(2))
        else:
            with pytest.raises(mech.ModelError, match="placements"):
                mech.array_frames(x)
    # float32 is widened from the actual stored value, without decimal re-parsing.
    x = np.float32(0.1)
    assert normalize_numbers(x) == float(x) != 0.1
    assert math.copysign(1, normalize_numbers(np.float16(-0.0))) == -1
    assert normalize_numbers(np.uint64(2**64 - 1)) == 2**64 - 1
    # Exact counts stay integers. A geometric value must survive conversion to a double.
    assert mech.resolve_parameters({"x": np.uint64(2**63)}) == {"x": float(2**63)}
    for bad in (2**53 + 1, np.uint64(2**53 + 1), np.uint64(2**64 - 1)):
        with pytest.raises(mech.ModelError) as caught:
            mech.resolve_parameters({"x": bad})
        assert (caught.value.code, caught.value.path) == ("invalid_number", "parameters.x")
    if np.finfo(np.longdouble).nmant > np.finfo(float).nmant:
        with pytest.raises(mech.ModelError):
            normalize_numbers(np.nextafter(np.longdouble(1), np.longdouble(2)))
    if np.finfo(np.longdouble).maxexp > np.finfo(float).maxexp:
        for bad in (np.finfo(np.longdouble).max, np.finfo(np.longdouble).tiny):
            with pytest.raises(mech.ModelError):
                normalize_numbers(bad)


def test_reject_arrays_booleans_nonfinite_and_time_scalars(np):
    class Derived(np.float64):
        pass

    for value in (
        True,
        np.bool_(True),
        np.timedelta64(2, "ns"),
        np.datetime64("2001-01-01"),
        np.complex64(2),
        np.str_("2"),
        np.float16(math.nan),
        np.float32(math.inf),
        np.longdouble(-math.inf),
        np.array(2),
        np.array([2]),
        Derived(2),
    ):
        with pytest.raises(mech.ModelError) as caught:
            mech.Frame().point((0, value, 1))
        assert caught.value.path == "point[1]"
        with pytest.raises(mech.ModelError):
            mech.array_frames(value)
        if value is not True:
            with pytest.raises(mech.ModelError):
                normalize_numbers({"value": value})
    with pytest.raises(mech.ModelError):
        normalize_numbers({np.str_("key"): 2})
    for value in (np.array([1, 2, 3]), np.array([])):
        with pytest.raises(mech.ModelError, match=r"numpy.ndarray.*\.tolist") as caught:
            mech.Frame().point(value)
        assert (caught.value.code, caught.value.path) == ("invalid_type", "point")
    with pytest.raises(mech.ModelError, match="nonempty"):
        mech.Frame().point([])
    with pytest.raises(mech.ModelError, match="tolist") as caught:
        mech.check_tool(block(), {"id": "tool", "design": block(), "approach": np.ones(3)})
    assert caught.value.path == "tool.approach"
    with pytest.raises(mech.ModelError):
        mech.evaluate_batch(block(), {}, isolated=np.bool_(True))


def test_optical_frames_intervals_pose_and_requirements(np):
    pose = mech.Frame(x=tuple(-np.array([1.0, 0.0, 0.0])), origin=[np.int16(1), 0, 0])
    same(pose.point((np.float64(1), np.int8(2), 3)), (0.0, -2.0, 3.0))
    same(
        mech.Frame.axis_angle([0, 0, np.int8(1)], np.float32(90)).to_dict(),
        mech.Frame.axis_angle([0, 0, 1], 90).to_dict(),
    )
    p = mech.build(block(np.uint8(4)))
    other = mech.build(block(4))
    assert p.design_id == other.design_id
    z = np.cumsum([-1.0, 6.0])
    same(
        mech.material_intervals(p, [2, 2, z[0]], (2, 2, z[1])),
        mech.material_intervals(other, [2, 2, -1], [2, 2, 5]),
    )
    same(
        mech.section(p, mech.Frame((0, 0, 2)), deflection_mm=np.float32(0.125)),
        mech.section(other, mech.Frame((0, 0, 2)), deflection_mm=0.125),
    )
    same(p.report(wall(np.int32(1))), other.report(wall()))
    with pytest.raises(mech.ModelError) as caught:
        p.report(wall(np.float64(1)))
    assert caught.value.path == "checks[0].interval_count"
    slider = mech.Assembly(mech.example("slider.json"))
    policy = mech.example("stroke.json")
    policy["checks"] = [{**policy["checks"][1], "segments": np.uint16(4)}]
    same(
        slider.report(policy, positions={"slide": np.float32(10)}),
        slider.report(normalize_numbers(policy), positions={"slide": 10}),
    )


@pytest.mark.parametrize("cache_type", [mech.FeatureCache, mech.DesignSession])
def test_cache_reuse_precision_and_rollback(np, cache_type):
    cache = cache_type(max_features=np.uint32(1))
    first, built = cache.evaluate(block())
    assert built["built"]
    with pytest.raises(mech.ModelError):
        cache.evaluate(block(np.float32(math.nan)))
    repeat, reused = cache.evaluate(block(np.float32(4)))
    same(repeat, first)
    assert reused["reused"] and not reused["built"]
    difference = np.nextafter(np.float32(4), np.float32(5))
    changed, stats = cache.evaluate(block(), overrides={"width": difference})
    same(changed, mech.build(block(float(difference))).report())
    assert changed["design_id"] != first["design_id"]
    assert stats["built"] and not stats["reused"] and stats["entries"] == 1
    for bad in (np.bool_(True), np.float64(1), np.int32(-1)):
        with pytest.raises(mech.ModelError):
            cache_type(max_features=bad)


def test_project_and_editable_sources_keep_token_types_and_ownership(np):
    part = block(np.int32(4))
    part["features"][0]["origin"] = (np.float32(0), 0, 0)
    project = {
        "schema": "os-mech/project/1",
        "units": "mm",
        "parameters": {"x": np.float16(4)},
        "model": part,
    }
    expected = normalize_numbers(project)
    compiled = mech.compile_project(project)
    same(compiled, mech.compile_project(expected))
    assert type(compiled["document"]["parameters"]["width"]) is int
    expected["model"]["parameters"]["width"] = 4.0
    assert (
        mech.compile_project(expected)["context"]["project_id"] != compiled["context"]["project_id"]
    )
    assert mech.evaluate(project)["design_id"] == mech.evaluate(expected)["design_id"]
    same(mech.explain(project), mech.explain(normalize_numbers(project)))
    same(mech.workspace(part), mech.workspace(normalize_numbers(part)))
    same(
        mech.revision(part, overrides={"width": np.float16(4)}).design,
        expected["model"],
    )
    same(
        mech.body_assembly(part, {"body": "box"}),
        mech.body_assembly(normalize_numbers(part), {"body": "box"}),
    )
    compiled["document"]["features"][0]["origin"][0] = 10
    assert type(part["features"][0]["origin"][0]) is np.float32


def test_workflow_and_worker_share_the_exact_request(np):
    seed = 2**63 - 1
    policy = {
        "schema": "os-mech/tolerances/1",
        "units": "mm",
        "dimensions": {"x": {"nominal_mm": np.float32(4), "minus_mm": 0, "plus_mm": 0.25}},
        "samples": np.uint16(3),
        "seed": np.int64(seed),
    }
    job = {
        "schema": "os-mech/workflow/1",
        "units": "mm",
        "inputs": {"policy": policy},
        "steps": [
            {
                "id": "sample",
                "op": "tolerance_report",
                "args": {"spec": {"$from": ["inputs", "policy"]}},
            }
        ],
    }
    expected = mech.run_task(normalize_numbers(job))
    same(mech.run_task(job), expected)
    same(mech.isolated_task(job, max_output_bytes=np.int64(1_000_000)), expected)
    assert expected["outputs"]["sample"]["sample_summary"]["seed"] == seed
    policy["seed"] = np.uint64(seed + 1)
    assert mech.run_task(job)["steps"][0]["error"]["code"] == "resource_limit"
    policy["seed"] = np.float64(1)
    assert mech.run_task(job)["steps"][0]["error"]["code"] == "invalid_number"
    policy["seed"] = np.bool_(True)
    with pytest.raises(mech.ModelError) as caught:
        mech.run_task(job)
    assert caught.value.path == "inputs.policy.seed"


@pytest.mark.parametrize("isolated", [False, True])
def test_batch_invalid_candidate_does_not_contaminate_following_rows(np, isolated):
    batch = {
        "schema": "os-mech/batch/1",
        "units": "mm",
        "candidates": [
            {"id": str(i), "overrides": {"width": x}}
            for i, x in enumerate((4, np.float32(4), np.float32(math.nan), np.int64(4)))
        ],
    }
    budget = (
        {"timeout_s": np.float64(30), "max_output_bytes": np.uint32(1_000_000)} if isolated else {}
    )
    result = mech.evaluate_batch(
        block(np.int16(4)),
        batch,
        isolated=isolated,
        requirements=wall(np.int64(1)),
        max_features=np.int64(2),
        **budget,
    )
    native(result)
    first, second, bad, last = result["results"]
    assert first["report"] == second["report"] == last["report"]
    assert bad["error"]["path"] == "candidates[2].overrides.width"
    assert second["cache"]["reused"] == last["cache"]["reused"] == ["box"]
    assert type(batch["candidates"][1]["overrides"]["width"]) is np.float32
