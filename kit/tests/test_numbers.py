"""Public kit requests, direct calls and returned geometry share native numeric types."""

import json
import math
from decimal import Decimal
from fractions import Fraction

import pytest

import os_mech_kit as kit
from os_mech import ModelError, build

np = pytest.importorskip("numpy")


def converted(data):
    """Build caller-side NumPy inputs equivalent to a known good Python example."""
    if type(data) is int:
        return np.int32(data)
    if type(data) is float:
        return np.float64(data)
    if type(data) is list:
        return [converted(item) for item in data]
    if type(data) is dict:
        return {key: converted(item) for key, item in data.items()}
    return data


def check(actual, expected):
    assert json.dumps(actual, allow_nan=False, sort_keys=True) == json.dumps(
        expected, allow_nan=False, sort_keys=True
    )
    stack = [actual]
    while stack:
        value = stack.pop()
        if type(value) is dict:
            stack.extend(value.values())
        elif type(value) in (tuple, list):
            stack.extend(value)
        else:
            assert type(value) in (int, float, bool, str, type(None))


@pytest.mark.parametrize(
    "op",
    [
        "thread",
        "hardware",
        "hex_driver",
        "driver_access",
        "process_check",
        "material",
        "expansion",
        "hole_tool",
        "cut_hole",
    ],
)
def test_direct_and_dispatched_inputs_preserve_ids_and_result_types(op):
    example = kit.example(op)
    request = converted(example)
    expected = kit.run(example)
    check(kit.run(request), expected)
    expected.pop("request_id")
    check(getattr(kit, op)(**request["args"]), expected)


def test_unsigned_dimensions_are_native_before_arithmetic_and_geometry():
    item = kit.example("driver_access")["args"]["item"]
    raw = {
        **item,
        "length_mm": np.uint8(12),
        "head_height_mm": np.uint16(3),
        "socket_af_mm": np.float32(2.5),
    }
    with np.errstate(over="raise"):
        actual = kit.hardware(raw, socket_depth_mm=np.float32(1.5), socket_phase_deg=np.int16(15))
    expected = kit.hardware(item, socket_depth_mm=1.5, socket_phase_deg=15)
    check(actual, expected)
    assert actual["design"]["features"][0]["profile"][0][1] == -12
    assert build(actual["design"]).design_id == build(expected["design"]).design_id
    assert type(raw["length_mm"]) is np.uint8
    actual["spec"]["length_mm"] = 1
    assert raw["length_mm"] == 12


def test_custom_thread_and_material_records_are_normalized_before_reuse():
    spec = {
        "name": "custom",
        "source": "test",
        "major_mm": np.uint8(3),
        "pitch_mm": np.float32(0.5),
    }
    callout = kit.thread(spec, starts=np.uint8(2), turns=np.float16(4))
    check(callout, kit.thread({**spec, "major_mm": 3, "pitch_mm": 0.5}, starts=2, turns=4.0))
    assert callout["travel_mm"] == 4.0
    material = {
        "name": "custom",
        "source": "test",
        "stock": "bar",
        "revision": "v1",
        "density_kg_m3": 2700,
        "cte_um_m_k": 20.0,
        "interval_c": [-20, 100],
    }
    check(kit.material(converted(material)), kit.material(material))
    with pytest.raises(ModelError, match="tolist") as invalid:
        kit.material({**material, "interval_c": np.array([-20, 100])})
    assert invalid.value.path == "material_id.interval_c"
    check(
        kit.expansion(converted(material), np.float32(5), np.int16(20), np.float16(25)),
        kit.expansion(material, 5, 20, 25),
    )


def test_counts_are_strict_and_source_integer_tokens_are_preserved(box):
    request = kit.example("thread")
    request["args"]["turns"] = np.int64(2)
    integer = kit.run(request)
    request["args"]["turns"] = 2
    check(integer, kit.run(request))
    request["args"]["turns"] = np.float64(2)
    assert kit.run(request)["request_id"] != integer["request_id"]
    limits = {"extrusion_mm": 0.4, "overhang_deg": 45, "perimeters": 2}
    check(
        kit.process_check(box(), "fdm", converted(limits)), kit.process_check(box(), "fdm", limits)
    )
    for count in (
        0,
        -1,
        True,
        np.bool_(True),
        np.float64(2),
        np.float32(2.5),
        np.timedelta64(2, "ns"),
    ):
        with pytest.raises(ModelError):
            kit.thread("SM1", starts=count)
        with pytest.raises(ModelError):
            kit.process_check(box(), "fdm", {**limits, "perimeters": count})


def test_foreign_numbers_arrays_and_nonfinite_data_are_rejected():
    for value in (
        True,
        np.bool_(True),
        np.float64(math.inf),
        np.float16(math.nan),
        np.array(1),
        np.timedelta64(2, "ns"),
        np.complex64(2),
        Fraction(1, 2),
        Decimal("2"),
    ):
        with pytest.raises(ModelError) as invalid:
            kit.thread("SM1", turns=value)
        assert invalid.value.path == "turns"
        req = kit.example("thread")
        req["args"]["turns"] = value
        with pytest.raises(ModelError):
            kit.run(req)
    with pytest.raises(ModelError, match="tolist") as invalid:
        kit.driver_access(**kit.example("driver_access")["args"], offset_mm=np.zeros(2))
    assert invalid.value.path == "offset_mm"
