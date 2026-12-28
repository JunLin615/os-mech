import math
from copy import deepcopy

import pytest

from os_mech import (
    Assembly,
    FeatureCache,
    KernelError,
    ModelError,
    array_frames,
    body_assembly,
    build,
    build_bodies,
    compare,
)
from os_mech.model import resolve


def doc(*features, **params):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "parameters": params,
        "features": list(features),
        "result": features[-1]["id"],
    }


STOCK = {"id": "stock", "op": "box", "origin": [0, 0, 0], "size": [20, 10, 4]}
CUTTER = {"id": "cutter", "op": "cylinder", "origin": [3, 5, -1], "radius": 1, "height": 6}


@pytest.mark.parametrize(
    ("node", "exact"),
    [
        (dict(op="sphere", center=[1, 0, 0], radius=3), 36 * math.pi),
        (dict(op="cone", origin=[0, 0, 0], radii=[3, 0], height=4), 12 * math.pi),
        (dict(op="cone", origin=[0, 0, 0], radii=[1, 3], height=3), 13 * math.pi),
    ],
)
def test_primitive(node, exact):
    assert build(doc(dict(id="p", **node))).volume_mm3 == pytest.approx(exact)


def test_pattern_and_dependency():
    data = doc(
        STOCK,
        {**CUTTER, "radius": "$bore"},
        dict(
            id="row",
            op="pattern",
            source="stock",
            tool="cutter",
            mode="cut",
            placements=array_frames(4, step=(4, 0, 0)),
        ),
        bore=1,
    )
    cache = FeatureCache()
    _, _ = cache.evaluate(data)
    report, stats = cache.evaluate(data, overrides={"bore": 1.5})
    assert stats["built"] == ["cutter", "row"]
    assert report["volume_mm3"] == pytest.approx(800 - 36 * math.pi)
    assert compare(build(data), build(data, overrides={"bore": 1.5}))["affected_features"] == [
        "cutter",
        "row",
    ]
    assert resolve(resolve(data)) == resolve(data)


def test_cut_many_and_related_features():
    data = doc(
        STOCK,
        CUTTER,
        dict(id="flip", op="mirror", source="cutter", point=["$mid", 0, 0], normal=[1, 0, 0]),
        dict(id="both", op="combine", source="stock", tools=["cutter", "flip"], mode="cut"),
        dict(id="hot", op="scale", center=[0, 0, 0], source="both", factor=2),
        mid=10,
    )
    part = build(data)
    assert part.volume_mm3 == pytest.approx((800 - 8 * math.pi) * 8)
    cache = FeatureCache()
    cache.evaluate(data)
    report, stats = cache.evaluate(data, overrides={"mid": 11})
    assert stats["built"] == ["flip", "both", "hot"]
    assert report["volume_mm3"] == pytest.approx(part.volume_mm3)
    assert compare(part, build(data, overrides={"mid": 11}))["affected_features"] == stats["built"]


def test_radial_tool():
    moves = array_frames(4, pivot=(7, 5, 0), angle_deg=90)
    data = doc(
        STOCK,
        {**CUTTER, "radius": 0.5},
        dict(id="p", op="pattern", source="stock", tool="cutter", mode="cut", placements=moves),
    )
    assert build(data).volume_mm3 == pytest.approx(800 - 4 * math.pi)


def split():
    cutter = dict(id="gap", op="box", origin=[9, -1, -1], size=[2, 12, 6])

    def side(name, x):
        return dict(
            id=name, op="fragment", source="stock", mode="cut", tools=["gap"], point=[x, 5, 2]
        )

    return doc(STOCK, cutter, side("west", 2), side("east", 18))


def test_shared_bodies():
    data = split()
    before = deepcopy(data)
    outputs = {"one": "west", "two": "east"}
    bodies = build_bodies(data, outputs)
    assert [p.volume_mm3 for p in bodies.values()] == pytest.approx([360, 360])
    assert bodies["one"].inspect()["bounds_mm"]["max"][0] == 9
    assert bodies["two"].inspect()["bounds_mm"]["min"][0] == 11
    scene = Assembly(body_assembly(data, outputs))
    assert len(scene.step_bytes()) > 100
    assert scene.parts["west"].volume_mm3 == pytest.approx(360)
    assert data == before


@pytest.mark.parametrize("x", [0, 10, 21])
def test_no_order_dependent_selection(x):
    data = split()
    data["features"][-1]["point"][0] = x
    with pytest.raises(KernelError) as info:
        build(data)
    assert info.value.feature == "east"


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("tools", []),
        ("tools", ["gap", "gap"]),
        ("tools", ["stock"]),
        ("mode", "drill"),
        ("tools", ["ghost"]),
    ],
)
def test_invalid_tool(field, value):
    data = split()
    data["features"][-1][field] = value
    with pytest.raises(ModelError):
        resolve(data)
