"""Physical dimensions must survive changing only the parameter speed of a NURBS."""

import math
from io import BytesIO

import pytest
from OCP.BRepTools import BRepTools

from os_mech import (
    DesignSession,
    Frame,
    ModelError,
    audit,
    build,
    catalog,
    import_cad,
    section,
    workspace,
)


def design(**f):
    return dict(
        schema="os-mech/design/1", units="mm", result="solid", features=[dict(id="solid", **f)]
    )


def prism(w):
    corners = [[0, 0], [10, 0], [10, 10], [0, 10]]
    lines = [
        dict(degree=1, poles=[p, corners[(i + 1) % 4]], weights=[1, w])
        for i, p in enumerate(corners)
    ]
    return design(op="spline_extrude", z=0, height=5, curves=lines)


def slab(w):
    skin = dict(
        u_degree=1,
        v_degree=1,
        poles=[[[i, j, 0] for j in (0, 10)] for i in (0, 10)],
        weights=[[1, 1], [w, w]],
    )
    return design(op="surface_thicken", surface=skin, thickness=5)


def check_box(part):
    assert part.volume_mm3 == pytest.approx(500, abs=1e-5)
    faces = part.inspect()["faces"]
    assert sorted(f["area_mm2"] for f in faces) == pytest.approx([50] * 4 + [100] * 2, abs=1e-5)
    assert sorted(f["centroid_mm"][2] for f in faces) == pytest.approx(
        [0] + [2.5] * 4 + [5], abs=1e-6
    )
    for i in range(2):
        assert sorted(f["centroid_mm"][i] for f in faces) == pytest.approx(
            [0] + [5] * 4 + [10], abs=1e-6
        )


@pytest.mark.parametrize("shape", [prism, slab])
@pytest.mark.parametrize("weight", [1, 10, 100])
def test_area_volume_centre_and_import_diagnostics_do_not_depend_on_weight(shape, weight):
    part = build(shape(weight))
    check_box(part)
    if weight != 100:
        return
    stream = BytesIO()
    BRepTools.Write_s(part._shape, stream)
    for fmt, data in [("brep", stream.getvalue()), ("step", part.step_bytes())]:
        imported = import_cad(data, format=fmt, units="mm")
        diagnostics = imported["diagnostics"][0]
        for when in ["before", "after"]:
            assert diagnostics[when]["signed_volume_mm3"] == pytest.approx(500, abs=1e-5)
        check_box(build(imported["document"]))


def test_section_and_edge_catalog_in_extreme_parametrization():
    part = build(prism(10000))
    check_box(part)
    edges = [
        r["signature"]["length_mm"] for r in catalog(part)["references"] if r["kind"] == "edge"
    ]
    assert sorted(edges) == pytest.approx([5] * 4 + [10] * 8, abs=1e-7)
    report = section(part, Frame(origin=(0.0, 0.0, 2.5)))
    assert report["area_mm2"] == pytest.approx(100, abs=1e-6)
    assert report["perimeter_mm"] == pytest.approx(40, abs=1e-6)
    assert report["regions"][0]["centroid_mm"] == pytest.approx([5, 5], abs=1e-6)


@pytest.mark.parametrize("k", [1, 10])
def test_quarter_circle_and_thickened_surface_invariant_under_projective_reparametrization(k):
    points = [[10, 0], [10, 10], [0, 10]]
    weights = [1, k / math.sqrt(2), k * k]
    arc = dict(degree=2, poles=points, weights=weights)
    body = build(
        design(
            op="spline_extrude",
            z=0,
            height=3,
            curves=[arc, dict(degree=1, poles=[[0, 10], [0, 0]])],
        )
    )
    assert body.volume_mm3 == pytest.approx(75 * math.pi, abs=1e-6)
    side = next(f for f in body.inspect()["faces"] if 45 < f["area_mm2"] < 49)
    assert side["area_mm2"] == pytest.approx(15 * math.pi, abs=1e-6)
    assert side["centroid_mm"] == pytest.approx([20 / math.pi, 20 / math.pi, 1.5], abs=1e-7)
    skin = dict(
        u_degree=2,
        v_degree=1,
        poles=[[[*p, 0], [*p, 5]] for p in points],
        weights=[[w, w] for w in weights],
    )
    wall = build(design(op="surface_thicken", surface=skin, thickness=1))
    assert wall.volume_mm3 == pytest.approx(5 * math.pi * 21 / 4, abs=1e-5)
    for face, r in zip(
        sorted(wall.inspect()["faces"], key=lambda f: f["area_mm2"])[-2:], (10, 11), strict=True
    ):
        assert face["area_mm2"] == pytest.approx(5 * r * math.pi / 2, abs=1e-6)
        assert face["centroid_mm"] == pytest.approx(
            [2 * r / math.pi, 2 * r / math.pi, 2.5], abs=1e-7
        )


def test_quadratic_curve_below_minimum_blocks_publication():
    s = 0.088
    curves = [
        dict(degree=2, poles=[[0, 0], [s, 7 * s], [2 * s, -6 * s]]),
        dict(degree=1, poles=[[2 * s, -6 * s], [2 * s, -50 * s], [-50 * s, -50 * s], [-50 * s, 0]]),
    ]
    doc = design(op="spline_extrude", z=0, height=50 * s, curves=curves)

    # Integrate the speed of x=2st, y=s(14t-20t²) about the turning point.
    def primitive(t):
        return t * math.hypot(1, 20 * t) + math.asinh(20 * t) / 20

    exact = s * (primitive(0.35) + primitive(0.65))
    side = min(f["area_mm2"] for f in build(doc).inspect()["faces"])
    assert side == pytest.approx(exact * 50 * s, abs=1e-9)
    policy = dict(
        schema="os-mech/audit/1",
        units="mm",
        screen=dict(minimum_edge_mm=1),
        required=["small_edges"],
    )
    report = audit(build(doc), policy)
    row = next(x for x in report["checks"] if x["kind"] == "small_edges")
    assert row["shortest"]["length_mm"] == pytest.approx(exact, abs=1e-9)
    assert row["status"] == report["status"] == "fail"
    assert not DesignSession().evaluate(doc, policy)[1]["published"]
    with pytest.raises(ModelError, match="audit pass"):
        workspace(doc, policy)


@pytest.mark.parametrize("x", [0, 10, -10])
def test_edge_limit_at_equality_tolerates_only_arithmetic_roundoff(x):
    policy = dict(
        schema="os-mech/audit/1",
        units="mm",
        screen=dict(minimum_edge_mm=0.2, sample_walls=False),
        required=["small_edges"],
    )
    for width, expected in [(0.2, "pass"), (0.2 - 1e-10, "fail")]:
        block = design(op="box", origin=[x, 1, 0], size=[width, 2, 2])
        assert audit(block, policy)["status"] == expected
