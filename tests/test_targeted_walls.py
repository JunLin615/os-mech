"""Analytic webs, actual trims and bounded automatic sampling."""

from math import dist
from pathlib import Path
from unittest.mock import patch

import pytest

from os_mech import Frame, audit, build, evaluate, loads
from os_mech.sections import material_intervals

STOCK = dict(id="slab", op="box", origin=[0, 0, 0], size=[40, 34, 7])
PITCH = Frame.axis_angle((0, 0, 1), 22.5, (13.7, 11.5, 0))
POSE = Frame.axis_angle((3, 1, 2), 37, (2, 1, -3))


def design(*features):
    return dict(
        schema="os-mech/design/1", units="mm", features=list(features), result=features[-1]["id"]
    )


def cylinder(name, origin, radius=2, height=12, **kw):
    return dict(id=name, op="cylinder", origin=origin, radius=radius, height=height, **kw)


def cut(name, left, right):
    return dict(id=name, op="cut", left=left, right=right)


def placed(body, frame=POSE):
    return design(
        *body["features"],
        dict(id="placed", op="transform", source=body["result"], frame=frame.to_dict()),
    )


def drilled(points):
    return design(
        STOCK,
        cylinder("drill", [0, 0, -1]),
        dict(
            id="holes",
            op="pattern",
            source="slab",
            tool="drill",
            mode="cut",
            placements=[Frame(p).to_dict() for p in points],
        ),
    )


def plate(gap=0.2):
    return drilled([PITCH.origin, PITCH.point((4 + gap, 0, 0))])


def policy(**screen):
    return dict(schema="os-mech/audit/1", units="mm", screen=screen)


def walls(report):
    return next(r for r in report["checks"] if r["kind"] == "sampled_walls")


def measure(body, minimum=0.5, budget=256):
    return walls(audit(body, policy(minimum_wall_mm=minimum, grid=0, budget=budget)))


def test_off_axis_web_is_measured_in_automatic_audits():
    body = plate()
    report = evaluate(body, policy(minimum_wall_mm=0.5, grid=3, budget=256))
    row = walls(report)
    assert report["status"] == row["status"] == "fail"
    assert report["coverage"]["sampled"] == ["sampled_walls"]
    assert "global_walls" in report["coverage"]["unchecked"]
    assert not row["truncated"] and not row["unresolved"]
    span = row["thinnest"]
    assert span in row["violations"]
    assert span["thickness_mm"] == pytest.approx(0.2)
    ends = sorted([span["entry_mm"], span["exit_mm"]])
    assert ends[0] == pytest.approx(PITCH.point((2, 0, 3.5)))
    assert ends[1] == pytest.approx(PITCH.point((2.2, 0, 3.5)))
    assert span["end_mm"] - span["start_mm"] == pytest.approx(dist(*ends))

    survey = walls(audit(body))
    assert survey["thinnest"]["thickness_mm"] == pytest.approx(0.2)
    assert survey["status"] == "not_run" and survey["minimum_mm"] is None
    assert not survey["violations"]
    with patch("os_mech._screen.web_probes", side_effect=AssertionError):
        disabled = audit(body, policy(sample_walls=False))
    assert "sampled_walls" in disabled["coverage"]["unchecked"]
    assert all(r["kind"] != "sampled_walls" for r in disabled["checks"])


@pytest.mark.parametrize("gap, status", [(0.8, "pass"), (0.5, "pass"), (0.5 - 1e-10, "fail")])
def test_measured_web_uses_the_existing_numeric_limit(gap, status):
    row = measure(plate(gap))
    assert row["status"] == status
    assert row["thinnest"]["thickness_mm"] == pytest.approx(gap, abs=1e-12)


def test_distant_rotated_plate_retains_limit_and_world_witnesses():
    pose = Frame.axis_angle((3, 1, 2), 37, (1000, 500, -300))
    row = measure(placed(plate(0.5), pose))
    assert row["status"] == "pass"
    span = row["thinnest"]
    assert span["thickness_mm"] == pytest.approx(0.5, abs=5e-13)
    ends = sorted(pose.inverse().point(span[key]) for key in ("entry_mm", "exit_mm"))
    assert ends[0] == pytest.approx(PITCH.point((2, 0, 3.5)))
    assert ends[1] == pytest.approx(PITCH.point((2.5, 0, 3.5)))


def test_opposed_blind_holes_use_shared_depth_after_rigid_placement():
    def blind(depth):
        down = Frame(PITCH.point((4.2, 0, 8)), z=(0, 0, -1))
        return placed(
            design(
                STOCK,
                cylinder("a", [13.7, 11.5, -1], 1.3, depth),
                cut("first", "slab", "a"),
                cylinder("b", [0, 0, 0], 2.7, depth, frame=down.to_dict()),
                cut("second", "first", "b"),
            )
        )

    # At 4.8 mm the cutters overlap only for local Z in [3.2, 3.8].
    hit = measure(blind(4.8))
    assert hit["status"] == "fail"
    assert hit["thinnest"]["thickness_mm"] == pytest.approx(0.2)
    assert POSE.inverse().point(hit["thinnest"]["entry_mm"])[2] == pytest.approx(3.5)
    separated = measure(blind(4.1))
    assert separated["status"] == "pass" and not separated["violations"]


@pytest.mark.parametrize("exterior", ["cylinder", "plane"])
def test_eccentric_bore_to_exterior_without_a_convenient_diameter(exterior):
    if exterior == "cylinder":
        blank = cylinder("slab", [0, 0, 0], 10, 7)
        center = Frame.axis_angle((0, 0, 1), 22.5).point((7.8, 0, -1))
    else:
        blank, center = STOCK, [2.2, 11.5, -1]
    body = placed(design(blank, cylinder("tool", center), cut("hole", "slab", "tool")))
    row = measure(body, budget=1)
    assert row["lines"] == 1 and row["truncated"]
    assert row["status"] == "fail"
    assert row["thinnest"]["thickness_mm"] == pytest.approx(0.2)


def test_a_slot_may_remove_the_middle_or_the_entire_web():
    def slot(z, height):
        tool = dict(
            id="tool",
            op="box",
            origin=[1, -1.55, z],
            size=[2.2, 3.1, height],
            frame=PITCH.to_dict(),
        )
        return design(*plate()["features"], tool, cut("slotted", "holes", "tool"))

    partial = measure(slot(3, 1))
    assert partial["status"] == "fail"
    assert partial["thinnest"]["thickness_mm"] == pytest.approx(0.2)
    assert not 3 <= partial["thinnest"]["entry_mm"][2] <= 4
    opened = measure(slot(-1, 9))
    assert not opened["violations"] and "ambiguous_web" not in opened["unresolved"]


def test_unresolved_close_crossings_are_not_an_analytic_failure():
    row = measure(plate(1.5e-6), minimum=0.1)
    assert row["status"] == "unknown" and row["unresolved"]
    assert not row["violations"] and row["thinnest"]["thickness_mm"] > 0.1


def test_a_cross_drill_interrupts_the_proposed_web():
    frame = Frame(PITCH.point((2.75, -20, 3.5)), x=PITCH.x, z=PITCH.y)
    tool = cylinder("vent", [0, 0, 0], 0.3, 65, frame=frame.to_dict())
    body = design(*plate(1.5)["features"], tool, cut("vented", "holes", "vent"))
    row = measure(body, minimum=0.1, budget=1)
    assert row["unresolved"] == {"ambiguous_web": 1}
    assert row["thinnest"] is None and row["interval_count"] == 0
    assert row["status"] == "unknown" and not row["violations"]


@pytest.mark.parametrize("distance", [1.999, 2.0])
def test_extending_the_web_probe_would_graze_a_remote_boss(distance):
    frame = Frame.axis_angle((0, 0, 1), 22.5)
    body = design(
        dict(id="blank", op="box", origin=[0, -10, 0], size=[20, 17, 7]),
        dict(id="bridge", op="box", origin=[18, 1, 0], size=[8, 4, 2]),
        dict(id="base", op="fuse", left="blank", right="bridge"),
        cylinder("boss", [26, distance, 0], 2, 7),
        dict(id="body", op="fuse", left="base", right="boss"),
        cylinder("a", [5.7, 0, -1]),
        cut("port", "body", "a"),
        cylinder("b", [10.4, 0, -1]),
        cut("ports", "port", "b"),
    )
    part = build(placed(body, frame))
    full = material_intervals(part, frame.point((-5, 0, 3.5)), frame.point((33, 0, 3.5)))
    if distance == 2:
        assert full["status"] == "unknown"
    else:
        assert full["intervals"][-1]["thickness_mm"] < 0.13
    row = measure(part)
    assert not row["violations"] and row["thinnest"]["thickness_mm"] == pytest.approx(0.7)


def test_both_pair_scan_and_actual_probes_are_bounded():
    from os_mech import _screen, _wall_targets

    body = drilled([(5 + x * 5, 5 + y * 5, 0) for x in range(5) for y in range(5)])
    with (
        patch.object(_wall_targets, "_target", wraps=_wall_targets._target) as targets,
        patch.object(_screen, "probe", wraps=_screen.probe) as probes,
    ):
        row = measure(body, budget=1)
    assert targets.call_count == 32
    assert probes.call_count == row["lines"] == 1
    assert row["status"] == "unknown" and row["truncated"]


def test_filleted_housing_has_real_two_mm_walls():
    path = Path(__file__).parents[1] / "examples" / "housing.json"
    row = measure(loads(path.read_text(encoding="utf8")), minimum=1.9)
    assert not row["violations"]
    assert row["thinnest"]["thickness_mm"] == pytest.approx(2)
