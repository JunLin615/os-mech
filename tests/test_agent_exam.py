"""Exercise the evaluator independently of any archived solution script."""

import io
import json
import math
import subprocess
import sys
from pathlib import Path

import pytest
from OCP.BRep import BRep_Builder
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.TopoDS import TopoDS_Compound

from os_mech import build, import_cad

EXAM = Path(__file__).resolve().parents[1] / "benchmarks" / "agent_exam"


@pytest.fixture
def grader(monkeypatch):
    monkeypatch.syspath_prepend(str(EXAM))
    import grader

    return grader


def _step(bodies):
    """Use an unnamed compound in reverse order so no instance labels are available."""
    from oracle.geometry import as_solid

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    for shape in reversed(bodies):
        builder.Add(compound, as_solid(shape))
    stream = io.BytesIO()
    writer = STEPControl_Writer()
    assert writer.Transfer(compound, STEPControl_AsIs) == IFSelect_RetDone
    assert writer.WriteStream(stream) == IFSelect_RetDone
    return stream.getvalue()


def _examples(name, stock):
    from oracle.enclosure import _band, _base_cuts
    from oracle.geometry import Y, Z, box, cut, fuse, rotate, translate, vertical
    from oracle.grip import _jaw_stock
    from oracle.optics import C, _barrel, _cell, _fork, _ring

    if name == "offset-barrel":
        # Clock the drill pattern away from both principal planes.
        holes = [(1 + s * 5.55, -1 + s * 7.4) for s in (-1, 1)]
        return [_barrel(), vertical(1, -1, 10, 3, 7), _ring(holes, 10.25, 7.15, 9.15)]
    if name == "fixture-bridge":
        return [
            cut(
                box(-32, 32, -20, 20, 0, 12),
                vertical(3, -1, 6.4, -1, 13),
                vertical(19, -10, 2.25, -1, 2.9),
                vertical(-20, -9, 3.25, -1, 3.4),
                vertical(22, 6, 2.75, 8.1, 13),
                box(-6.25, 10.25, 8.75, 15.25, 7.6, 13),
            )
        ]
    if name == "tilt-cell":
        # Pin bases just inside the rim leave small visible planar patches.
        cell = rotate(_cell((11.88, 11.90)), (0, 0, 0), Y, 15)
        return [translate(_fork(11), *C), translate(cell, *C)]
    if name == "gasket-case":
        stock["free"] = _band(77, 51, 71, 45, -9, -7)
        holes = [vertical(x, y, 1.7, -1, 28) for x in (-42, 42) for y in (-29, 29)]
        return [
            cut(
                box(-46, 46, -33, 33, 0, 24),
                *holes,
                _band(78, 52, 70, 44, 22.4, 25),
                box(-33, 33, -20, 20, 3, 25),
            ),
            _band(77.75, 51.75, 70.25, 44.25, 22.4, 24),
            cut(box(-46, 46, -33, 33, 24, 27), *holes),
        ]
    if name == "parallel-grip":
        channel = cut(box(-33, 33, -13, 13, 0, 5), box(-31, 31, -2.5, 2.5, 0.5, 6))
        right = translate(cut(_jaw_stock(), box(-1, 7, 3, 7, 5, 13)), x=10)
        return [
            fuse(channel, vertical(19, 5, 1.5, 4, 12)),
            rotate(right, (0, 0, 0), Z, 180),
            right,
            box(-10, 10, -5, 5, 14, 20),
        ]
    if name == "duct-bracket":
        blank = fuse(box(0, 80, 0, 50, 0, 4), box(0, 80, 46, 50, 3, 28))
        return [cut(blank, box(8, 46, 45, 51, 10, 22), *_base_cuts().values())]
    assert name == "step-rework"
    return [
        cut(
            stock["donor"],
            vertical(39, -14, 1.5, 2, 12),
            vertical(21, -14, 6, 9, 12),
            vertical(21, -14, 4, 2, 12),
        )
    ]


TASKS = json.loads((EXAM / "tasks.json").read_bytes())["tasks"]


@pytest.mark.parametrize("name", [t["id"] for t in TASKS])
def test_alternatives_and_isolated_controls(grader, name):
    assert len(TASKS) == len(grader.CASES) == 7
    case = grader.CASES[name]
    fixtures = {Path(f).stem: s for f, s in grader.make_stock.make_solids()} if case.sources else {}
    data = _step(_examples(name, fixtures))
    parts = grader.order(grader.read_step(data, case.count))
    r = grader.Report()
    case.measure(r, parts, fixtures)
    assert r.status == "pass", {k: v for k, v in r.checks.items() if v["status"] != "pass"}
    result = grader.control(case, data, fixtures, r)
    assert result["rejected"], result
    checks = result["checks"]
    if name == "offset-barrel":
        assert checks["front_barrel"]["intersection_mm3"] == 0
        assert checks["front_barrel"]["gap_mm"] == pytest.approx(0.15)
    elif name == "fixture-bridge":
        assert checks["far_key_sides"]["minimum_gap_mm"] == pytest.approx(0.05)
    elif name == "tilt-cell":
        assert checks["beam_fork_0"]["gap_mm"] == pytest.approx(3)
        assert checks["beam_fork_15"]["intersection_mm3"] > 0
    elif name == "parallel-grip":
        assert checks["right_sensor_44"]["gap_mm"] == pytest.approx(1.5)
        assert checks["right_sensor_32"]["intersection_mm3"] > 0
    elif name == "gasket-case":
        assert checks["underseal_stock_mm3"]["observed"] == 0
    elif name == "duct-bracket":
        assert checks["run"]["gap_mm"] == pytest.approx(0.5)
        assert checks["run"]["intersection_mm3"] == 0
        assert checks["volume_mm3"]["observed"] == pytest.approx(r.checks["volume_mm3"]["observed"])
    else:
        assert checks["upper_recess"]["upper_probe_solid"] is True
        assert checks["upper_recess"]["lower_probe_solid"] is False


def _command(*args):
    return subprocess.run(
        [sys.executable, "-I", "-B", *args], capture_output=True, text=True, timeout=60
    )


def test_custody_replay_evidence_and_failure_modes(grader, tmp_path):
    issued = tmp_path / "stock"
    result = _command(EXAM / "make_stock.py", issued)
    assert result.returncode == 0, result.stderr
    assert _command(EXAM / "make_stock.py", issued, "--verify").returncode == 0
    name = "step-rework"
    folder = tmp_path / name
    folder.mkdir()
    marker = folder / "unexpected"
    (folder / "solve.py").write_text(
        "from pathlib import Path\nPath(__file__).with_name('unexpected').touch()"
    )
    donor = (issued / "donor.step").read_bytes()
    doc = import_cad(donor, format="step", units="mm")["document"]
    tools = [
        {"id": "a", "op": "cylinder", "origin": [21, -14, 2], "radius": 4, "height": 10},
        {"id": "b", "op": "cylinder", "origin": [21, -14, 9], "radius": 6, "height": 4},
        {"id": "c", "op": "cylinder", "origin": [39, -14, 2], "radius": 1.5, "height": 10},
    ]
    finish = {
        "id": "final",
        "op": "combine",
        "source": doc["result"],
        "mode": "cut",
        "tools": ["a", "b", "c"],
    }
    doc["features"].extend([*tools, finish])
    doc["result"] = "final"
    data = build(doc).step_bytes()
    (folder / "result.step").write_bytes(data)
    (folder / "design.json").write_text(json.dumps(doc))
    proof = {
        "source_sha256": {"donor": grader.digest(donor)},
        "claims": {
            "removed_mm3.observed": 114 * math.pi,
            "recess_floor_mm2.observed": 20 * math.pi,
            "recess_floor_mm2.z_mm": 9,
            "only_authorized_removals.volume_mm3": 18640 - 122 * math.pi,
        },
    }
    (folder / "evidence.json").write_text(json.dumps(proof))
    output = tmp_path / "score.json"
    args = [
        EXAM / "grader.py",
        "--case",
        name,
        "--stock",
        issued,
        "--results",
        tmp_path,
        "--out",
        output,
    ]
    result = _command(*args)
    assert result.returncode == 0, result.stderr
    score = json.loads(output.read_bytes())
    assert score["passed"] and score["summary"]["controls_rejected"] == 1
    assert _command(*args).returncode == 2
    assert json.loads(output.read_bytes()) == score
    assert not marker.exists() and (folder / "result.step").read_bytes() == data
    assert (issued / "donor.step").read_bytes() == donor

    proof["claims"]["removed_mm3.observed"] = 0
    (folder / "evidence.json").write_text(json.dumps(proof))
    wrong = grader.grade(name, tmp_path, issued)
    assert wrong["status"] == "fail" and wrong["checks"]["reported_values"]["discrepancies"]
    (folder / "evidence.json").write_text('{"status":"pass"}')
    assert grader.grade(name, tmp_path, issued)["status"] == "unresolved"
    (issued / "donor.step").write_bytes(donor + b"\n")
    damaged = grader.grade(name, tmp_path, issued)
    assert (
        damaged["status"] == "unresolved"
        and "digest mismatch" in damaged["checks"]["stock_error"]["reason"]
    )


def test_no_credit_for_omissions_or_broken_controls(grader, tmp_path):
    report = grader.evaluate(tmp_path, tmp_path, grader.CASES)
    assert not report["passed"]
    assert report["summary"]["unresolved"] == 7
    assert report["summary"]["controls_rejected"] == 0
    data = grader.make_stock.export(grader.make_stock.box(0, 0, 0, 1, 1, 1))
    with pytest.raises(grader.Invalid, match="physical solids"):
        grader.read_step(data, 2)
    case = grader.CASES["offset-barrel"]
    assert not grader.control(case, data, {}, grader.Report())["rejected"]


def test_packet_scope_integrity_and_overwrite_guard(grader, tmp_path):
    stock = tmp_path / "stock"
    out = tmp_path / "packets"
    assert _command(EXAM / "make_stock.py", stock).returncode == 0
    args = [EXAM / "issue.py", "--stock", stock, "--out", out]
    result = _command(*args)
    assert result.returncode == 0, result.stderr
    manifest = json.loads(result.stdout)["cases"]
    assert set(manifest) == set(grader.CASES) == {p.name for p in out.iterdir()}
    for task in TASKS:
        name = task["id"]
        folder = out / name
        files = {"brief.json", *(s + ".step" for s in grader.CASES[name].sources)}
        assert set(manifest[name]) == files == {p.name for p in folder.iterdir()}
        assert json.loads((folder / "brief.json").read_bytes()) == task
        for filename in files:
            raw = (folder / filename).read_bytes()
            assert manifest[name][filename] == {"sha256": grader.digest(raw), "bytes": len(raw)}
            if filename.endswith(".step"):
                assert raw == (stock / filename).read_bytes()
    assert _command(*args).returncode == 2
    donor = stock / "donor.step"
    donor.write_bytes(donor.read_bytes() + b"\n")
    partial = tmp_path / "partial"
    assert _command(*args[:-1], partial).returncode == 2
    assert not partial.exists()
    assert _command(*args[:-1], partial, "--case", "offset-barrel").returncode == 0
    assert [d.name for d in partial.iterdir()] == ["offset-barrel"]
