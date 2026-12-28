"""Independent operating-envelope checks for two native machine fixtures."""

from copy import deepcopy
from math import isclose

import toggle_checks

from os_mech import Assembly, compile_project, operating_envelope


def _require(ok, message):
    if not ok:
        raise ValueError(message)


def _close(actual, expected, tolerance=1e-6):
    _require(
        type(actual) in (int, float) and isclose(actual, expected, rel_tol=0, abs_tol=tolerance),
        f"expected {expected}, received {actual}",
    )


def _toggle(assembly_doc, read_fixture):
    project = read_fixture("toggle_project.json")
    requirements = read_fixture("toggle_requirements.json")
    study = read_fixture("toggle_study.json")
    report = operating_envelope(project, requirements, study)
    _require(report["status"] == "fail" and report["case_count"] == 9, "missing clamp failure")
    _require(
        report["trial_counts"] == {"pass": 16, "fail": 2, "unknown": 0, "error": 0},
        "bad clamp counts",
    )
    trials = []
    for case in report["cases"]:
        _require([r["value"] for r in case["drives"]] == [0.06, 0.065], "wrong clamp input")
        for drive in case["drives"]:
            (sample,) = drive["samples"]
            _require(sample["value"] == 3, "wrong plate thickness")
            pairs = {row["id"]: row for row in sample["report"]["checks"]}
            _require(set(pairs) == {"retention", "spring_space"}, "wrong clamp checks")
            trials.append(
                {
                    "overrides": sample["overrides"],
                    "status": sample["status"],
                    "retained_mm": pairs["retention"]["gap_mm"],
                    "spring_space_mm": pairs["spring_space"]["gap_mm"],
                    "margin_mm": sample["tightest"]["margin_mm"],
                }
            )
    expected = toggle_checks.expected()
    _require(report["trial_count"] == len(expected) == len(trials), "incomplete clamp matrix")
    result = toggle_checks.validate(trials)
    _close(report["tightest"]["margin_mm"], result["minimum_margin_mm"])
    _close(
        report["tightest_passing"]["margin_mm"],
        min(r["margin_mm"] for r in expected if r["status"] == "pass"),
    )
    controls = toggle_checks.replay_extremes(assembly_doc)
    _require(set(controls) == {"low", "high"}, "missing clamp replay")
    return {
        **result,
        "operation_status": report["status"],
        "evidence_id": report["evidence_id"],
        "tightest": report["tightest"],
        "tightest_passing": report["tightest_passing"],
        "trial_counts": report["trial_counts"],
        "failed_trials": [r for r in trials if r["status"] == "fail"],
        "full_assembly": controls,
        "scope": "Closed pose on 3 mm plate, two specified dimension corners and two prescribed offsets plus controls.",
    }


def _active(assembly_doc):
    source = deepcopy(assembly_doc)
    source["parts"] = {k: source["parts"][k] for k in ("carrier", "stud", "geneva")}
    source["instances"] = [
        item for item in source["instances"] if item["id"] in ("drive", "pin", "star")
    ]
    star = next(item for item in source["instances"] if item["id"] == "star")
    star.setdefault("frame", dict(origin=[0, 0, 0], x=[1, 0, 0], z=[0, 0, 1]))
    return source


def _full_pair(assembly_doc, active):
    # Preserve the original supporting posts to check the imposed bearing offsets.
    source = deepcopy(assembly_doc)
    source["parts"].update(active["parts"])
    replaced = {row["id"]: row for row in active["instances"]}
    source["instances"] = [replaced.get(row["id"], row) for row in source["instances"]]
    scene = Assembly(source)
    pairs = [("drive", "star"), ("pin", "star"), ("drive", "in_post"), ("star", "out_post")]
    checks = [
        dict(kind="clearance", id=a + "_" + b, left=a, right=b, minimum_mm=0) for a, b in pairs
    ]
    req = {"schema": "os-mech/assembly-requirements/1", "units": "mm", "checks": checks}
    result = []
    for angle in (-30.113, -29.610):
        report = scene.report(req, positions={"drive": 61.85, "star": angle})
        _require(
            report["status"] == "pass" and len(report["checks"]) == 4, "full Geneva pair disagrees"
        )
        gaps = {r["id"]: r["gap_mm"] for r in report["checks"]}
        for key in ("drive_in_post", "star_out_post"):
            _close(gaps[key], 0.0055)
        result.append(dict(star_deg=angle, pose_id=report["pose_id"], gaps_mm=gaps))
    return result


def _geneva(assembly_doc, read_fixture):
    project = read_fixture("geneva_pair.json")
    req = read_fixture("geneva_requirements.json")
    study = read_fixture("geneva_study.json")
    _require(compile_project(project)["document"] == _active(assembly_doc), "unrelated Geneva pair")
    report = operating_envelope(project, req, study)
    _require(
        report["status"] == "fail" and report["sampled_status"] == "pass", "missing Geneva excess"
    )
    _require(
        report["trial_counts"] == {"pass": 18, "fail": 24, "unknown": 0, "error": 0},
        "wrong Geneva counts",
    )
    _require(
        report["counts"] == {"pass": 0, "fail": 1, "unknown": 5, "error": 0},
        "unjustified Geneva upper bound",
    )
    grid = [-30.13, -30.113, -30.10, -30, -29.66, -29.61, -29.59]
    expected = {
        (24, 24.095, 0): "ffpppff",
        (24, 24.095, 0.0045): "ffpppff",
        (23.997, 24.098, 0): "ffpppff",
        (23.997, 24.098, 0.0045): "fpppppf",
        (24.003, 24.092, 0): "fffpfff",
        (24.003, 24.092, 0.0045): "ffpppff",
    }
    rows = []
    witness = None
    for case in report["cases"]:
        (drive,) = case["drives"]
        samples = drive["samples"]
        _require(
            drive["value"] == 61.85 and [s["value"] for s in samples] == grid, "wrong Geneva grid"
        )
        overrides = samples[0]["overrides"]
        p = {**project["parameters"], **overrides}
        key = tuple(round(p[k], 9) for k in ("ring", "hollow", "star_x"))
        _close(p["drive_x"], -60 - p["star_x"], 1e-10)
        pattern = "".join(s["status"][0] for s in samples)
        _require(expected.pop(key, None) == pattern, "unexpected or duplicate Geneva specimen")
        for sample in samples:
            _require(sample["overrides"] == overrides, "geometry changed during rotation")
            _require(
                sample["positions"] == {"drive": 61.85, "star": sample["value"]},
                "incorrect Geneva pose",
            )
            _require(
                {r["id"] for r in sample["report"]["checks"]} == {"drive_star", "pin_star"},
                "wrong pairs",
            )
        rows.append(
            dict(
                parameters=p,
                decisions=pattern,
                sampled_deg=drive["widest_sampled_run"],
                bounded_deg=drive["widest_bounded_span"],
                limit=drive["span_limit"],
            )
        )
        if key != (23.997, 24.098, 0.0045):
            _require(drive["span_limit"]["status"] == "unknown", "unproven upper bound")
            continue
        (run,) = drive["runs"]
        _require([run["start"], run["end"]] == [-30.113, -29.61], "wrong connected span")
        _require(
            [drive["first_loss"][k] for k in ("start", "end")] == grid[-2:], "wrong loss bracket"
        )
        _require(
            [drive["first_recovery"][k] for k in ("start", "end")] == grid[:2],
            "wrong entry bracket",
        )
        _close(drive["widest_bounded_span"], 0.503, 1e-10)
        _close(drive["span_limit"]["margin_to_lower_bound"], -0.003, 1e-10)
        _require(drive["span_limit"]["reason"] == "bounded_excess", "missing excess witness")
        proof = run["motion"]
        _require(proof["coverage"] == "complete" and proof["status"] == "pass", "incomplete sweep")
        paths = {}
        for path in proof["report"]["checks"]:
            _require(
                path["start"] == {"star": -30.113} and path["end"] == {"star": -29.61},
                "wrong sweep",
            )
            _require(
                path["status"] == "pass" and path["coverage"] == "complete", "missing pair bound"
            )
            _require(all(x["positions"]["drive"] == 61.85 for x in path["samples"]), "moving input")
            bounds = [x["lower_bound_mm"] for x in path["intervals"]]
            _require(min(bounds) > 0, "zero bound")
            paths[path["id"]] = dict(intervals=len(bounds), minimum_bound_mm=min(bounds))
        _require(set(paths) == {"drive_star", "pin_star"}, "missing Geneva path")
        active = compile_project(project, overrides=overrides)["document"]
        witness = dict(
            overrides=overrides,
            drive_deg=61.85,
            star_deg=[run["start"], run["end"]],
            lower_bound_deg=run["span"],
            limit_deg=0.5,
            paths=paths,
            first_loss=drive["first_loss"],
            first_recovery=drive["first_recovery"],
            full_assembly_endpoints=_full_pair(assembly_doc, active),
        )
    _require(not expected and witness is not None, "incomplete Geneva matrix")
    return dict(
        status="pass",
        operation_status=report["status"],
        trial_counts=report["trial_counts"],
        evidence_id=report["evidence_id"],
        cases=rows,
        witness=witness,
        scope="Only drive–star and pin–star throughout the stated interval at fixed input. Post clearances at both endpoints.",
    )


def check(name, assembly_doc, read_fixture):
    """Run the relevant operating study and compare the result with independent expectations."""
    if name == "toggle":
        return _toggle(assembly_doc, read_fixture)
    if name == "indexer":
        return _geneva(assembly_doc, read_fixture)
    raise ValueError(f"No operating fixture for {name!r}")
