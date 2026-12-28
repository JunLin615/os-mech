"""Cross-station controls for belt travel, active tooling, springs and flexures."""

from math import isclose

from handoff import _contacts, require

from os_mech import run_stations


def _mode(base, variant, at, followers):
    old = {item["id"] for item in base["instances"]}
    return {
        "at": at,
        "parts": {key: variant["parts"][key] for key in followers},
        "add_parts": {k: v for k, v in variant["parts"].items() if k not in base["parts"]},
        "add_instances": [n for n in variant["instances"] if n["id"] not in old],
    }


def _contact(a, b):
    return {"left": a, "right": b, "reason": "operating contact", "maximum_gap_mm": 2e-6}


def _intervals(start, end, parts, checks):
    return {
        "schema": "os-mech/interval-analysis/1",
        "units": "mm",
        "instances": parts,
        "segments": [dict(id="section", start_mm=start, end_mm=end)],
        "checks": checks,
    }


def _measurements(request, station):
    checks = station["checks"]
    if request["id"] == "stale":
        require(
            station["reason"] == "configuration_mismatch" and not checks and station["mismatch"],
            "Stale configuration reached the checks",
        )
        return
    requested = request["checks"]
    require(
        sorted(item["kind"] for item in checks) == sorted(requested),
        f"Missing checks at {request['id']}",
    )
    for item in checks:
        kind, sub = item["kind"], item["report"]
        source = requested[kind]
        require(
            item["source"] == "station"
            and sub["status"] == item["status"] == station["status"]
            and sub["pose_id"] == station["pose_id"]
            and sub["assembly_id"] == station["assembly_id"]
            and sub["positions"] == station["positions"],
            f"Stale {kind} report at {request['id']}",
        )
        if kind == "contacts":
            require(sub["complete"] and sub["status"] == "pass", "Incomplete contact check")
            _contacts(source, sub)
            continue
        require(
            [row["id"] for row in sub["checks"]] == [rule["id"] for rule in source["checks"]],
            f"Incomplete {kind} measurements at {request['id']}",
        )
        for rule, row in zip(source["checks"], sub["checks"], strict=True):
            require(all(row[k] == v for k, v in rule.items()), f"Changed {kind} criterion")
            if kind == "requirements":
                require(
                    row["status"] == "pass"
                    and row["interference_mm3"] == 0
                    and row["gap_mm"] >= rule["minimum_mm"],
                    "Interlock clearance lost",
                )
            elif kind == "intervals":
                require(
                    row["complete"]
                    and sub["complete"]
                    and [s["segment"] for s in row["samples"]]
                    == [s["id"] for s in source["segments"]],
                    "Missing material samples",
                )
                for sample in row["samples"]:
                    value = sample["value"]
                    ok = value >= rule["minimum"] and value <= rule.get("maximum", value)
                    require(
                        sample["status"]
                        == row["status"]
                        == sub["status"]
                        == ("pass" if ok else "fail"),
                        "Unexpected material measurement",
                    )
            else:
                raise ValueError(f"Unchecked station family {kind}")


def _execute(doc, configs, rows, expected):
    report = run_stations(
        doc,
        {
            "schema": "os-mech/stations/1",
            "units": "mm",
            "configurations": configs,
            "stations": rows,
        },
    )
    require(report["continuous_transition_checked"] is False, "Discrete stations imply no path")
    require(
        [row["id"] for row in report["stations"]] == [request["id"] for request in rows],
        "Station inventory differs",
    )
    for request, station in zip(rows, report["stations"], strict=True):
        _measurements(request, station)
    outcomes = {row["id"]: row for row in report["stations"]}
    states = {k: v["status"] for k, v in outcomes.items()}
    require(states == expected, f"Station outcomes changed {states}")
    return outcomes


def _summary(outcomes):
    return {
        key: {
            "status": row["status"],
            "reason": row["reason"],
            "pose_id": row["pose_id"],
            "positions": row["positions"],
            "mismatch": row.get("mismatch", []),
            "checks": [item["kind"] for item in row["checks"]],
        }
        for key, row in outcomes.items()
    }


def _carriage(doc, read):
    end = read("positions/R75/assembly.json")
    configs = {
        k: _mode(doc, state, {"positions": {"slide": x}}, ["GT2", "flex"])
        for k, state, x in (("home", doc, 0), ("extended", end, 75))
    }

    def drive(name, config, x):
        link = {
            "schema": "os-mech/linkage/1",
            "units": "mm",
            "drivers": {"slide": x},
            "constraints": [
                {"id": k, "kind": "ratio", "refs": ["slide", k], "ratio": -9}
                for k in ("rotor", "idler")
            ],
        }
        span = _intervals(
            [0, 70, 25],
            [125, 70, 25],
            ["ribbon"],
            [
                {
                    "id": "thickness",
                    "targets": ["ribbon"],
                    "metric": "continuous_mm",
                    "minimum": 0.39999,
                    "maximum": 0.40001,
                }
            ],
        )
        return dict(
            id=name,
            configuration=config,
            linkage=link,
            checks=dict(contacts=[_contact("reader", "ribbon")], intervals=span),
        )

    entries = [
        drive("home", "home", 0),
        drive("stale", "home", 5),
        drive("right", "extended", 75),
        drive("return", "home", 0),
    ]
    cases = _execute(
        doc, configs, entries, {"home": "pass", "stale": "fail", "right": "pass", "return": "pass"}
    )
    require(
        cases["stale"]["reason"] == "configuration_mismatch" and not cases["stale"]["checks"],
        "Stale ribbon reached measurement",
    )
    require(cases["home"]["pose_id"] == cases["return"]["pose_id"], "Return changed pose")
    for part in ("GT2", "flex"):
        require(
            cases["home"]["part_ids"][part] != cases["right"]["part_ids"][part],
            f"Unchanged follower {part}",
        )
    for wheel in ("rotor", "idler"):
        require(
            isclose(cases["right"]["positions"][wheel], -675, abs_tol=1e-7),
            "Travel and pulley phases disagree",
        )
    return _summary(cases)


def _interlock(doc, read):
    link = read("linkage.json")
    configs = {}
    rows = []
    for name, n, s, lift in (("hold_N", 1.6, 0, 0), ("cross", 1.6, 1.6, 0.7)):
        variant = read(f"states/{name}.json")
        coords = {"pushN": n, "pushS": s, "lid": lift}
        configs[name] = _mode(doc, variant, {"positions": coords}, ["springN", "springS"])
        # The assembly gains a second blade only at the cross station.
        required = [_contact("push" + side, "spring" + side) for side in "NS"]
        required.extend(_contact("tool" + side, "push" + side) for side in ("NS" if s else "N"))
        linkage = {
            **link,
            "parameters": {"n": n, "s": s},
            "drivers": {**link["drivers"], "lid": lift},
        }
        targets = [("pushN", "yoke", 0.0499), ("pushS", "yoke", 0.0499)]
        if lift:
            targets.append(("lid", "yoke", 0.84))
        checks = {
            "schema": "os-mech/assembly-requirements/1",
            "units": "mm",
            "checks": [
                dict(id=f"pin{i}", kind="clearance", left=a, right=b, minimum_mm=g)
                for i, (a, b, g) in enumerate(targets)
            ],
        }
        rows.append(
            dict(
                id=name,
                configuration=name,
                linkage=linkage,
                checks=dict(contacts=required, requirements=checks),
            )
        )
    rows.append({**rows[1], "id": "stale", "configuration": "hold_N"})
    result = _execute(doc, configs, rows, {"hold_N": "pass", "cross": "pass", "stale": "fail"})
    require(result["stale"]["reason"] == "configuration_mismatch", "Stale spring was reused")
    for key, expected in (("hold_N", -9.09027692), ("cross", -17.74467163)):
        require(isclose(result[key]["positions"]["yoke"], expected, abs_tol=1e-6), "Yoke rotation")
    for key in ("hold_N", "cross"):
        require(result[key]["linkage"]["dof"] == 0, "Passive linkage not determined")
    return _summary(result)


def _snap(doc, read):
    project = {
        "schema": "os-mech/project/1",
        "units": "mm",
        "parameters": {"thick": 0},
        "model": doc,
    }
    configs = {}
    entries = []
    targets = [{"id": "lid", "span": 0}, "pcb", {"id": "lid", "span": 1}]
    intervals = _intervals(
        [0, -22, 5.8],
        [0, 22, 5.8],
        ["pcb", "lid"],
        [
            {
                "id": "pad" + str(i),
                "metric": "gap_mm",
                "targets": targets[i : i + 2],
                "minimum": 0.7,
            }
            for i in range(2)
        ],
    )
    for mode, variant, select in (
        ("nominal", "nominal_squeezed", 0),
        ("thick", "thick_arm_squeezed", 1),
    ):
        model = read(f"states/{variant}.json")
        configs[mode] = _mode(doc, model, {"parameters": {"thick": select}}, ["lid"])
        entries.append(
            dict(
                id=mode,
                configuration=mode,
                overrides=dict(thick=select),
                checks=dict(intervals=intervals),
            )
        )
    result = _execute(project, configs, entries, {"nominal": "pass", "thick": "fail"})
    values = {}
    for key, expected in (("nominal", 0.736586), ("thick", -0.261997)):
        rows = result[key]["checks"][0]["report"]["checks"]
        values[key] = [row["samples"][0]["value"] for row in rows]
        require(
            len(rows) == 2 and all(isclose(g, expected, abs_tol=1e-5) for g in values[key]),
            f"Flexure gap changed {key}",
        )
    return {"stations": _summary(result), "gap_mm": values}


def check(name, assembly_doc, read_fixture):
    return {"snap": _snap, "interlock": _interlock, "carriage": _carriage}[name](
        assembly_doc, read_fixture
    )
