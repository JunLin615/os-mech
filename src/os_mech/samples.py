"""Executable data for discovery, with no kernel, files supplied by the caller or network."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path

from . import model
from .recipes import describe_feature
from .tasks import TASK, WORKFLOW

DOCUMENTS = (
    "agent-workflow.json",
    "axial-profile.json",
    "barrel.json",
    "beam.json",
    "bend.json",
    "bores.json",
    "bracket.json",
    "double_gauss/double_gauss_rays.json",
    "gauges.json",
    "grasp.json",
    "gripper.json",
    "group-motion/assembly.json",
    "group-motion/request.json",
    "housing.json",
    "insertion.json",
    "lid.json",
    "mount.json",
    "plate.json",
    "probes/paths.json",
    "probes/roles.json",
    "probes/segments.json",
    "repair.json",
    "rules/production.json",
    "rules/prototype.json",
    "shaft.json",
    "sleeve.json",
    "slider.json",
    "stroke.json",
    "tolerances.json",
)


def _document(name):
    if name not in DOCUMENTS:
        raise model.ModelError("unknown_example", "name", "See capabilities.examples.documents")
    directory = Path(__file__).resolve().parent
    folder = directory / "_examples"
    if not folder.is_dir() and directory.parent.name == "src":
        folder = directory.parents[1] / "examples"
    return model.loads((folder / name).read_text(encoding="utf-8-sig"))


def _step(key, op, **args):
    return {"id": key, "op": op, "args": args}


def _ref(*path):
    return {"$from": list(path)}


def _workflow(steps, **inputs):
    return {
        "schema": WORKFLOW,
        "units": "mm",
        "inputs": inputs,
        "steps": steps,
        "outputs": {"result": _ref(steps[-1]["id"])},
    }


def _revision(op):
    # Two disjoint bore enlargements in the same plate. Retain both histories.
    plate = _document("plate.json")
    for number, name in enumerate(("left", "right"), 1):
        plate["parameters"][name] = 1.7
        for node in plate["features"]:
            if node["id"] == f"drill{number}":
                node["radius"] = "$" + name
    steps = [_step("base", "workspace", document=plate)]
    for key in ("left", "right"):
        steps.append(
            _step(
                key,
                "propose",
                base=_ref("base"),
                edits=[dict(op="replace", path=["parameters", key], value=2.0)],
            )
        )
        if op == "propose":
            return _workflow(steps)
        if op == "rollback":
            return _workflow(
                [*steps, _step("back", op, current=_ref(key, "snapshot"), ancestor=_ref("base"))]
            )
    return _workflow(
        [
            *steps,
            _step(
                "combined",
                op,
                base=_ref("base"),
                branches=[_ref("left", "snapshot"), _ref("right", "snapshot")],
            ),
        ]
    )


def _linkage():
    return {
        "schema": "os-mech/linkage/1",
        "units": "mm",
        "assembly": _document("barrel.json"),
        "parameters": {"lift": 8},
        "constraints": [
            {
                "id": "seat",
                "kind": "coincident",
                "refs": [{"instance": "ring", "point": [0, 0, 0]}, {"point": [0, 0, "$lift"]}],
            }
        ],
    }


def _sketch():
    return {
        "schema": "os-mech/sketch/1",
        "units": "mm",
        "points": {"a": [0, 0], "b": [8, 0], "c": [0, 5]},
        "constraints": [
            {"id": "pin", "kind": "fixed", "refs": ["a"]},
            {"id": "base", "kind": "horizontal", "refs": ["a", "b"]},
            {"id": "end", "kind": "vertical", "refs": ["a", "c"]},
            {"id": "width", "kind": "distance_x", "refs": ["a", "b"], "value": 8},
            {"id": "height", "kind": "distance_y", "refs": ["a", "c"], "value": 5},
        ],
        "profile": ["a", "b", "c"],
    }


def _feature(name):
    return describe_feature(name)["example"]["features"][-1]


def _arguments(op):
    if op == "operating_envelope":
        return dict(
            document=_document("barrel.json"),
            requirements=dict(
                schema="os-mech/assembly-requirements/1",
                units="mm",
                checks=[
                    dict(id="clear", kind="clearance", left="ring", right="housing", minimum_mm=0.5)
                ],
            ),
            study=dict(
                schema="os-mech/operating-envelope/1",
                units="mm",
                drive=dict(joint="ring", values=[6, 8, 10]),
            ),
        )
    if op == "run_stations":
        doc = _document("group-motion/assembly.json")
        base = doc["parts"]["base"]
        base["features"][0]["size"][2] = {"$": "height"}
        base["datums"]["top"]["point"][2] = {"$": "height"}
        doc["instances"][1]["joint"]["value"] = {"$": "height"}
        return dict(
            document=dict(
                schema="os-mech/project/1", units="mm", parameters=dict(height=2), model=doc
            ),
            plan=dict(
                schema="os-mech/stations/1",
                units="mm",
                always=dict(contacts=[dict(left="base", right="lid", reason="pad follows lid")]),
                stations=[dict(id="free"), dict(id="pressed", overrides=dict(height=1.5))],
            ),
        )
    if op == "check_service":
        demo = _document("group-motion/request.json")
        move = {k: v for k, v in demo.items() if k not in ("fixed", "removed", "direction")}
        return dict(
            subject=_document("group-motion/assembly.json"),
            plan=dict(
                schema="os-mech/service/1",
                units="mm",
                removed=["clamp"],
                target_removed=["clamp"],
                steps=[
                    dict(id="lift", direction="removal", **move),
                    dict(
                        id="replace",
                        direction="assembly",
                        requires=dict(completed=["lift"]),
                        **move,
                    ),
                ],
            ),
        )
    if op == "analyze_intervals":
        return dict(
            assembly=_document("barrel.json"),
            request=dict(
                schema="os-mech/interval-analysis/1",
                units="mm",
                instances=["ring"],
                segments=[dict(id="diameter", start_mm=[-20, 0, 9], end_mm=[20, 0, 9])],
                checks=[
                    dict(id="walls", metric="span_count", targets=["ring"], minimum=2, maximum=2)
                ],
            ),
        )
    if op == "check_contacts":
        return dict(
            assembly=_document("group-motion/assembly.json"),
            contacts=[
                dict(
                    left="base",
                    right="lid",
                    reason="plate support",
                    patches=[
                        dict(
                            normal=[0, 0, 1],
                            depth_mm=0.25,
                            stations_mm=[[1, 1, 2], [7, 1, 2], [1, 7, 2]],
                        )
                    ],
                )
            ],
        )
    if op == "check_gauges":
        return dict(assembly=_document("barrel.json"), **_document("gauges.json"))
    if op == "axial_profile":
        return dict(document=_document("axial-profile.json"))
    if op == "check_paths":
        return dict(
            assembly=_document("barrel.json"),
            packet=_document("probes/paths.json"),
            roles=_document("probes/roles.json"),
        )
    if op == "probe_segments":
        return dict(assembly=_document("barrel.json"), **_document("probes/segments.json"))
    if op == "check_group_motion":
        return dict(
            subject=_document("group-motion/assembly.json"),
            request=_document("group-motion/request.json"),
        )
    if op == "compile_project":
        sketch = _sketch()
        sketch["constraints"][3]["value"] = {"$": "length"}
        model_doc = describe_feature("extrude")["example"]
        model_doc["features"][-1]["profile"] = {"$profile": "outline"}
        return dict(
            document=dict(
                schema="os-mech/project/1",
                units="mm",
                parameters={"length": 10},
                sketches={"outline": sketch},
                model=model_doc,
            )
        )
    if op == "solve_sketch":
        return dict(document=_sketch())
    if op == "solve_linkage":
        return dict(document=_linkage())
    if op == "trace_linkage":
        return dict(document=_linkage(), samples=[{"lift": z} for z in (8, 10, 12)])
    if op == "resolve_parameters":
        return dict(raw=dict(radius=3, diameter=dict(op="mul", args=["$radius", 2])))
    if op == "array_frames":
        return dict(count=4, angle_deg=90, pivot=[10, 0, 0])
    if op == "flat_pattern":
        return dict(feature=_feature("sheet_metal"))
    if op == "curve_point":
        return dict(curve=_feature("spline_extrude")["curves"][0], t=0.5)
    if op == "surface_point":
        return dict(surface=_feature("surface_thicken")["surface"], u=0.5, v=0.5)
    if op == "helix_point":
        return dict(radius=5, pitch=2, turn=0.5)
    if op == "body_assembly":
        stock = describe_feature("fragment")["example"]
        stock["features"].append({**stock["features"][-1], "id": "second", "point": [10, 4, 3]})
        return dict(design=stock, outputs={"left": "part", "right": "second"})
    if op == "tolerance_report":
        return dict(spec=_document("tolerances.json"))
    if op == "audit":
        return dict(
            subject=_document("barrel.json"),
            policy={
                "schema": "os-mech/audit/1",
                "units": "mm",
                "minimum_mm": 0.25,
                "required": ["static_pairs", "path_pairs"],
                "paths": [
                    {
                        "id": "insert",
                        "start": {"ring": -4},
                        "end": {"ring": 8},
                        "segments": 4,
                        "refine": 6,
                    }
                ],
            },
        )
    if op == "plan_assembly":
        return dict(
            subject=_document("barrel.json"), request={"approaches": {"ring": [[0, 0, -12]]}}
        )
    if op in ("catalog", "recognize"):
        return dict(subject=_document("agent-workflow.json")["inputs"]["sleeve"])
    if op in ("change_impact", "compare_cad"):
        source = _document("bracket.json")
        change = deepcopy(source)
        change["parameters"]["bolt_radius"] = 3
        return dict(before=source, after=change)

    plate = _document("plate.json")
    if op == "section":
        return dict(document=plate, frame=dict(origin=[0, 0, 3], x=[1, 0, 0], z=[0, 0, 1]))
    if op == "probe":
        return dict(document=plate, start=[12, 0, -1], end=[12, 0, 7])
    if op == "observe":
        return dict(document=describe_feature("box")["example"])
    if op in ("inspect", "explain"):
        return dict(document=plate)
    if op == "workspace":
        return dict(
            document=plate,
            policy=dict(schema="os-mech/audit/1", units="mm", requirements=_document("shaft.json")),
        )
    if op == "check_tool":
        tool = describe_feature("cylinder")["example"]
        tool["features"][-1].update(origin=[0, 0, -1], radius=2, height=8)
        return dict(
            subject=plate, request=dict(id="driver", design=tool, approach=[0, 0, 10], minimum_mm=1)
        )
    pair = dict(document=plate, requirements=_document("shaft.json"))
    if op == "evaluate":
        return pair
    if op == "evaluate_series":
        return dict(
            **pair, candidates=[dict(id="nominal"), dict(id="roomy", overrides={"bore": 11.2})]
        )
    if op == "robustness":
        return dict(
            **pair,
            overrides={"bore": 11.1},
            study={
                "schema": "os-mech/variation/1",
                "units": "mm",
                "dimensions": {"bore": {"minus_mm": 0.05, "plus_mm": 0.05}},
                "samples": 3,
                "seed": 7,
            },
        )
    if op == "diagnose":
        return dict(**pair, overrides={"bore": 10.7})
    if op in ("repair", "optimize", "sensitivity"):
        study = _document("repair.json")
        if op == "optimize":
            study["objectives"] = [
                dict(check="shaft", metric="gap_mm", sense="max"),
                dict(metric="material_change_mm3", sense="min"),
            ]
        return dict(**pair, study=study, overrides={"bore": 10.7})
    raise model.ModelError(
        "unknown_example", "name", "Use a task name, feature or listed JSON document"
    )


def example(name: str) -> dict:
    """Return a fresh JSON input. Nothing in a sample is built or executed here."""
    key = model._name(name, "name")
    if key in model.OPERATIONS:
        sample = describe_feature(key)["example"]
        if sample is None:
            raise model.ModelError(
                "source_required", "name", "Import STEP or BREP first. See describe brep"
            )
        return sample
    if key.endswith(".json"):
        return _document(key)
    if key in ("propose", "merge_designs", "rollback"):
        return _revision(key)
    if key in ("resolve_reference", "edit_bore"):
        subject = _ref("inputs", "body")
        reference = _ref("measure", "features", {"id": "hole-1"}, "reference")
        args = (
            dict(subject=subject)
            if key == "resolve_reference"
            else dict(design=subject, diameter_mm=7)
        )
        return _workflow(
            [
                _step("measure", "recognize", subject=subject),
                _step("selection", key, reference=reference, **args),
            ],
            body=_document("agent-workflow.json")["inputs"]["sleeve"],
        )
    if key == "pick":
        doc = _ref("inputs", "block")
        return _workflow(
            [
                _step("mesh", "observe", document=doc),
                _step(
                    "point",
                    key,
                    document=doc,
                    packet=_ref("mesh"),
                    triangle=0,
                    weights=[0.2, 0.3, 0.5],
                ),
            ],
            block=describe_feature("box")["example"],
        )
    return {"schema": TASK, "units": "mm", "op": key, "args": _arguments(key)}
