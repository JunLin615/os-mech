"""Validate an ordered operating study before building the first specimen."""

from __future__ import annotations

import math
from itertools import pairwise

from . import model, motion, project
from ._variation import COMMON, Inputs, flag
from .motion import _count

STUDY = "os-mech/operating-envelope/1"
MAX_CASES = 4097
MAX_TRIALS = 16384
MAX_PATH_SAMPLES = 262144


def _axis(raw, path):
    obj = model._object(raw, path)
    kind = "parameter" if "parameter" in obj else "joint"
    name = model._name(model._required(obj, kind, path), path + "." + kind)
    if "values" in obj:
        model._fields(obj, path, (kind, "values"))
        data = model._array(obj["values"], path + ".values")
        _count(len(data), path + ".values", 1, motion.MAX_SAMPLES)
        values = [model._literal(x, f"{path}.values[{i}]") for i, x in enumerate(data)]
    else:
        model._fields(obj, path, (kind, "start", "end", "segments"))
        n = _count(obj["segments"], path + ".segments", 1, motion.MAX_SAMPLES - 1)
        a = model._literal(obj["start"], path + ".start")
        b = model._literal(obj["end"], path + ".end")
        values = [motion._coordinate(a, b, i / n) for i in range(n + 1)]
    ascending = values[0] < values[-1]
    if not math.isfinite(values[-1] - values[0]) or any(
        not (a < b if ascending else a > b) for a, b in pairwise(values)
    ):
        raise model.ModelError(
            "invalid_grid", path, "Use strictly ordered coordinates with finite total travel"
        )
    return {"kind": kind, "name": name, "values": values}


def _names(document):
    doc = model._object(document, "document")
    source = doc
    if doc.get("schema") == project.PROJECT:
        source = model._object(model._required(doc, "model", ""), "model")
    if source.get("schema") not in (project.DESIGN, project.ASSEMBLY):
        raise model.ModelError(
            "unsupported_schema", "document", "Expected project, part or assembly"
        )
    joints = {}
    if source["schema"] == project.ASSEMBLY:
        for i, item in enumerate(model._array(source.get("instances"), "instances")):
            path = f"instances[{i}]"
            if "joint" in model._object(item, path):
                name = model._name(item.get("id"), path + ".id")
                joint = model._object(item["joint"], path + ".joint")
                joints[name] = joint.get("type")
    return model._object(doc.get("parameters", {}), "parameters"), joints


def _reference(kind, name, path, parameters, joints):
    model._name(name, path)
    if kind == "joint":
        if name not in joints:
            raise model.ModelError("unknown_joint", path, "Undeclared joint")
    elif name not in parameters:
        raise model.ModelError("unknown_parameter", path, "Undeclared parameter")
    elif type(parameters[name]) is dict:
        raise model.ModelError("derived_parameter", path, "Select an independent parameter")
    else:
        model._literal(parameters[name], "parameters." + name)


def _validation(study, response, requirements):
    if "validate_motion" not in study:
        return None
    path = "validate_motion"
    obj = model._object(study[path], path)
    model._fields(obj, path, ("segments",), ("refine",))
    if response is None or response["kind"] != "joint":
        raise model.ModelError("invalid_target", path, "Validation requires a joint response")
    criteria = model._document(
        requirements, "requirements", "os-mech/assembly-requirements/1", ("checks",)
    )
    for i, check in enumerate(model._array(criteria["checks"], "requirements.checks")):
        here = f"requirements.checks[{i}]"
        if model._object(check, here).get("kind") != "clearance":
            raise model.ModelError("unsupported_check", here, "Validate only fixed clearance pairs")
    return {
        "segments": _count(obj["segments"], path + ".segments", 1, motion.MAX_SAMPLES - 1),
        "refine": _count(obj.get("refine", 0), path + ".refine", 0, motion.MAX_REFINE),
    }


class Plan:
    def __init__(self, document, requirements, study, overrides, positions):
        model._document(
            study,
            "",
            STUDY,
            ("drive",),
            (
                *COMMON,
                "dimensions",
                "corners",
                "deviations",
                "response",
                "validate_motion",
                "maximum_span",
            ),
        )
        self.parameters, self.joints = _names(document)
        self.drive = _axis(study["drive"], "drive")
        self.response = _axis(study["response"], "response") if "response" in study else None
        axes = set()
        for path, axis in (("drive", self.drive), ("response", self.response)):
            if axis is None:
                continue
            kind, name = axis["kind"], axis["name"]
            _reference(kind, name, path + "." + kind, self.parameters, self.joints)
            if (kind, name) in axes:
                raise model.ModelError("conflicting_input", path, "Drive and response must differ")
            axes.add((kind, name))
            if kind == "joint":
                axis["unit"] = "deg" if self.joints[name] == "revolute" else "mm"

        def check(raw, path, kind):
            for key, value in model._object(raw, path).items():
                here = path + "." + key
                _reference(kind, key, here, self.parameters, self.joints)
                if (kind, key) in axes:
                    raise model.ModelError("conflicting_input", here, "Coordinate supplied by grid")
                model._literal(value, here)

        check(overrides, "overrides", "parameter")
        check(positions, "positions", "joint")
        self.deviations = [{"id": None}]
        seen = set()
        for i, item in enumerate(
            model._array(study.get("deviations", []), "deviations", allow_empty=True)
        ):
            path = f"deviations[{i}]"
            model._fields(model._object(item, path), path, ("id",), ("parameters", "positions"))
            seen.add(model._new_id(item, path, seen))
            check(item.get("parameters", {}), path + ".parameters", "parameter")
            check(item.get("positions", {}), path + ".positions", "joint")
            if not item.get("parameters") and not item.get("positions"):
                raise model.ModelError("no_variation", path, "Supply at least one offset")
            self.deviations.append(item)

        self.inputs = Inputs({"dimensions": {}, **study}, {**self.parameters, **overrides})
        for name in self.inputs.dims:
            if ("parameter", name) in axes:
                raise model.ModelError(
                    "conflicting_input", "dimensions." + name, "Coordinate supplied by grid"
                )
        varying = bool(self.inputs.sources) or self.inputs.cold != self.inputs.ref
        corners = flag(study.get("corners", True), "corners")
        self.corner_count = 2 ** len(self.inputs.sources) if varying and corners else 0
        if varying and not self.corner_count and not self.inputs.samples:
            raise model.ModelError("no_variation", "corners", "Request corners or samples")

        self.maximum = None
        if "maximum_span" in study:
            self.maximum = model._literal(study["maximum_span"], "maximum_span")
            if self.maximum < 0 or self.response is None:
                raise model.ModelError(
                    "invalid_limits", "maximum_span", "Use a nonnegative response limit"
                )
        self.validation = _validation(study, self.response, requirements)
        cases = (1 + self.corner_count + self.inputs.samples) * len(self.deviations)
        _count(cases, "cases", 1, MAX_CASES)
        stations = cases * len(self.drive["values"])
        count = len(self.response["values"]) if self.response else 1
        self.trials = _count(stations * count, "trials", 1, MAX_TRIALS)
        if self.validation:
            # k multi-point runs need at least 2k passing samples and k-1 separators.
            runs = (count + 1) // 3
            n = self.validation["segments"] * 2 ** self.validation["refine"] + 1
            total = stations * runs * len(requirements["checks"]) * min(n, motion.MAX_SAMPLES)
            _count(total, "validate_motion", 0, MAX_PATH_SAMPLES)

    def realizations(self):
        inputs = self.inputs
        yield "nominal", "nominal", {}, {}, float(inputs.ref) if inputs.thermal else None
        stream = inputs.corners() if self.corner_count else ()
        for kind, draws in (("corner", stream), ("sample", inputs.draws())):
            for i, ratios in enumerate(draws):
                values, temperature = inputs.realize(ratios)
                yield kind, f"{kind}-{i}", ratios, values, temperature
