"""Closed JSON dispatch, shared by the public Python and CLI interfaces."""

from __future__ import annotations

from inspect import Parameter, signature
from pathlib import Path

from os_mech import loads
from os_mech.documentation import guide_links
from os_mech.model import normalize_numbers

from ._base import choice, digest, fields, invalid, packet
from ._data import ALIASES, HARDWARE, MATERIALS, REVISIONS, THREADS
from .access import machining_access
from .drawing import annotate
from .drivers import driver_access, driver_fields, hex_driver
from .hardware import hardware
from .holes import KINDS, cut_hole, hole_tool
from .joint import fastener_group, fastener_joint, joint_fields
from .materials import expansion, mass, material, thermal_gap
from .processes import process_check
from .tapped import tapped_joint
from .threads import thread, thread_pair, thread_solid

_REQUEST = "os-mech-kit/request/1"
_OPERATIONS = {
    fn.__name__: fn
    for fn in (
        thread,
        thread_pair,
        thread_solid,
        hardware,
        hex_driver,
        driver_access,
        hole_tool,
        cut_hole,
        fastener_joint,
        fastener_group,
        tapped_joint,
        material,
        mass,
        expansion,
        thermal_gap,
        process_check,
        machining_access,
        annotate,
    )
}

_SKILL = "skills/os-mech-kit/SKILL.md"
_GUIDES = ("skill", "usage", "drivers", "tapped", "processes", "sources")
_EXAMPLES = {op: op + ".json" for op in _OPERATIONS}
_EXAMPLES.update(
    fastener_group="group.json",
    fastener_joint="joint.json",
    machining_access="blocked.json",
    thread_pair="register.json",
)


def _read(directory, name):
    package = Path(__file__).resolve().parent
    folder = package / directory
    if not folder.is_dir() and package.parent.name == "src":
        folder = package.parents[1] / {"_guides": "docs", "_examples": "examples"}[directory]
    return (folder / name).read_text(encoding="utf-8")


def guide(topic="skill"):
    """Read an installed Markdown guide or the agent skill."""
    choice(topic, _GUIDES, "topic")
    if topic == "skill":
        text = (Path(__file__).resolve().parent / _SKILL).read_text(encoding="utf-8")
    else:
        text = _read("_guides", topic + ".md")
    links = guide_links(text, topics=_GUIDES, examples={path: op for op, path in _EXAMPLES.items()})
    return packet("guide", topic=topic, format="markdown", text=text, links=links)


def example(operation):
    """Return a fresh request for any installed operation without loading the kernel."""
    filename = _EXAMPLES[choice(operation, _EXAMPLES, "operation")]
    return loads(_read("_examples", filename))


def _arguments(fn):
    params = signature(fn).parameters.items()
    return {
        "required": [k for k, v in params if v.default is Parameter.empty],
        "defaults": {k: v.default for k, v in params if v.default is not Parameter.empty},
        "description": fn.__doc__,
        **({"joint_fields": joint_fields()} if fn is fastener_group else {}),
        **({"driver_fields": driver_fields()} if fn is driver_access else {}),
        **(
            {
                "driver_fields": {
                    "required": ["design", "travel_mm"],
                    "defaults": {"minimum_mm": 0, "segments": 1, "refine": 10},
                },
                "reference_fields": {
                    "required": ["item"],
                    "defaults": {"socket_depth_mm": None, "socket_phase_deg": 0},
                },
            }
            if fn is tapped_joint
            else {}
        ),
    }


def capabilities():
    """Describe installed data and operations without initializing the CAD kernel."""
    return packet(
        "capabilities",
        request={"schema": _REQUEST, "units": "mm", "op": "thread", "args": {"designation": "SM1"}},
        operations={op: _arguments(fn) for op, fn in _OPERATIONS.items()},
        revisions=REVISIONS.copy(),
        skill_resource=_SKILL,
        guides=list(_GUIDES),
        examples={
            "command": "os-mech kit example OPERATION",
            "operations": sorted(_EXAMPLES),
            "expected_failures": ["machining_access"],
        },
        thread_ids=sorted(THREADS),
        aliases=ALIASES.copy(),
        hardware_ids=sorted(HARDWARE),
        hole_kinds=list(KINDS),
        material_ids=sorted(MATERIALS),
        processes=["cnc", "milling", "turning", "fdm"],
        exits={"data": 0, "pass": 0, "fail": 1, "error": 2, "unknown": 3},
    )


def run(request):
    """Run one data-only request, without evaluating code, file paths or expressions."""
    request = normalize_numbers(request)
    fields(request, "$", ("schema", "units", "op", "args"))
    if request["schema"] != _REQUEST:
        invalid("schema", f"Expected {_REQUEST}", "unsupported_schema")
    if request["units"] != "mm":
        invalid("units", "Expected mm", "unsupported_units")
    fn = _OPERATIONS[choice(request["op"], _OPERATIONS, "op")]
    spec = _arguments(fn)
    arguments = fields(request["args"], "args", spec["required"], spec["defaults"])
    identity = digest(request)
    return {**fn(**arguments), "request_id": identity}
