"""Closed JSON dispatch, shared by the public Python and CLI interfaces."""

from __future__ import annotations

from inspect import Parameter, signature

from ._base import choice, digest, fields, invalid, packet
from ._data import ALIASES, HARDWARE, MATERIALS, REVISIONS, THREADS
from .access import machining_access
from .drawing import annotate
from .hardware import hardware
from .holes import KINDS, cut_hole, hole_tool
from .joint import fastener_group, fastener_joint, joint_fields
from .materials import expansion, mass, material, thermal_gap
from .processes import process_check
from .threads import thread, thread_pair, thread_solid

_REQUEST = "os-mech-kit/request/1"
_OPERATIONS = {
    fn.__name__: fn
    for fn in (
        thread,
        thread_pair,
        thread_solid,
        hardware,
        hole_tool,
        cut_hole,
        fastener_joint,
        fastener_group,
        material,
        mass,
        expansion,
        thermal_gap,
        process_check,
        machining_access,
        annotate,
    )
}


def _arguments(fn):
    params = signature(fn).parameters.items()
    return {
        "required": [k for k, v in params if v.default is Parameter.empty],
        "defaults": {k: v.default for k, v in params if v.default is not Parameter.empty},
        "description": fn.__doc__,
        **({"joint_fields": joint_fields()} if fn is fastener_group else {}),
    }


def capabilities():
    """Describe installed data and operations without initializing the CAD kernel."""
    return packet(
        "capabilities",
        request={"schema": _REQUEST, "units": "mm", "op": "thread", "args": {"designation": "SM1"}},
        operations={op: _arguments(fn) for op, fn in _OPERATIONS.items()},
        revisions=REVISIONS.copy(),
        skill_resource="skills/os-mech-kit/SKILL.md",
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
