# Coordinated operating stations

Use `run_stations(document, plan)` or the `run_stations` task for discrete
operating states of a project or assembly. A station rebuilds the current
geometry, solves the pose, activates its own requirements and measures the
result. Repeating a station gives the same pose independently of its neighbours.

```python
from os_mech import example, run_stations

args = example("run_stations")["args"]
report = run_stations(**args)
free, pressed = report["stations"]
assert free["part_ids"]["base"] != pressed["part_ids"]["base"]
assert pressed["positions"]["lid"] == 1.5
assert pressed["checks"][0]["status"] == "pass"
```

In this example a scalar input rebuilds the pad and drives the lid to the
same height. It models a prescribed shape. Spring force and release dynamics
would need additional assumptions. An agent can also express wheel rotations
or a hose length in a shared [parameter graph](parameters.md).

## Inputs

The plan schema is `os-mech/stations/1` with `units` of `mm`. List up to
256 `stations` with unique `id` values. Each starts from the supplied source.

- `overrides` set independent project inputs. Use `{"$":"height"}` in a
  project, station pose, linkage, fixture or check to read a resolved value.
  Use fixed numeric limits when the acceptance requirement must remain
  independent of a proposed design.
- `positions` set joint coordinates. Alternatively supply a
  [linkage](linkage.md) document with the `assembly` field omitted. This
  binds every constraint to the current geometry. An unsolved, ambiguous
  or underconstrained passive pose remains unresolved. Branch search follows
  the linkage request. The station reports `branch_search`. When false, it
  considers only the supplied starts and the outcome applies to the selected
  pose. Choosing a local seed does not rule out other branches.
- `always` on the plan and `checks` on an individual station contain named
  requests. Both sets are executed, even when their keys overlap. Supported
  keys are `requirements` for assembly checks, [audit](audit.md),
  [contacts](contacts.md), [intervals](intervals.md),
  [group_motion](group-motion.md) and [service](service.md). Use the
  corresponding request object without an assembly or positions. `contacts`
  takes an array. A station needs at least one active request. An empty
  measurement cannot satisfy it.
- Set `include_documents` to true to retain each bound native assembly.
  Replay it with its recorded `positions`. Reports carry the part, assembly,
  pose and input identities and preserve per-check evidence.

## Bind precomputed follower shapes

For a ribbon, belt or flexure with a discrete set of modelled shapes, declare
`configurations` on the plan. Each station then needs a `configuration` name.

```python
from copy import deepcopy
from os_mech import example, run_stations

scene = example("check_contacts")["args"]["assembly"]
thin = deepcopy(scene["parts"]["base"])
thin["features"][0]["size"][2] = 1.5
thin["datums"]["top"]["point"][2] = 1.5
plan = {
    "schema": "os-mech/stations/1", "units": "mm",
    "configurations": {
        "normal": {"at": {"positions": {"lid": 2}}, "parts": {"base": "original"}},
        "loaded": {"at": {"positions": {"lid": 1.5}}, "parts": {"base": thin}},
    },
    "always": {"contacts": [{"left": "lid", "right": "base", "reason": "pad"}]},
    "stations": [
        {"id": "free", "configuration": "normal"},
        {"id": "press", "configuration": "loaded", "positions": {"lid": 1.5}},
    ],
}
assert run_stations(scene, plan)["status"] == "pass"
plan["stations"][1]["configuration"] = "normal"
assert run_stations(scene, plan)["stations"][1]["reason"] == "configuration_mismatch"
```

The source assembly must be valid before any fixture is added or follower
replaced. A fixture cannot supply a missing part or parent to the source.

Every configuration explicitly binds the same existing `parts` to native
designs or `"original"`. The optional `add_parts` dictionary and
`add_instances` array introduce tooling or additional fixtures at that
state. The `at` guard requires the same set of named joint `positions`
and/or resolved project `parameters` across configurations. Guard values
are literal and compared exactly. Prefer independent drive coordinates to
computed passive angles. A mismatch fails before measuring a stale shape.
Guard all inputs that select a shape. The engine cannot infer whether a
supplied shape is a valid physical response to those inputs.

Coverage is limited to the listed states. Even two successful endpoints
leave the transition open. Request a bounded path or a service sequence
inside a state when its assumptions apply. Continuous deformation and
unmodelled operations are outside this check.
