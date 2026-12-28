# Parametric projects

A project binds shared numeric inputs and constrained profiles to an ordinary design or
assembly. Store one editable project, a separate acceptance document, and the identifiers
of the tested revision. The emitted design or assembly can be replayed directly. Existing
standalone designs continue to support local [parameter expressions](parameters.md).

```python
from os_mech import compile_project, instantiate, explain, evaluate

def c(name, kind, *refs, **fields):
    return {"id": name, "kind": kind, "refs": list(refs), **fields}

plate = {
    "schema": "os-mech/project/1", "units": "mm",
    "parameters": {"length": 12, "width": {"op": "div", "args": ["$length", 2]},
                   "gauge": 3},
    "sketches": {"blank": {
        "schema": "os-mech/sketch/1", "units": "mm",
        "points": {"a":[0,0], "b":[10,1], "c":[11,6], "d":[0,5]},
        "constraints": [
            c("origin","fixed","a"), c("bottom","horizontal","a","b"),
            c("right","vertical","b","c"), c("top","horizontal","c","d"),
            c("left","vertical","d","a"),
            c("long","distance_x","a","b",value={"$":"length"}),
            c("short","distance_y","a","d",value={"$":"width"})
        ],
        "profile":["a","b","c","d"]
    }},
    "model": {
        "schema":"os-mech/design/1", "units":"mm",
        "features":[{"id":"stock", "op":"extrude", "profile":{"$profile":"blank"},
                     "height":{"$":"gauge"}, "z":0}],
        "result":"stock"
    }
}
assert abs(instantiate(plate).volume_mm3 - 216) < 1e-6
compiled = compile_project(plate, overrides={"length":20})
proof = evaluate(plate, overrides={"length":20})
assert proof["project"] == compiled["context"]
assert abs(proof["volume_mm3"] - 600) < 1e-6
assert explain(plate)["features"][0]["parameters"] == ["gauge","length","width"]
```

- `parameters` uses the same graph rules as a standalone part. Only literal leaves may
  be overridden. `{"$":"name"}` binds a shared value in the model or in a sketch.
  Local `"$name"` strings still refer to the containing design's or sketch's own parameters.
- `sketches` is optional. `{"$profile":"name"}` in the model inserts the closed profile
  of a [solved sketch](sketch.md). Underconstrained, conflicting or detected ambiguous
  profiles stop compilation. Compilation always searches for competing solutions,
  even when `search_branches: false` was used for exploratory solves. The solver
  is local. Unseen branches can exist.
- `compile_project` performs binding. Use `instantiate` for full geometric validation.
  `evaluate` returns a part, assembly or [audit](audit.md) report, with the project
  context attached. A report with no requirements can be `not_run`.
- `explain` lists upstream expressions, the driving inputs of each feature including
  its operands and frame, inherited world-placement inputs and separate local graphs.
  This is structural influence. An inactive cutter or symmetry can make the measured
  sensitivity zero. A project map can drive dimensions in several part definitions
  and their relative placements at once.
- To close an assembly loop, use the emitted assembly with [linkage](linkage.md)
  constraints. Verify returned positions against independent physical requirements.
  Solver convergence on its own says nothing about interference.
