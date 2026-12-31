# Agent tasks

Start with `os-mech capabilities`. It lists feature operations, optional fields, task
names, arguments and bundled guides. `os-mech describe evaluate` returns a task template.
`os-mech describe cylinder` returns feature fields, limits and a runnable example design.
The `brep` operation instead gives import instructions for an actual file.
`os-mech guide project` reads an installed guide as JSON, including worked examples.
Guides are available offline. Begin with [protocol](protocol.md) for primitive parts,
[project](project.md) for cross-part parameters, [audit](audit.md) for acceptance
and [workspace](workspace.md) for collaboration. Use [repair](repair.md) for
diagnosis and search, [tolerances](tolerances.md) for analytical or rebuilt
variation and [session](session.md) for repeated candidates and poses.

For fasteners, driver clearance, machining, materials and drawing annotations, read
the `kit` object in `os-mech capabilities`. The kit is included. Its `capabilities`,
`guide` and `example` arrays are commands to run without a shell. Use
`os-mech kit capabilities` to discover all operations and arguments, then pipe
`os-mech kit example fastener_group` to `os-mech kit run -`. In Python, use
`from os_mech import kit` and `kit.run(kit.example("fastener_group"))`.

For posed assemblies use [check_paths or probe_segments](probes.md),
[check_gauges](gauges.md) and [check_group_motion](group-motion.md).
For a single part use [axial_profile](axial-profile.md). Each name works
with `example`, `describe` and `task`. To try a finite check from an installed
wheel, run `os-mech example check_paths | os-mech task -`.

For machine verification, pick a task by the claim you need to check. Read
`capabilities.machine_checks` for limits, schemas and available interval metrics.
For separate model and request files see the [CLI forms](protocol.md).

| Claim | Task |
| --- | --- |
| A seat is present at the specified location | [check_contacts](contacts.md) with local patches and [contact evidence](contact-proof.md) |
| A layer is continuous through a stack | [analyze_intervals](intervals.md) with a directed line and named layers |
| A group can follow a long straight approach | [check_group_motion](guided-motion.md) with `proof` set to `straight` |
| A part is absent before the next move | [check_service](service.md) with inventory conditions |
| A different shape and drive apply at each position | [run_stations](stations.md) with linked inputs and discrete fixtures |
| Tolerances and operating coordinates act together | [operating_envelope](operating-envelope.md) with independent acceptance criteria |

Try `os-mech example run_stations | os-mech task -`. The bundled guide
`os-mech kit guide tapped` describes measured tapped-hole stacks and tool checks.

A path report keeps its original `clear`, `blocked` or `unknown` status.
Workflow steps retain that value in `result_status` and use `pass`, `fail`
or `unknown` for control flow. A blocked sample stops a default workflow.
Use the packet manifest and the producer's exclusion counts to check coverage
before drawing a conclusion from a clear result.

Every guide also returns `links`, a map for the relative paths in its Markdown.
Drop the fragment after `#` when looking up a link. A `guide` value is a topic
for `os-mech guide`. An `example` value names an installed input for `os-mech example`.
Entries marked `source` point into the checkout and are optional for offline use.
For example, the [workflow input](../examples/agent-workflow.json) resolves to
`{"example":"agent-workflow.json"}`.

## Run an example from the installed package

`os-mech example NAME` emits one editable input, without running a CAD operation.
It works offline in a fresh directory. A task name produces a runnable task or
workflow. A feature name produces a design, except for `brep` which requires
supplied CAD. A listed JSON filename retrieves a built-in document. For example
`repair.json` is a study definition and `repair` supplies the complete job,
including the baseline design and requirements. See `capabilities.examples`.
Use `os_mech.example(name)` from Python.

```sh
os-mech example helix | os-mech run -
os-mech example repair | os-mech task -
os-mech example merge_designs --out proposals.json
os-mech task proposals.json
os-mech example rules/production.json --out production.json
```

The `diagnose` and `tolerance_report` examples deliberately return `fail`
(exit 1). The CAD comparison example returns `changed`. Both `changed` and
`unchanged` identify resolved comparisons and exit 0. Neither establishes fit.
The task examples generate intermediate observations, revisions and geometric
references from their own inputs, so a stored reference cannot silently stand
in for the newly computed one.

Send one UTF-8 JSON object to `os-mech task -`, or give a file path. For instance:

```json
{"schema":"os-mech/task/1","units":"mm","op":"audit","args":{
  "subject":{"schema":"os-mech/design/1","units":"mm","features":[
    {"id":"pin","op":"cylinder","origin":[0,0,0],"radius":2,"height":8}
  ],"result":"pin"},
  "policy":{"schema":"os-mech/audit/1","units":"mm",
            "screen":{"minimum_edge_mm":0.1},"required":["small_edges"]}
}}
```

The result is the operation's normal document. Numeric vectors and arrays are returned
in `value` and the bare parameter map in `values`. An operation can succeed with no
acceptance decision. A `not_run` result has not checked requirements. `pass` applies
to the declared scope. Inspect unknowns, held-out acceptance criteria and coverage.
See `os-mech describe NAME` for accepted argument names. The registry contains explicit
data-only operations. No task executes user code or reads arbitrary files.

## Multiple steps

```json
{
  "schema":"os-mech/workflow/1","units":"mm",
  "inputs":{"values":{"pitch":2,"diameter":6,"r":{"op":"div","args":["$diameter",2]}}},
  "steps":[
    {"id":"size","op":"resolve_parameters","args":{"raw":{"$from":["inputs","values"]}}},
    {"id":"tip","op":"helix_point","args":{
      "radius":{"$from":["size","values","r"]},"pitch":{"$from":["size","values","pitch"]},"turn":1.5}}
  ],
  "outputs":{"end_mm":{"$from":["tip","value"]}}
}
```

`{"$from":["step","field",0]}` selects earlier results or named `inputs`. A unique
`{"id":"..."}` can address an entry in a list instead of a numeric index. There are
no forward references, loops, automatic interpretation of values retrieved from data,
or external requests. A step with `fail`, `unknown`, a missing reference or a modeling
error stops by default. For a diagnostic sweep, `"on_failure":"continue"` allows later
steps after a failed or inconclusive domain check. The combined status still reports
the adverse result. Exceptions and execution errors always stop. A reference status
`matched` succeeds, `deleted` fails, and ambiguous or split references remain unknown.
By default `outputs` contains every step's result. An explicit output projection reduces
the return size on normal completion. A stopped workflow returns all available results.
Each summary row records `result_id` and `result_schema`. Its `status` controls
execution. `result_status` preserves the operation's original decision, or `null`
for a data-only response without a status. A probe that misses the part can yield
`empty` and an evaluation without requirements can yield `not_run`. Both let the
workflow proceed with `status: "ok"`. Retain the final audit and the revision it
checked in `outputs`. Use that audit for acceptance even when another step passed.
The same two status fields appear on a saved-result summary from `--out`.

A workflow accepts at most 128 steps
and has a 64 MiB aggregate budget for serialized input, substitutions and intermediate
results. These limits do not bound native memory use.

The full [agent workflow](../examples/agent-workflow.json) checks a mandrel envelope,
thins a sleeve, rechecks the independent policy and measures its actual wall.

```python
from os_mech import run_task, isolated_task
request = {"schema":"os-mech/task/1","units":"mm","op":"array_frames",
           "args":{"count":4,"angle_deg":90,"pivot":[0,0,0]}}
assert len(run_task(request)["value"]) == 4
assert run_task(request) == isolated_task(request)
```

`run_task` executes in process. `isolated_task` and the default CLI task path use a fresh
worker (120 seconds, 64 MiB response by default, including the internal envelope).
Set `--timeout-s` and `--max-output-bytes` to change those limits. `--in-process` selects
the direct path without either limit. A worker failure means verification was unavailable.
This is crash containment. A host receiving untrusted CAD needs its own OS sandbox,
access controls, memory and execution limits.

## CLI shortcuts

```text
os-mech import supplied.step --out imported.json
os-mech import supplied.brep --units mm --repair --out restored.json
os-mech compile project.json --set length=20 --out resolved.json
os-mech explain project.json
os-mech solve linkage.json --set angle=30
os-mech audit project.json --requirements policy.json
os-mech run project.json --set length=20 --requirements policy.json --step reviewed.step
os-mech task request.json --out result.json
```

`import` and `compile` save the editable document when `--out` is supplied, retaining
provenance on stdout. Without `--out` the response includes `document`. `task`, `solve`,
`explain` and `audit` save their entire results with `--out`. Existing files are never
overwritten. Each non-help invocation writes one JSON document. The process exits
with 0 for normal output, 1 for a failed check, 2 for a malformed request or I/O
error and 3 for an unresolved result. Use the report to determine what was checked.
