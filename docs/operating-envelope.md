# Operating envelopes

Use `operating_envelope` to ask which tested drive positions work across
a manufacturing study. An optional second coordinate searches for a feasible
response at each input. This is useful for a driven pin and a slotted wheel
or a slide with a moving stop. For a single pose with fit and datum controls,
use [robustness](tolerances.md).

```sh
os-mech example operating_envelope | os-mech task -
```

## Two disjoint windows

A 1 mm cube can slide past a second cube on either side of an obstacle.
The stop moves in Y and the slide in X. At zero drive, the first loss
of clearance on the specified grid lies between −2 and −1 mm. A second
window starts at +2 mm. A separate path check tests the interior of each
window while the stop stays fixed.

```python
from os_mech import operating_envelope

cube = {
    "schema": "os-mech/design/1", "units": "mm",
    "features": [{"id": "body", "op": "box", "origin": [0, 0, 0], "size": [1, 1, 1]}],
    "result": "body",
}

def slider(name, axis):
    return {
        "id": name, "part": "cube",
        "joint": {"type": "prismatic", "axis": axis, "value": 0, "limits": [-8, 8]},
    }

assembly = {
    "schema": "os-mech/assembly/1", "units": "mm",
    "parts": {"cube": cube},
    "instances": [slider("stop", [0, 1, 0]), slider("slide", [1, 0, 0])],
}
requirements = {
    "schema": "os-mech/assembly-requirements/1", "units": "mm",
    "checks": [{"id": "travel", "kind": "clearance", "left": "stop",
                "right": "slide", "minimum_mm": 0.2}],
}
study = {
    "schema": "os-mech/operating-envelope/1", "units": "mm",
    "drive": {"joint": "stop", "values": [0, 3]},
    "response": {"joint": "slide", "start": -4, "end": 4, "segments": 8},
    "validate_motion": {"segments": 1, "refine": 4},
}
report = operating_envelope(assembly, requirements, study)
first, second = report["cases"][0]["drives"]
assert [(r["start"], r["end"]) for r in first["runs"]] == [(-4, -2), (2, 4)]
assert first["widest_bounded_span"] == 2
assert second["widest_bounded_span"] == 8
assert report["status"] == "pass"
```

To see why intermediate samples matter, change the response to
`{"joint":"slide","values":[-4,4]}`. Both endpoints pass at zero drive.
The motion check finds a collision inside the sampled run. Its
`motion.first_failure` locates the earliest measured failure on the path.
The exact transition may lie earlier.

## Specify the study

Python and [task](tasks.md) arguments are `document`, `requirements` and
`study`, with optional fixed `overrides` for parameter leaves and `positions`
for joints. Use a native part, assembly or [project](project.md) and the same
requirements or [audit policy](audit.md) you would give `evaluate`. Only an
assembly has joints. Reuse of a built shape requires unchanged overrides.
Every pose is measured again against the same policy.

- `drive` is required. Omit `response` to require a passing trial at each
  drive value. Each axis selects exactly one `joint` or independent `parameter`.
  Supply strictly increasing or decreasing `values` (a singleton is allowed)
  or `start`, `end` and a positive integer `segments`. A range includes both
  endpoints. A revolute coordinate uses unwrapped degrees, a prismatic one mm.
  A parameter carries the units of its definition.
- Keep the two axes distinct. A grid coordinate cannot also come from fixed
  arguments, a dimension range or an offset. Native project expressions may
  bind the coordinates to several shapes and frames. See the finite
  [parameter graph](parameters.md) for accepted operations.
- Optional `dimensions`, `corners`, `materials`, `temperature`, `distributions`,
  `correlations`, `samples` and `seed` use the
  [variation rules](tolerances.md). Ranges apply around the fixed overrides.
  A shared source pairs the dimensional extremes. Use `reverse` to pair
  opposite extremes. Correlations between distinct sources apply to seeded
  draws. The nominal case is always included.
- Optional `deviations` is a list of unique named rows. Each supplies additive
  `parameters`, `positions` or both. The entire vector is applied together.
  Every realization is tested with no offset (`deviation.id` is null), then
  with each vector independently. Parameter offsets follow dimensional
  realization. Joint offsets follow the fixed pose or the realized assembly's
  defaults. They never accumulate from one trial to the next.

For example, a wheel project with four independent leaves can pair opposite
radius errors and apply a separate outward shift of both rotor axes. With
one shared varying source this gives three radius settings times two axis
configurations. Bind each axis position to both its frame and its pivot.

```json
{
  "dimensions": {
    "ring": {"minus_mm": 0.003, "plus_mm": 0.003, "source": "fit"},
    "hollow": {"minus_mm": 0.003, "plus_mm": 0.003, "source": "fit", "reverse": true}
  },
  "deviations": [
    {"id": "outward", "parameters": {"drive_x": -0.0045, "star_x": 0.0045}}
  ]
}
```

## Read and replay the evidence

The report schema is `os-mech/operating-envelope-report/1`. Each case records
the source ratios, realized overrides, temperature and offset vector.
Each drive row contains its trial `samples`. A trial carries its own status,
effective absolute `overrides`, `positions` and native `report`. If a build
failed before all defaults could be resolved, inspect the case vector and
the diagnostic in `report.error`. Other trials still run.

```python
from os_mech import evaluate

trial = first["samples"][0]
replay = evaluate(assembly, requirements, overrides=trial["overrides"],
                  positions=trial["positions"])
assert replay == trial["report"]
```

`trial_counts` covers individual trials, `drive_counts` covers drive rows and
`counts` covers specimens. With a response grid, an excluded output is
expected. A fully resolved grid with at least one passing trial gives
`sampled_status: pass`. An entirely rejected grid gives `fail` for the
requested samples only. A model error or an unresolved trial makes this
grid's sampled result `error` or `unknown`, even with other passing trials.
Across drive rows and cases, the status priority is error, fail, unknown,
pass. The overall status also includes requested motion and span checks.

`runs` groups consecutive passing samples in scan order. Inspect `transitions`
for every status change. `first_loss` and `first_recovery` bracket direct
pass-to-fail and fail-to-pass transitions. They never bridge errors or
unknowns. A singleton has zero sampled span. With no feasible sample the
span is null. Each case's `sampled_drive` and the report's
`common_sampled_drive` summarize drive availability on this basis. Different
specimens may need different responses at the same drive value.

`tightest` points to the least measured clearance margin, gap minus the
requested minimum in mm. `tightest_passing` uses passing trials only.
Missing or inconclusive clearance measurements are excluded. Other kinds
of checks retain their native decisions. Inspect interference volume and
contact diagnostics separately, since a zero distance can hide penetration.

## Continuous evidence at one fixed drive

`validate_motion` requires a joint response and an assembly requirements
document containing only explicit clearance pairs. For each multi-point
passing run it performs [joint-linear path checks](motion.md) between the
outer samples. The geometry, drive and all other joints stay fixed. Use
`segments` and optional `refine` as in the path policy. Every run retains its
generated requirements and native path report under `motion`. The check
fails on a witnessed blockage and stays unknown on unresolved coverage or
when there is no multi-point run to check.

`motion.intervals` marks a span bounded only where every listed pair has a
bound. A partial report preserves both bounded and inconclusive portions.
For complete coverage, `tightest_bound` identifies the smallest conservative
margin. `unmeasured_intervals` lists adjacent response samples outside the
attempted paths. Other parts, intermediate drive values, intermediate
tolerances and continuity of a [closed-loop branch](linkage.md) remain
unchecked.

Optional `maximum_span` is a nonnegative limit on connected response travel,
in the response coordinate's units. A bounded interval wider than the limit
gives `span_limit.status: fail`. A shorter interval, an isolated point or
samples without a motion proof leave this upper-limit decision `unknown`.
`margin_to_lower_bound` is the limit minus the widest verified interval.
A negative value beyond coordinate rounding is evidence of excess play.
A positive value cannot certify a maximum. The search makes no monotonicity
assumption or global claim about unmeasured branches.

## Limits

Each grid accepts up to 4,097 coordinates. At most 4,097 specimens including
nominal and 16,384 individual trials are allowed. Validation preflights
the largest possible number of multi-point runs and permits up to 262,144
potential native pair-path samples in total. Native path limits apply to
each pair. The CLI worker has separate time and output limits. Retaining
full evidence for large studies can require a larger worker allowance.
