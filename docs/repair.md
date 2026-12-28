# Reverse queries and local repair

A fixed [acceptance policy](audit.md) determines which designs qualify. The study
adds a search domain, optional targets and selection preferences. Keep both documents
outside the model. The following example increases shaft clearance by 0.3 mm while
retaining the plate's six world-coordinate bounds.

```python
from pathlib import Path
from os_mech import evaluate, loads
from os_mech.diagnosis import diagnose, sensitivity
from os_mech.repair import repair
from os_mech.optimization import optimize

def example(name):
    return loads(Path(f"examples/{name}.json").read_text(encoding="utf8"))

plate, fixed, task = map(example, ("plate", "shaft", "repair"))
start = {"bore": 10.7}
why = diagnose(plate, fixed, overrides=start)
assert why["findings"][0]["possible_drivers"][0]["input"] == "bore"
response = sensitivity(plate, fixed, task, overrides=start)
assert response["drivers"][0]["passing_values"] == [11, 11.1, 11.2]
answer = repair(plate, fixed, task, overrides=start)
assert answer["search"]["exhaustive"]
best = answer["best"]
assert best["overrides"] == {"bore": 11}
proof = evaluate(plate, fixed, overrides=best["overrides"], positions=answer["positions"])
assert proof["requirements_id"] == answer["requirements_id"]
assert proof["status"] == "pass"
assert abs(proof["checks"][0]["gap_mm"] - 0.5) < 1e-8
assert abs(best["cost"]["material_change_mm3"] - 122.710609) < 1e-5
```

[The example study](../examples/repair.json) enumerates six bore **radii**. The
baseline radius of 10.7 mm gives a 0.2 mm gap. The 11 mm choice passes and removes
the least material among the three passing choices. Inspect `best.impact.parts`
for the measured removed regions, added regions and affected feature IDs.

## Calls and evidence

All four calls take `(document, requirements, study, *, overrides=None, positions=None)`.
Use a part or a [project](project.md) with independent numeric parameters. A plain
assembly supports structural diagnosis. Wrap it in a project for editable dimensions
or placements. The same `requirements` argument as `evaluate` is mandatory. It can
be part checks, a rules document, assembly checks or an audit policy. The initial
model must build. Incorrect documents raise `ModelError`. A baseline kernel failure
raises `KernelError`. Later failed trials retain their own diagnostics.

- `diagnose` reports the **baseline** status. Its optional study enables measured
  one-factor probes. Without a study, supplied overrides are compared with the source.
  It tries restoring each changed independent input separately, up to 12 names in
  sorted order. The returned `reversion_study` and `unprobed_inputs` describe that
  scope. With no changes it traces structural dependencies only.
- `sensitivity` moves one named input at a time and ranks drivers. Each trial identifies
  the actual candidate, input value, status, previously passing checks that regressed,
  bounds movement and metric changes. `per_input` is a signed secant from the baseline.
  Geometry can switch topology or closest features between observations. Never use
  the secant as a feasibility certificate.
- `repair` ranks passing candidates by fewest changed inputs, least added plus removed
  stock, least normalized input movement and least envelope movement, in that order.
  A passing in-domain baseline wins immediately. Optional objectives break later ties.
- `optimize` ranks passing candidates by the supplied objectives in order, then by the
  repair costs. `pareto` lists nondominated candidate IDs for the nominated objectives
  or, by default, the four repair costs. Every reported alternative passed the hard
  checks. Only the evaluated alternatives participate in this comparison.

Check `findings` against `baseline.report.checks[index]`. `entry_features` identifies
where a parameter first enters a feature chain. `placements` includes inherited motion.
These are structural hypotheses. `restored_check_at` lists trials in which that specific
check passed. Other checks may have failed there. For example, moving a plate can clear
a shaft and simultaneously move a protected seat. Review the full candidate's `gates`
and `check_changes`. A study restricts driver analysis to its own variable names.

Each response has schema `os-mech/diagnosis-report/1`, `os-mech/sensitivity-report/1`,
`os-mech/repair-report/1` or `os-mech/optimization-report/1`. ID 0 is `baseline`. Positive
IDs refer to `candidates`. `best` contains a replayable row or null. A row's `overrides`
includes fixed starting overrides. `changes` records only the edited values. `positions`
contains the full starting pose, including joint defaults, held constant during replay.
Changing a joint's default value cannot evade a check at the installed pose.

## Study fields

Use `schema: "os-mech/repair/1"`, `units: "mm"` and a nonempty `variables` map.
Each of its 1–12 names must be an independent parameter in the source. Choose one
declaration per variable.

| Declaration | Meaning |
| --- | --- |
| `{"values":[9,9.5,10]}` | Absolute allowed choices, unique and finite |
| `{"min":9,"max":10,"step":0.1}` | Inclusive discrete grid. Decimal step must divide the span |
| `{"min":9,"max":10,"probe":0.02}` | Continuous interval with initial probe size. Default size is 1/16 of the span |

Discrete declarations allow up to 4096 values each. All ranges use the input's own
units. A baseline outside the declared domain supplies reference measurements only.
Normalized movement sums the absolute edits divided by the per-input range spanning
the domain and its starting value. `budget` counts distinct nominal points including
the baseline, default 32, maximum 256. Assembly stock volume and material changes
count each occurrence of each definition. A rigid placement edit can have zero
material cost. Protect the required locations with named interfaces, mates and
independent regions. `preserve_bounds_mm` optionally limits the maximum absolute
change to any of the six overall axis-aligned world bounds. Internal surfaces and
individual occurrences need separate checks.

The optional `target` selects one numeric observation and adds exactly one
`minimum`, `maximum`, positive `increase_by` or positive `decrease_by`. Relative
changes reference the measured initial value. An unresolved initial measurement
leaves a relative goal unknown. Use an absolute target when appropriate. Inspect
`baseline.metrics` for names. A check observation needs a `check` ID or a `kind`.
Use `part` and `kind` to disambiguate repeated IDs in an assembly audit. For a region,
`instance` selects one occurrence. Omitting it selects the smallest gap or the largest
violation over all tested occurrences.

| Source | Numeric metrics |
| --- | --- |
| Part and assembly clearance, `keep_empty` | `gap_mm`, `interference_mm3` |
| `keep_material`, `inside` | `outside_mm3` |
| Interface | `offset_mm`, `angle_deg`, `radius_error_mm` |
| Wall | `minimum_observed_mm`, `maximum_observed_mm` |
| Mate | `deviation_deg`, `angle_deg`, `diametral_clearance_mm`, largest `axis_offset_mm`, smallest `signed_gap_mm` |
| Explicit path | `sample_min_gap_mm`, `path_lower_bound_mm` for a fully bounded path |
| Audit screen | `shortest_edge_mm`, `thinnest_sample_mm` |
| Whole model | `volume_mm3`, `changed_inputs`, `material_change_mm3`, `normalized_input_change`, `bounds_change_mm` |

Only measurements available on a given check can be used. Missing observations
are null. For a gap over a specific assembly pair, supply a named clearance check
even when the audit also screens all pairs. The broad phase can discard distant
pairs without measuring an exact gap.

Partial, truncated or unresolved wall measurements do not satisfy a target or
rank a candidate. A numerical sample alone cannot certify the unresolved lines.

An optional `objectives` list uses the same selectors with `sense` set to `min` or
`max`. For instance, the following asks for greatest nominal clearance followed by
least material change. Every tested manufacturing case must still satisfy both the
fixed checks and the extra target and bounds constraint.

```python
robust_task = {
    **task,
    "objectives": [
        {"check": "shaft", "metric": "gap_mm", "sense": "max"},
        {"metric": "material_change_mm3", "sense": "min"}
    ],
    "robustness": {
        "schema": "os-mech/variation/1", "units": "mm",
        "dimensions": {"bore": {"minus_mm": 0.05, "plus_mm": 0.05}}
    }
}
trade = optimize(plate, fixed, robust_task, overrides=start)
assert trade["best"]["overrides"] == {"bore": 11.2}
assert trade["best"]["robustness"]["status"] == "pass"
assert len(trade["pareto"]) == 2
```

## Coverage and termination

Small discrete domains are enumerated when the nominal budget permits. Other
searches use one-factor probes, measured secant proposals, combined settings,
selected corners and local refinement. `passing_ranges` groups passing one-input
trials, split at observed rejections and at skipped discrete choices. Continuous
interiors remain unverified. `passing_values` lists the exact tested edits.

For sensitivity, repair and optimization, `pass` requires a fully verified in-domain
candidate. `fail` requires a fully enumerated finite domain with a confirmed rejection
at every choice. An incomplete search or unresolved alternative without a passing
candidate gives `unknown`. Read `search.stop`, `search.counts`, `search.exhaustive`
and per-row errors. Any gap target, tighter constraint or unresolved material
comparison can eliminate a nominally passing row. The result has no claim to global
optimality over untested inputs.

The optional `robustness` object accepts the full [manufacturing variation](tolerances.md)
study with schema `os-mech/variation/1`.
It adds fixed manufacturing controls, corner and sample evaluations to the nominal
budget. Inspect `search.variation_cases` for their separate count. Nominally rejected
alternatives can skip these extra checks. Study objectives rank nominal observations.
When varying manufacturing inputs, use a geometric target. Each perturbed case is
compared with the same original target and bounds. The variation report and any
extra `case_guards` accompany the candidate. Passing finite cases cannot establish
continuous coverage. Missing required audit scopes, including loads, stay unresolved.
