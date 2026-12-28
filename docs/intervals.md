# Measure material and gaps on directed segments

Use `analyze_intervals(assembly, request, *, positions=None)` to measure the
material of one or more occurrences along straight lines at a single pose.
The first argument accepts an assembly document or a built `Assembly`.
The [task](tasks.md) operation `analyze_intervals` takes the same arguments
with an assembly document. Run `os-mech example analyze_intervals` to get
a complete task.

## How much of a ring is continuous?

At the default pose of the [barrel](../examples/barrel.json), a diameter line
crosses two 2 mm walls. Adding them gives 4 mm of material. The longest
uninterrupted span is only 2 mm.

```python
from os_mech import Assembly, example
from os_mech.intervals import analyze_intervals

scene = Assembly(example("barrel.json"))
request = {
    "schema": "os-mech/interval-analysis/1",
    "units": "mm",
    "instances": ["ring"],
    "segments": [{"id": "diameter", "start_mm": [-20, 0, 9], "end_mm": [20, 0, 9]}],
    "checks": [
        {"id": "walls", "metric": "span_count", "targets": ["ring"], "minimum": 2, "maximum": 2},
        {"id": "engagement", "metric": "continuous_mm", "targets": ["ring"], "minimum": 3},
        {"id": "opening", "metric": "gap_mm",
         "targets": [{"id": "ring", "span": 0}, {"id": "ring", "span": 1}]},
    ],
}
report = analyze_intervals(scene, request)
walls, engagement, opening = report["checks"]
assert report["status"] == "fail" and report["complete"]
assert walls["status"] == "pass"
assert engagement["worst"]["margin"] == -1
assert opening["samples"][0]["value"] == 14
assert report["segments"][0]["layers"]["ring"]["total_mm"] == 4
```

## Which layer comes first?

Use the following JSON as `request` with the same assembly. The axial line
crosses the ring, then the housing shoulder. At the default pose the gap is
7 mm and the group's union measures 6 mm. With `positions={"ring": 16}`
the gap is −1 mm, the common length is 1 mm and the union measures 5 mm.
The order, gap and overlap criteria all fail.

```json
{
  "schema": "os-mech/interval-analysis/1",
  "units": "mm",
  "source": "fixture-A/shoulder",
  "segments": [{"id": "axial", "start_mm": [8.5, 0, 6], "end_mm": [8.5, 0, 23]}],
  "groups": {"stack": ["ring", "housing"]},
  "checks": [
    {"id": "sequence", "metric": "ordered", "targets": ["ring", "housing"]},
    {"id": "seat-gap", "metric": "gap_mm", "targets": ["ring", "housing"], "minimum": 0},
    {"id": "shared", "metric": "common_mm", "targets": ["ring", "housing"], "maximum": 0},
    {"id": "layers", "metric": "total_mm", "targets": ["stack"]}
  ]
}
```

## Request and criteria

Supply `schema`, `units` and a nonempty `segments` array. Each segment has a
unique ID and two world XYZ points more than 0.000002 mm apart. Distance
zero is the segment's own start. Compare endpoints only within a segment.
Reversing a segment reverses layer order and span indices. Reverse the target
order too to measure the same gap.

- `source` optionally identifies the fixture or inspection revision.
- `instances` selects unique occurrence IDs. Omit it to include all instances.
  A supplied list must be nonempty. `accelerate` defaults to true and has
  the same meaning as for [world probes](probes.md).
- `groups` maps a new name to one or more distinct selected instances.
  A group's spans are the union of its members. A name cannot shadow an
  instance or refer to another group.
- `checks` is optional. Each check has a unique `id`, a `metric` and a list
  of `targets`. Its optional `segments` list restricts it to those segment IDs.
  A target is an instance or group name. For numeric metrics, a target such
  as `{"id": "ring", "span": 1}` selects one zero-based span along the line.
  Use distinct indices to compare two spans of the same layer. Comparisons
  between different layers require disjoint membership except for unions.

| Metric | Targets | Value on each requested segment |
| --- | --- | --- |
| `span_count` | One | Number of disjoint spans |
| `total_mm`, `continuous_mm`, `shortest_mm` | One | Sum, longest or shortest material span |
| `start_mm`, `end_mm` | One | First entry or last exit distance |
| `union_mm`, `union_continuous_mm` | At least two | Total or longest span covered by any target |
| `common_mm`, `common_continuous_mm` | At least two | Total or longest span shared by every target |
| `gap_mm` | Two | First entry of the second target minus last exit of the first |
| `ordered` | One or more names | Exact non-overlapping sequence of every selected layer |

Union merges touching and overlapping spans. Every positive gap breaks
continuity. An endpoint alone contributes zero common length. A negative
`gap_mm` can mean overlap, reversed order or interleaved spans. Use
`common_mm` for the actual shared length. For `ordered`, repeat a name
for each disjoint component. A named group replaces its members. Unlisted
selected instances still count as extra layers if the line crosses them.

Numeric checks accept inclusive `minimum` and/or `maximum` in millimetres,
or nonnegative integers for `span_count`. Only gap bounds can be negative.
Omit both bounds to measure without a verdict. Specify any required design
tolerance in the bounds. `ordered` always tests the supplied sequence and
takes no numeric bounds.

A resolved empty layer has zero spans and zero material lengths. An endpoint,
gap or explicit span that requires missing material has no numeric value.
Such a check fails when bounded and returns `unknown` when measurement-only.

Requests allow up to 1,024 segments, 256 instances, 128 groups, 256 checks
and 65,536 evaluations. Each segment costs one evaluation per instance and
per group member. Add one per check target on each segment in its scope.
Order checks also include every selected instance on each such segment.
Invalid or over-budget requests raise `ModelError`.

## Reading the evidence

The `os-mech/interval-report/1` result preserves the raw [probe report](probes.md)
under `probe`. The `assembly_id`, `pose_id`, `input_id` and `probe_id` identify
the assembly, pose, segment list and raw probe query. `request_id` binds
the full analysis request, including source, groups and bounds. `query_id`
also binds the measurement and software versions.

- `segments` follows request order. Each `sequence` item points to
  `probe.paths[i].events[event_index].intervals[span_index]` for segment
  index `i`. The flags `at_start` and `at_end` mark spans reaching the finite
  limits. They give no thickness beyond those limits.
- `layers` contains one summary per selected instance and group. The
  segment's `union` and `common` use all selected instances. Spans include
  directed distances and world entry and exit witnesses. `gaps_mm` holds
  consecutive entry-minus-previous-exit differences.
- Each check's `samples` names the measured segment, value, status and
  evidence. A numeric margin is the smaller distance to the supplied
  bounds, negative on violation. `extrema` reports the minimum and maximum
  measured samples. Check `extrema.complete` before using them as bounds.
  `worst` identifies the limiting sample for a criterion or an unresolved
  witness when a result is unknown.
- `issues` preserves unresolved occurrences and reasons even when another
  occurrence blocks the line. A confirmed first wall can coexist with an
  unresolved sliver on a second wall of the same part. The raw probe can
  prove blockage in this case. The analysis counts the pair as unresolved,
  records the omitted candidate and withholds affected layer values.
  Checks using only resolved layers remain independently readable.

### Precision on a long line

Two faces at 2 mm and 2.000000005 mm can have the same rounded distance
from a start at −100,000,000 mm. The analysis rechecks each confirmed
crossing on a shorter line bounded by the local solid, using the same
direction for both cuts of a reversed pair. It matches the crossed faces
to the raw evidence, uses their geometry where available and clips the
result back to the requested segment. The original `probe` stays intact.

Parent frames and joint displacements are composed before rounding to
world coordinates. Two locally different heights can map to one displayed
coordinate far from the origin. A shallow crossing can magnify that height
difference into a measurable gap. Repeated copies placed by separate
world frames can share a nominal end plane only when their orientations
and declared anchor agree and their stations differ by at most 10⁻¹² mm
along the line. Explicit relative placements keep their original offsets.

For a sphere, cylinder or cone the native crossing selects the branch of the
intersection. The analysis solves for the crossing on the original line
and checks agreement with the local cut before clipping. A shallow line
can turn a small change in a cone's semi-angle into a much larger change
in the station. The analysis checks the crossing across neighbouring
representable angles and carries that uncertainty into the limits.

For other surfaces, such as a torus, the analysis requires strictly
interior and exterior witnesses on opposite sides of the local crossing.
The interval between the witnesses is carried through clipping, ordering
and bound checks. If the crossings cannot be matched or the measurement
cannot distinguish neighbouring boundaries, the affected layer returns
`unknown` with an issue of `station_precision`. A gap below the measurement
resolution cannot establish continuity.

The calculation keeps rational distances exact and bounds irrational
square roots for curved crossings and oblique segment lengths. If the
remaining numerical uncertainty straddles a check limit, that sample
returns `unknown` with reason `station_precision`, no value and no margin.
Other checks on the same segment can still give a verdict.

Differences and limits are evaluated before rounding distances for JSON.
Use `gaps_mm`, `thickness_mm` and the reported check `margin`
directly. Subtracting two displayed distances can lose a small gap or
violation. No design tolerance is added to join adjacent spans.

A confirmed failure takes priority over `unknown`. Any unresolved pair
prevents an overall pass and sets `complete` to false. Fully measured
requests without criteria return `ok`. Satisfied criteria return `pass`.
Coverage is limited to the supplied lines at this pose. It establishes
neither three-dimensional clearance nor load capacity, thread strength or
continuity between sample lines.
