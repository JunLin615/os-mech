# Finite paths through a posed assembly

Use `check_paths` for a manifest of connected centerlines. Use `probe_segments`
for independent straight segments in assembly world coordinates. Both measure
against the built solid of each selected occurrence at one absolute pose.
All lengths are in millimetres.

## Try the movable ring

The supplied barrel has a ring with a 7 mm opening radius. Both sample paths
pass at its default position. Move the ring to 20 mm and the outer path
crosses its material on segment 1. The axial path stays clear.

```sh
os-mech paths examples/barrel.json examples/probes/paths.json --roles examples/probes/roles.json
os-mech paths examples/barrel.json examples/probes/paths.json --roles examples/probes/roles.json --position ring=20
os-mech probes examples/barrel.json examples/probes/segments.json --instance ring
```

The last command probes only the ring. Omit `--instance` to include all
occurrences or repeat it for a subset. Both commands support `--position`,
`--out` and `--no-accelerate`. Exit codes are 0 for clear, 1 for blocked,
2 for invalid input or command failure and 3 for unknown.

```python
from os_mech import Assembly, check_paths, example, probe_segments

scene = Assembly(example("barrel.json"))
packet = example("probes/paths.json")
roles = example("probes/roles.json")
assert check_paths(scene, packet, roles)["status"] == "clear"
report = check_paths(scene, packet, roles, positions={"ring": 20})
assert report["by_path"] == {"clear": 1, "blocked": 1, "unknown": 0}
event = report["paths"][1]["events"][0]
assert (event["instance"], event["segment"]) == ("ring", 1)
print(event["intervals"][0]["entry_mm"])

segments = example("probes/segments.json")["segments"]
assert probe_segments(scene, segments, instances=["ring"])["status"] == "clear"
moved = probe_segments(scene, segments, positions={"ring": 4})
assert moved["paths"][1]["status"] == "blocked"
```

An assembly document also works as the first argument. Reusing an `Assembly`
retains its local measurements across poses. The [task](tasks.md) operations
`check_paths` and `probe_segments` take the same arguments with an assembly
document. Run `os-mech example check_paths` for a complete request.

## Supply the geometry and scope

```json
{
  "schema": "os-mech/polyline-set/1",
  "units": "mm",
  "source": "fixture/inspection/rev3",
  "frame": {"origin": [0, 0, 0], "x": [1, 0, 0], "z": [0, 0, 1]},
  "path_ids": ["probe-A"],
  "paths": [{"id": "probe-A", "vertices_mm": [[0, 0, -2], [0, 0, 10], [1, 0, 24]]}],
  "metadata": {"sample": 3}
}
```

Only `metadata` is optional. It must be a finite JSON object. The producer owns
its meaning. Supply a nonblank source identifying the evidence and a rigid
[frame](protocol.md) mapping the vertices to assembly world. Its X and Z axes
are orthogonal unit vectors. The Y axis is Z cross X. The nonempty manifest
must list every delivered path ID exactly once. IDs are printable, nonblank
strings. Each path needs at least two finite XYZ vertices. Consecutive
vertices must be more than 0.000002 mm apart.

Supply a separate role map keyed by **instance ID**, for example
`{"housing": "obstacle", "ring": "obstacle"}`. Classify every occurrence
exactly once. Only `obstacle` instances participate, with at least one required.
Roles `optical` and `reference` explicitly exclude occurrences from this check.

For independent world probes, the CLI reads an object such as
`{"segments": [{"id": "A", "start_mm": [0, 0, -2], "end_mm": [0, 0, 24]}]}`.
Python and tasks take just the nonempty array as `segments`. Each unique ID
becomes a one-segment path. The same coordinate and length rules apply.

## Read the evidence

Reports use `os-mech/path-report/1` and `os-mech/probe-report/1`. A confirmed
material crossing makes a path `blocked`. Otherwise any unresolved pair
makes it `unknown`. All remaining paths are `clear`. The same order applies
to the overall `status`.

- `by_path` counts paths once each. `paths` follows manifest or segment order.
  Each row lists all non-clear events, including unknowns on a blocked path.
- An event names the instance, part and zero-based segment. Its `start_mm`
  and `end_mm` are world points. The `local_` fields give the corresponding
  part coordinates. Within `intervals`, `start_mm` and `end_mm` are distances
  along the directed segment. Each interval has a `thickness_mm`, world
  `entry_mm` and `exit_mm`, and matching local points.
- `pairs` counts segment–instance pairs. A segment crossing both walls of
  one ring is one blocked pair with two intervals. `by_instance` includes
  each selected occurrence's world frame, design ID and pair counts.
- `input_id` binds the whole packet, including metadata, or the segment list.
  `assembly_id` and `pose_id` match the assembly report. `query_id` also binds
  the selected scope, settings and versions. Check these before reusing evidence.

The ordinary [material probe](protocol.md) requires two exterior endpoints.
For `endpoint_not_outside` the assembly query retries on a line extended
beyond the stock bounds. It clips the measured intervals back to the original
segment and requires a span above 0.000002 mm with a strictly interior midpoint.
Confirmed overlaps keep the original reason in `rechecked`. Endpoint-only
contact, unresolved tangency and insufficient precision remain `unknown`.
An extension alone cannot establish either a blockage or an empty segment.

The default broad phase skips disjoint padded local boxes. For batches of at
least eight segments, two cylinder measurements can also establish an empty
region along local Z. A pilot gauge suggests a radius and a larger gauge must
independently clear the solid. The segment must fit inside that radius across
the padded stock Z range. Unavailable gauge evidence falls back to individual
probes. See `bore_bounds`, `pairs.box_culled`, `pairs.bore_culled`,
`pairs.probed` and `pairs.rechecks`. Set `accelerate=False` to disable both
shortcuts when comparing results.

An acceleration bound can establish clearance when a direct, very long line
query is numerically inconclusive. A span within the propagated coordinate
and placement uncertainty of the cutoff remains unresolved. Rotating or
translating the same short segment must not promote roundoff to a hit.

## Consume an optical trace

The optional [OS Optics Kit producer](https://github.com/JunLin615/os-optics-kit/pull/377)
exports `os-mech/polyline-set/1`. Pass its packet directly as the second
argument of `check_paths`. Supply the actual DESIGN-to-world transform on
export and the matching mechanical pose on import. The producer reports
sampling, excluded rays, surface history and branch identity. Track those
records alongside the mechanical verdict. A blocked or lost optical sample
can be absent from the supplied polylines.

Use [temporary gauges](gauges.md) for finite-width solids. See the
[optomechanical flight](../benchmarks/optomech/README.md) for paired projects,
transforms and regression controls.

**Coverage is limited to the supplied finite centerlines.** A clear report
does not establish a clearance distance, beam diameter, continuous field,
power transmission or completeness of the producer's samples. Regenerate
the paths when a design or pose change affects their trajectories.

Even when every line is clear, `coverage.continuous_region` and
`coverage.convergence` remain `unchecked`. The mechanical report also
counts `coverage.unresolved_pairs`, including uncertain segments on paths
where a different segment already establishes a blockage.
