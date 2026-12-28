# Replaying the 49-hole plate benchmark

Run the [benchmark](../benchmarks/incremental.py) from the repository root
in a [prepared environment](../CONTRIBUTING.md).

```sh
uv run --no-sync python benchmarks/incremental.py --grid 7 --rounds 5
```

The default is one round on a 7 × 7 grid. For a shorter check use `--grid 3`
or `--grid 5`. Each run prints one JSON summary. Exit 0 means all analytic
checks, identities and reuse counts matched, including the expected failure
cases. Exit 1 reports a mismatch. There is no timing threshold.

## Drawing and criteria

The 120 × 90 × 6 mm plate is centred on X and Y with its bottom at Z = 0.
Hole centres lie on an 18 × 14 mm pitch. Each of the 48 fixed bores has
radius 1.5 mm. The centre bore is last. The design contains one box, one
cylinder per hole and one cut per cylinder, for 99 ordinary features.
All cuts pass through the plate. Smaller grids retain the same spacing,
plate size and centre bore.

Both modes run the [frozen shaft check](../benchmarks/m0/shaft.json) for a
10.5 mm radius shaft and a minimum gap of 0.5 mm. For grid width `g` and
each viable centre radius `r`, the independent expectations are

```text
volume_mm3       = 6 × (120 × 90 − π × ((g² − 1) × 1.5² + r²))
gap_mm           = max(0, r − 10.5)
interference_mm3 = 6π × max(0, 10.5² − r²)
```

The script checks volume and overlap to 10⁻⁶ mm³ and gap and closest-point
separation to 10⁻⁸ mm. Interference must have null closest points. Checks
also cover the report and criterion verdicts, reasons, design IDs, fixed
requirements ID and ordered lists of rebuilt and reused feature IDs.

## Candidate sequence

Both paths start at radius 11 mm. The [feature cache](cache.md) holds
exactly one full design's feature count. A passing size change replaces
the two results associated with the previous centre bore.

| Case | Radius (mm) | Required outcome | Warm reused / built at 7 × 7 |
| --- | ---: | --- | ---: |
| Larger | 11.5 | Pass with 1 mm gap | 97 / 2 |
| Interference | 10 | Fail with 61.5π mm³ overlap | 97 / 2 |
| Short gap | 10.8 | Fail with 0.3 mm gap | 97 / 2 |
| Empty cut | 100 | The tool removes all stock. Expect `solid_count` at `plate` | No report |
| Recovery | 11.5 | Reuse the last accepted geometry and check it again | 99 / 0 |
| Boundary | 11 | Pass exactly at the requested 0.5 mm gap | 97 / 2 |

Each round ends at the starting radius. The cold path uses `max_features=0`
and must rebuild all 99 features on every completed call. The same sequence
runs serially in each mode. Which mode runs first alternates by round.

## Reading the timings

`prime_ms` covers the first full build in each mode, including the initial
native import in the first cold call and cache population in the warm call.
These two calls are excluded from the steady-state results. The timer surrounds
`FeatureCache.evaluate`, including geometry copies, validation and the fresh
clearance report. Fixture reading, independent comparisons and JSON encoding
are outside the timer.

`completed_reports` combines the five completed calls per round in each mode,
including rejected geometry checks and the recovery hit. `cases` gives the last
verified measurements and separate timings across all rounds for each case.
The intentional empty cut has its own timing and a null design ID. P50 is the
median and P95 is the observation at rank ⌈0.95 × sample count⌉ in ascending
order. For short runs this often gives the maximum. Use repeated runs on the
same machine and compare individual cases as well as the aggregate. These are
in-process wall times for sequential cuts. They exclude process startup,
exports and any external tools.

## One local run

Five rounds of the 7 × 7 grid using engine commit `2a32b54` on Windows AMD64,
CPython 3.14.8 and `cadquery-ocp-novtk` 8.0.1.2.0 produced the following
times for completed reports. All checks matched.

| Mode | Reports | P50 (ms) | P95 (ms) |
| --- | ---: | ---: | ---: |
| Full rebuild | 25 | 1417.896 | 1489.849 |
| Warm feature cache | 25 | 114.876 | 126.324 |

In the warm runs, changing the radius from 11 to 11.5 mm took a median
121.678 ms. Returning to that 11.5 mm design after the three unsuccessful
candidates reused all 99 features and took a median 58.509 ms. The order
and position of the variable cut matter when comparing other designs.
