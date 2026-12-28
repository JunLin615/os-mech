# External straight-segment adapter

The [adapter](../examples/beam_adapter.py) converts [three synthetic
segments](../examples/beam.json) into a protected volume and measures its
clearance inside a stepped barrel. It uses the public OS Mech API and Python's
standard library. The input file can come from an external program. No optical
engine or viewer is required.

For a list of finite centerlines with per-instance attribution use
[paths and probes](probes.md). For a temporary beam envelope at a single
assembly pose use [gauges](gauges.md). The adapter below is useful when
the intended requirement is a protected volume built from straight segments.

## Run the example

After installing OS Mech, run these commands from the checkout root.

```sh
python examples/beam_adapter.py examples/beam.json --bore 8.6
python examples/beam_adapter.py examples/beam.json --bore 9 --step barrel.step
```

The first command exits 1 because the measured gap is 0.48 mm. The second
exits 0 and writes the world-placed barrel to a **new** STEP file. `--bore`
is the smaller bore **radius** in millimetres. It defaults to 9 and must be
strictly between 0 and 13. The minimum clearance is fixed at 0.5 mm. Use
`-` as the input filename to read UTF-8 JSON from stdin.

| Bore radius (mm) | Euclidean gap (mm) | Envelope overlap (mm³) | Outcome |
| ---: | ---: | ---: | --- |
| 9 | 0.8 | 0 | pass |
| 8.625 | 0.5 | 0 | pass at the threshold |
| 8.6 | 0.48 | 0 | fail, insufficient gap |
| 7.75 | 0 | 2.050762 | fail, interference |
| 6.5 | 0 | 65.973446 | fail, interference |

## What the envelope covers

The example's input schema is `example/straight-segments/1`. It requires
millimetres, a source ID and revision, a local-to-world [frame](frames.md)
and a scope of `listed_straight_segments`. The scope declares the full sample
ID list and the two local Z stations, 0 and 8 mm. Every ID must occur exactly
once with a finite XYZ endpoint at each corresponding station. Missing
segments, mismatched stations, duplicate keys and unsupported fields fail
validation. The caller remains responsible for the source manifest.

The maximum transverse radius at the first station is 5 mm from A. At the
second station it is 11 mm from B. For a listed straight segment with
transverse endpoints p and q and `t = z / 8`, the triangle inequality gives

```text
‖(1 − t)p + tq‖ ≤ (1 − t)‖p‖ + t‖q‖ ≤ 5 + 0.75z,    0 ≤ z ≤ 8.
```

Revolving this linear radius bound gives a frustum of volume `536π` mm³.
The same construction can form a cone when one endpoint radius is zero.
An entirely axial sample set has no solid envelope and raises an input error.
The bound covers the complete listed segments between the stations. It gives
no guarantee about bent paths, extensions, unsampled fields or optical
performance.

**An envelope violation does not establish optical occlusion.** At a bore
radius of 7.75 mm, the largest sample radius from Z = 0 through Z = 4 is
7.5 mm. Beyond that shoulder every sample fits the 13 mm bore. The protective
frustum nevertheless reaches 8 mm at the shoulder and overlaps the barrel.
An external simulator can use the exported barrel for its own analysis.

## Independent geometry checks

The barrel's outer radius is 15 mm over local Z from −1 to 9 mm. Its bore
radius is b up to the shoulder at Z = 4 mm and 13 mm above the shoulder.
Its volume is `(1405 − 5b²)π` mm³. Both solids use the same tilted frame.
Applying it to the barrel alone would hide the 6.5 mm case's interference
behind an apparent gap of about 15.998 mm.

For the three listed positive gaps, let `Δ = b − 8`. The nearest point on
the frustum to the shoulder at `(r, z) = (b, 4)` is
`(8 + 0.36Δ, 4 + 0.48Δ)`. The true distance is `0.8Δ`. Comparing radii only
at the shoulder would incorrectly pass the 8.6 mm case. For the two listed
overlaps, integrating the circular annulus from `z = (b − 5) / 0.75` to 4
gives `4π(8 − b)²(8 + 2b) / 9` mm³.

## Return evidence

The adapter writes one JSON document to stdout. The exit codes are 0 for a
pass, 1 for a failed check, 2 for invalid input or a file error and 3 for
an unknown result or unavailable geometry backend.

The `example/beam-clearance/1` result retains the source, local samples,
scope and frame. `sample_set_id` covers the source revision, units, scope
and samples sorted by ID. Changing an interior sample can change this ID
even when `envelope.design_id` stays the same. `pose_id` covers the frame
and units. `envelope.stations` identifies which sample sets each radius.

The unmodified [mechanical report](protocol.md) in `report` includes the
barrel design and requirements IDs. `report.checks[0]` carries the raw gap,
intersection volume and nearest world points when available. The adapter
also returns the nearest pair in local coordinates, barrel first.

If requested, STEP export is available even for a failed clearance check.
The `step` record binds the file digest to the barrel design and pose.
`evidence_id` covers the complete result before the addition of that ID.
Keep the input and result with the exported file so the external program
can check the revisions and placement before using it.
