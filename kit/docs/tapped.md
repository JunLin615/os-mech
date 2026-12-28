# Installed tapped joints

Use `tapped_joint` on an existing assembly with smooth screw and tapped-hole
envelopes. A custom head, socket or tip chamfer can remain part of the installed
solid. For a through-bolt with a separate nut, use
[`fastener_joint` or `fastener_group`](usage.md#through-bolt-audit).

## Run the installed example

```sh
os-mech-kit guide tapped
os-mech-kit example tapped_joint --out stack.json
os-mech-kit run stack.json
```

The [example](../examples/tapped_joint.json) clamps a 1 mm washer and a 3 mm
cover to a tapped boss. The head sits at station 0. The nominal M4 thread
starts at 4. The full-diameter shank ends at 11.8, the chamfered tip reaches 12,
and the blind floor sits at 13. This gives 7.8 mm of nominal engagement and
1 mm of bottom clearance. Set `minimum_engagement_mm` to 8 to reproduce a
failure even though the physical tip enters the bore by 8 mm.

```python
from math import isclose
from os_mech_kit import example, tapped_joint

args = example("tapped_joint")["args"]
result = tapped_joint(**args)
assert result["stack_status"] == "pass"
assert isclose(result["engagement"]["effective_mm"], 7.8)
assert result["bottom"]["clearance_mm"] == 1
args["minimum_engagement_mm"] = 8
assert tapped_joint(**args)["status"] == "fail"
```

## Name the bearing chain

Supply an `assembly` document or a built `os_mech.Assembly` in Python. Identify
the installed `screw`, ordered `layers` and tapped `receiver` by distinct occurrence IDs.
Use an empty layer list for a direct seat. Optional `positions` sets the joint pose.
Optional `frame` locates the under-head plane in the screw's own coordinates.
It defaults to the occurrence origin and axes. +Z points toward the head. Positive
stations measure depth along −Z. A rotated or moving parent carries the frame.

Supply one `seat_radii_mm` value per adjacent pair in this order. For a washer
and cover the three radii address the head against the washer, washer against
the cover and cover against the receiver. The bearing radius can change between
interfaces. Both faces of each intermediate layer must be planar at consistent
entry and exit stations across its two bearing rings. For each layer, the
reported entry and exit spreads include both rings at all four azimuths.
Inconsistent or incomplete samples leave the layer thickness null. The tapped
face may stand above the final shoulder. The measured bore entry controls engagement.

Each pair must contact at this pose. Four directed lines on each bearing radius
measure signed local gaps. Check `seats[].samples`, `layers` and the raw
`intervals` report for entry, exit, per-instance issues and segment identities.
Stations use distances along the measurement line relative to the installed
under-head plane. A fixture moving every part together leaves the relative
stations unchanged. Station comparisons use the local measurement span.
Moving the assembly farther from the world origin cannot increase the
accepted station error. If the probe coordinates lose too much precision,
the bearing remains unresolved. Two separate placements can report the same rounded
world origin yet leave a small seat gap. A seat can remain unknown even when
the thread engagement and bottom clearance both pass.

The lines are finite samples. Separate solid containment checks require annular
stock on **both** sides of each seat. `seat_width_mm` is the full radial width,
default 0.1. Witness depth on either side is the smaller of 0.1 mm and a
quarter of each participating layer's observed thickness. Inspect
`material.parts[].checks` for missing volumes. The annuli cover only the
selected bands. A seat radius exactly on another edge can make a probe
unresolved. Review the actual geometry before choosing another radius.

## Define usable thread and end conditions

- Supply `external` and `internal` as [thread callouts](usage.md#threads-and-optical-interfaces).
  Diameter, pitch, hand and starts must agree with the screw external and the
  receiver internal. The physical shank needs one continuous, coaxial
  major-diameter cylinder. `shank.tip_mm` comes from the centerline, with a
  containment check for projections beyond the measured tip. A cylindrical
  envelope covers the full shaft down to the tip, including its chamfer. The
  clearance gauge checks this complete envelope against every other installed
  instance, including obstructions beyond a through exit.
- The first coaxial inner cylinder facing the head defines the smooth bore.
  `maximum_radial_gap_mm` bounds the positive excess over nominal thread radius.
  A [tap pilot](usage.md#hole-tools-and-measured-cuts) is smaller than the major
  diameter. Model a finished clearance envelope explicitly. The declared
  `wall_mm` annulus must retain material along the continuous bore. Both
  `wall_mm` and `seat_width_mm` must exceed the 0.000001 mm contact guard.
- `thread_start_mm` offsets the usable internal thread from the measured bore
  entry, default 0. `thread_depth_mm` gives the usable length after that offset.
  Optional `external_length_mm` counts back from the end of the full-diameter
  cylinder. By default its entire length is eligible. Both declared windows
  must fit the continuous physical lands. Their intersection must meet
  `minimum_engagement_mm`. A void cannot bridge two thread segments.
- For `end="blind"` the flat floor must leave a positive gap at least
  `minimum_bottom_clearance_mm`, default 0. A negative `bottom.clearance_mm`
  records overshoot. A floor disk must retain up to 0.1 mm of material, limited
  to a quarter of the observed floor thickness. For `end="through"` the
  receiver must clear the gauged passage through its complete projected bounds.
  Omit the bottom minimum. Clearance is null and `bottom.projection_mm` gives
  signed extension beyond the bore, positive when protruding. The passage
  and floor gauges are inset from the wall by `bottom.passage_inset_mm`,
  at most 0.001 mm, to avoid tangency. The blind passage stops this far
  short of the measured floor.

For an axis-aligned measurement, the check converts inspected bounds, frame
origins and limits to exact fractions of their round-trip decimal values
before subtracting them. For example, with a local head plane at 100 mm,
a flat floor at 87.8 mm gives a depth of 12.2 mm. A 12 mm screw meets a
0.2 mm clearance requirement exactly. The next larger representable minimum
fails. The axial probe independently checks the tip and floor against the
installed geometry.

Window intersections retain that precision until the comparison is complete.
Read `effective_mm` and `margin_mm` directly. The displayed endpoints can round
to the same values for different margins. A minimum larger than either
declared usable length always fails.

A common rigid pose cancels before measuring the local lands. Other placements
must preserve the axial coordinate at each step to give a direct measurement.
Two oblique placements can yield an axis-aligned direction while their relative
translation still requires a projection. Large fixture offsets can cancel in
the reported world pose and still affect its precision. For such projections
the uncertainty includes both placement chains, joint travel and the distance
to each rotation pivot. Unrelated fixtures do not contribute. Check
`projection_error_mm` on `bottom` and `engagement`. A limit within the
projection uncertainty or a positive overlap below station resolution stays
unknown.

## Tool path and reference shape

These two independent criteria are optional. Each omitted check reports
`not_run`. Both contribute to overall `status` when requested. Read
`stack_status` for the installed joint alone.

- `driver` takes a native `design` at its final pose in the under-head frame
  and positive `travel_mm`. The sweep starts that far above the final pose
  along +Z and includes all installed parts. Optional `minimum_mm`, `segments`
  and `refine` default to 0, 1 and 10. Inspect `driver.pairs` and replay
  `driver.request` with `os_mech.check_tool` at the same positions. The path
  measures access. Use [driver_access](drivers.md) for canonical hex
  engagement and profile checks.
- `reference` accepts an [installed cap screw specification](usage.md#custom-hardware)
  as `item` with optional `socket_depth_mm` and `socket_phase_deg`. It compares
  the reference and actual solids in both containment directions, plus the
  nominal callout. A socket reference additionally needs the six-flat check
  in the screw's own under-head frame. A transformed local measurement frame
  leaves that check unknown. A real chamfer can fail the reference comparison
  while the joint and driver path both pass.

Keep the request, `criteria_id`, `assembly_id`, `pose_id` and per-check evidence.
Failure has priority over unknown. This check covers the specified smooth
envelopes at one pose. Finished thread length, flank fit, preload, strength,
torque, tolerances and assembly order need independent evidence.
