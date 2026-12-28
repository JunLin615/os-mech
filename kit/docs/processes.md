# Process screening and drawing annotations

## Test one setup

`process_check(design, process, limits, frame=None)` measures one finished solid. In
the chosen machine frame, +Z points toward the spindle or up from the build plate.
All `limits` are chosen by the caller. The report records the original `design_id`,
`setup_design_id`, policy and `policy_id`. Keep the same limits and placement when
comparing candidate designs. Treat a revised fixture as a new setup.

| Process | Fixture limits | Scope |
| --- | --- | --- |
| `cnc` | `{"travel_mm":[80,60,30],"minimum_edge_mm":0.2}` | Oriented XYZ extents and closed internal cavities. Edge and sampled wall limits are optional. |
| `milling` | `{"cutter_mm":6,"flute_mm":12,"probe_xy_mm":[0,0],"section_z_mm":-2}` | Full cutter reach to the probed floor and corner radii of closed inner contours at one section |
| `turning` | `{"stock_diameter_mm":36,"stock_length_mm":24}` | Coaxial round stock, flat shoulders and cylindrical surfaces |
| `fdm` | `{"extrusion_mm":0.45,"perimeters":2,"overhang_deg":45}` | Sampled wall thickness, downward planar faces and optional mating clearance |

CNC is a control method. Check the actual operation as well. The
[Protolabs machining guide](https://www.protolabs.com/en-gb/resources/guides-and-trend-reports/cnc-machining-designing-for-speed/)
describes how milling and turning differ. The `cnc` preset forbids closed internal shells
and checks workpiece spans against axis travel. Use `minimum_wall_mm` to request sampled wall
tests and `minimum_edge_mm` for small topological edges. Axis travel alone omits tool
offsets, the stock blank and clamping.

For [end milling](https://www.protolabs.com/resources/design-tips/mastering-complex-features-on-machined-parts/),
a 6 mm end mill in an R3.5 corner has 0.5 mm radial margin. The test measures the minimum
arc radius on each closed inner contour. Ordered curve samples orient the exact circular
tangent. A discontinuity, including a direction reversal at a cusp, counts as zero radius.
Unsupported curves, missing orientation or absent blind floors can give `unknown`.

Pick a section strictly between floor and top. At the requested XY point the kit measures
access with a full-diameter cutter cylinder, first to the section and then to the probed
floor. Both checks allow nominal contact with machined faces. Positive overlap fails.
For example, an 8 mm cutter clears an 11 mm counterbore but cannot reach the bottom of
its 6.6 mm passage. The [regression tests](../tests/test_screen_regressions.py) check this
case at two section heights and exercise a reversing tangent.

The probe covers a single XY location. Obstructions at other locations, external contours,
relief paths, bridges and freeform surfaces need separate analysis. The
[pocket tests](../tests/test_process.py) compare R3.5, R2 and sharp corners against one policy.

For turning, the bar starts at the part's lowest axial coordinate. The containment audit
measures material outside that cylinder. A 32 mm OD sleeve in 36 mm stock leaves 2 mm
radial allowance. A transverse bore fails this two-axis setup.
[Live tooling](https://www.protolabs.com/services/cnc-machining/cnc-turning/design-guidelines/)
can extend the available operations. Other surface types such as tapers may be turnable
but remain unclassified by this simple screen. Chuck engagement and tool reach need
independent checks.

For FDM the target wall is extrusion width multiplied by perimeter count. The example
uses two 0.45 mm lines. Sampling can miss a narrow local wall. The slope angle measures
from a vertical wall toward a downward horizontal surface. The lowest horizontal bed
face is excluded. A steeper unsupported face fails the chosen policy. Curved overhangs
can give `unknown`. Check bridges separately. Supply both `mate` as another design in
machine coordinates and `minimum_gap_mm` to test actual solid clearance. The example
uses 0.3 mm for one side. Review [Prusa's printing guide](https://help.prusa3d.com/article/modeling-with-3d-printing-in-mind_164135)
and validate your orientation, material, printer and slicer settings with a coupon.

## Plunge and holder access

Use `machining_access` on uncut stock to test a flat-ended, axial plunge. The frame
origin lies on the entry plane and the tool tip finishes at local `-depth_mm`.
`travel_mm` must exceed `depth_mm`. Both `cutter_mm` and `holder_mm` are diameters.

```python
from os_mech_kit import machining_access

plate = {
    "schema": "os-mech/design/1",
    "units": "mm",
    "result": "blank",
    "features": [{"id": "blank", "op": "box", "size": [48, 34, 12], "origin": [-24, -17, -12]}],
}
result = machining_access(
    plate, cutter_mm=6, depth_mm=8, flute_mm=12, holder_mm=20, holder_height_mm=12, travel_mm=24
)
assert result["status"] == "pass"
```

An axial cylinder swept along its own axis has the same radius and a length increased
by the full travel. The shapes `flute_sweep` and `holder_sweep` cover every intermediate
pose for this model. Against the stock, the free part of the cutter may touch the entry
plane. Any measured overlap above the entry plane fails. The holder must clear the
uncut stock. Contact with unresolved clearance gives `unknown`. Supply `fixtures` as a
mapping from names to independent world-space designs. Both swept volumes are compared
with each fixture at `minimum_mm` clearance.

The [blocked example](../examples/blocked.json) has a 12 mm holder extending from Z=4 to
16 at the cutting pose and from 28 to 40 at the start. Its Ø20 sweep hits the side
clamp at Z=18 to 23. Inspect `checks` for `holder:side_clamp`. The Ø6 flute remains clear.
The result includes the candidate cut even when access fails. An optional
`allowed_removal` solid must contain the complete requested cutting cylinder, including
any programmed through overtravel. Use `end="blind"` with optional `minimum_floor_mm` or
`end="through"`. Both use the [full hole checks](usage.md#hole-tools-and-measured-cuts).
To drill more holes, feed the returned `design` to the next call and optionally choose
an `operation_id`. A sealed cavity in uncut stock may open during the cut. The external
approach test considers interference with the stock, leaving a separate cavity policy
to `process_check`. This setup excludes lateral motion, fixture loads, holder taper,
runout and machine control.

## Drawing data

`annotate(design, annotations, source=..., revision=...)` returns drawing records in
part coordinates. Capture full `os-mech/reference/1` records with `os_mech.catalog(part)`.
Retain each original record and its supporting design when editing a part.
[The four-hole example](../examples/plate.py) binds one datum plane, a hole diameter
and a machining note. Each item has a unique `id`, a `kind` and a `target` reference.

- `datum` requires a unique `label` and a plane, cylinder, axis or hole.
- `dimension` requires `measurement`. Use `diameter` or `radius` on a hole, circle or
  cylinder. `length` measures a line, arc, axis, cylindrical span or hole stage.
  `plane_distance` and `axis_distance` require a parallel `other` reference.
  `normal_angle` reports degrees between outward plane normals.
- `machining` requires `operation` and `note`, with optional positive `roughness_ra_um`.
  Operations are `drill`, `tap`, `ream`, `bore`, `counterbore`, `countersink`, `mill`,
  `turn`, `finish` and `print`. The annotation records intent. It cannot inspect finish.

Dimensions and machining notes may declare a `datums` list of labels. To apply
tolerances to a dimension, supply both `nominal` and signed `deviations`. For example,
6.6 with `[-0.05,0.1]` means inclusive bounds of 6.55 and 6.70 mm. The test allows
one floating-point spacing at each bound. The independent `tolerance_mm` argument
(default 10⁻⁵) controls reference search only.

After an edit, replay the original annotations against the new design. A larger bore
can retain its identity but exceed the diameter limit, yielding `fail`. Deleted,
ambiguous or split geometry leaves the measurement unresolved. Missing datum bindings
also propagate `unknown` to dependent rows unless a violation is already known. Inspect
each binding's candidates without relying on face order. The `drawing_id` covers source,
revision and authored records. It stays fixed across a candidate edit while `design_id`
identifies the measured part. The report contains structured annotations for downstream
use and makes no GD&T or as-built inspection claim.
