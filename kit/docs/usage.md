# Requests and geometry

## Protocol

`os-mech-kit capabilities` lists operations, required arguments, defaults and catalog IDs.
`os-mech-kit catalog` returns input values, source URLs, independent revisions and a
`catalog_id`. Both commands work without initializing the native backend. Use
`os-mech-kit run FILE` or `os-mech-kit run -` for a single UTF-8 request. A BOM is allowed.
Each operation name is also a function in `os_mech_kit`. Calling `run(request)` in Python
adds the same `request_id` as the CLI.

```json
{"schema":"os-mech-kit/request/1","units":"mm","op":"hole_tool",
 "args":{"kind":"tap","designation":"M6","depth_mm":9,"thread_depth_mm":6,"point_angle_deg":118}}
```

One JSON object goes to stdout. A successful query or a passing check exits 0.
A failed check exits 1, invalid input or a file error exits 2, and an unknown result or
a kernel failure exits 3. Data-only results can omit `status`. Check children for mixed
outcomes. Failure takes precedence over unknown. Python raises the engine's `ModelError`
or `KernelError` for invalid requests and failed builds. Use `os_mech.loads` to reject
duplicate JSON keys and nonfinite numbers. Requests accept only the stated fields.
Numerical inputs must be finite and exclude booleans.

All model distances are mm. Fields ending in `_in` or `tpi` describe a source thread,
`_deg` denotes degrees and `_c` denotes °C. A `frame` gives local axes in the containing
coordinates with `origin`, `x` and `z`. Python can use `os_mech.Frame` for direct calls.
JSON requests use literal triples. Default placement is the identity frame.

## Threads and optical interfaces

```python
from os_mech_kit import thread, thread_pair, thread_solid

sm1 = thread("SM1", turns=8)
fine = thread_pair("M6", "M6x0.75")
assert fine["checks"][0]["differences"] == ["pitch_mm"]
lens = thread_pair("C", "CS", spacer_mm=5)
assert lens["status"] == "pass"
sleeve = thread_solid("M6", 4, 0.5, sex="internal", outer_mm=10,
                      flanks={"root_width_mm": 0.25, "mouth_width_mm": 0.65})
```

`thread` takes `designation` plus optional `sex` (`external` or `internal`), `hand`
(`right` or `left`), integer `starts` and nonnegative `turns`. The defaults describe a
single-start, right-handed external thread over one turn. Use catalog strings or a
custom object carrying `name` and `source` with either `major_mm` and `pitch_mm` or
`major_in` and `tpi`. Optional `pilot_mm` and `register_mm` require explicit data.
Aliases such as `M6` select one catalog record. Preserve the resolved designation.

`thread_pair(left, right)` defaults to external on the left and internal on the right.
Either side can also wrap a designation with options, for example
`{"designation":"M6","hand":"left","starts":2}`. The comparison uses nominal diameter,
pitch, opposite sexes, matching hand and starts. Diameter and pitch use a relative
10⁻¹² rounding allowance. A camera lens goes on the left. Its register minus the camera
register is the nominal spacer. The register residual must be below 10⁻¹⁰ mm in magnitude.
With neither register nor a spacer request, that check is `not_run`. Missing register
data for a requested comparison gives `unknown`. See [camera.py](../examples/camera.py)
for the separate solid clearance test. A thread class or optical performance requires
independent evidence.

`thread_solid` cuts one helical groove into a shaft or sleeve on local +Z. Supply length,
radial depth, and for an internal thread the outside diameter. The default demonstration
groove is square with half-pitch width. For a wider mouth than root, `flanks` specifies
the two axial widths in the physical blank. Straight flanks extend into free space to
form the cutter. The cutter must span less than one pitch and at most 128 turns.

The model leaves 0.2 pitch of uncut material at each end. It demonstrates screw motion
and the selected section. Closed ends, arbitrary flank widths and missing fit allowances
preclude using it as a mating pair or as a standard thread definition. Compare the
measured removal to the integral of radius times local groove width over radial depth,
multiplied by 2π and the number of turns. A discrepancy above 2 × 10⁻⁶ relative raises
a kernel error. The nominal designation alone never supplies a thread form.

## Custom hardware

`hardware(item)` returns `design` plus source and representation. A catalog ID or a custom
record works in this function and in `fastener_joint`. Custom items have `name`, `source`,
`kind` and all fields for that kind.

| Kind | Additional fields |
| --- | --- |
| `cap_screw` | `designation`, `length_mm`, `head_mm`, `head_height_mm`, `socket_af_mm` |
| `flat_screw` | `designation`, `length_mm`, `head_mm`, `angle_deg` |
| `nut` | `designation`, `af_mm`, `height_mm` |
| `washer` or `bearing` | `bore_mm`, `outer_mm`, `height_mm` |
| `spring` | `outer_mm`, `wire_mm`, `free_mm`, `solid_mm`, `rate_n_mm`, `turns` |

`af` means across flats. Head, outer, bore and wire sizes are diameters. Cap screws
extend from the under-head plane toward −Z. Flat screws extend from the head top toward
−Z with length including the ideal countersunk head. Other components start at Z=0
and extend along +Z. Rotational placement follows the frame. See
[model simplifications](sources.md#hardware-dimensions) before checking tight fits.

```python
from os_mech_kit import hardware

custom = hardware({"name": "fixture ring", "source": "example 1", "kind": "washer",
                   "bore_mm": 3.4, "outer_mm": 8, "height_mm": 1})
spring = hardware("LCM095G-03-S", installed_mm=17, detail="wire")
```

Springs default to an annular envelope at free length. Compression is free length minus
installed length. The force estimate multiplies compression by rate. Reject lengths
outside the solid-to-free interval. A value inside that interval says nothing about
allowable travel or fatigue. Optional `wire` solves a uniform pitch for the specified
axial extent including the normal end disks. It can reject compressed states where
that ideal wire would intersect itself. Use `os_mech.build(record["design"])` to build
an envelope or wire before exporting or running a check.

## Hole tools and measured cuts

`hole_tool(kind, depth_mm, ...)` emits a standalone tool. Put the origin on the entry
plane. Positive depth runs along −Z. `depth_mm` measures to the end of the cylindrical
pilot or passage. Optional `point_angle_deg` adds a tip of height
radius / tan(half the included angle). Omit it for a flat end.

| Kind | Inputs |
| --- | --- |
| `drill` | `diameter_mm` |
| `tap` | `designation`, `thread_depth_mm` and a pilot `diameter_mm` when absent from the catalog |
| `clearance` | `designation` and passage `diameter_mm` |
| `counterbore` | Clearance inputs plus `mouth_mm` and `recess_mm` |
| `countersink` | Clearance inputs plus `mouth_mm` and included `angle_deg` |

A catalog M6 × 1 passage defaults to 6.6 mm. Its counterbore defaults to Ø11 × 6.5.
Provide your own passage and seat dimensions for custom designations.
The `defaults` map records the [source](sources.md) for each implicit dimension.
Tapping removes only the pilot. The thread depth records intent, subject to the available
cylindrical stock. Choose lead allowance, bottom clearance and actual tooling separately.

`cut_hole(design, id, hole, end="through")` accepts the hole tool arguments in `hole`,
appends the cutter `id + ".tool"` and the cut `id` to a copy, and builds both revisions.
For `end="blind"` set `minimum_floor_mm` as needed. An on-axis probe measures local stock
from the entry plane. A blind tip must leave positive stock beyond the 10⁻⁶ mm contact guard.
A through cutter must open the full passage. The volume comparison clips through overtravel
to the measured thickness. A mismatch with a flat, fully surrounded opening can reveal
edge breakout or an overlapping previous cut. Planar stock, one interval, finite precision
and full tool engagement are assumptions. Preserve the report even when keeping a failed
candidate for another edit.

## Through-bolt audit

The [joint request](../examples/joint.json) drills the supplied blank, places a `screw`,
`washer` and `nut`, and returns `assembly` and `policy`. Replay the geometric checks with
`os_mech.audit(result["assembly"], result["policy"])`. The outer report also checks nominal
callouts, radial shank clearance in both plate and washer, protrusion and seat width. The
audit allows zero gap at intended contacts but retains positive interference. Thin
protected annuli under the head and above the washer test stock support out to each
nominal bearing edge. Include named world-space `obstacles` when planning access.

The upper tool models the free rotating bit above the head plus its holder. The default
`driver` fixture uses a 15 mm reach and travel, Ø18 × 20 holder, and a 0.1 mm standoff.
Supply `reach_mm`, `travel_mm`, `holder_mm`, `holder_height_mm`, `standoff_mm` and
`minimum_mm` to change these assumptions. The bit radius comes from the hex drive's
circumscribed circle. Optional `nut_socket` takes `outer_mm`, `height_mm`, `cavity_depth_mm`
and `travel_mm`. It defaults to a 0.2 mm radial gap to the nut corners and 0.2 mm
standoff to the washer. Adjust `radial_gap_mm`, `standoff_mm` or `minimum_mm` as needed.
A short cavity can hit the screw end even with sufficient radial clearance. The lower
socket travels from −Z. Both paths start at the requested offsets and stop at the
modeled poses. Check access from outside the machine, torque transfer, sequence and load
capacity separately.

## Materials

`material(material_id)` looks up [example stock](sources.md#density-and-linear-expansion)
or validates an object with `name`, `revision`, `source`, `stock`, `density_kg_m3`,
`cte_um_m_k` and `interval_c`. The interval is a lower and upper temperature or `null`.
The result includes a content-based material ID. Keep it with the geometry ID.

- `mass(design, material_id)` multiplies solid mm³ by density in kg/m³ and 10⁻⁶ to
  yield grams. Only use homogeneous solids. Passing a hardware packet is rejected.
  Extracting its bare design discards the envelope warning.
- `expansion(material_id, length_mm, start_c, end_c)` uses a constant mean linear
  expansion coefficient. Temperatures outside the source interval or an absent
  interval give `unknown` with an explicitly provisional calculation.
- `thermal_gap(bore_mm, shaft_mm, bore_material, shaft_material, start_c, end_c)`
  compares radial gap at each endpoint with `minimum_radial_mm`, default zero.
  This assumes concentric free expansion under uniform temperature. For a 25.4 mm
  6061 bore and 304L shaft, 30 to 50 °C adds about 0.0018034 mm radial clearance.

See [process screening and annotations](processes.md) for the other operations.
