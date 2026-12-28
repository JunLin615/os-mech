# Requests and geometry

## Protocol

`os-mech-kit capabilities` lists operations, required arguments, defaults and catalog IDs.
`os-mech-kit catalog` returns input values, source URLs, independent revisions and a
`catalog_id`. Both commands work without initializing the native backend. Use
`os-mech-kit run FILE` or `os-mech-kit run -` for a single UTF-8 request. A BOM is allowed.
Each operation name is also a function in `os_mech_kit`. Calling `run(request)` in Python
adds the same `request_id` as the CLI.

Use `os-mech-kit guide` for the installed skill and `os-mech-kit guide processes`
for machining and drawing conventions. In a guide's `links` map, open a `guide`
with the same command, fetch an `example` by operation name and use a `source`
reference only in a checkout. Every operation has an input you can
retrieve with `os-mech-kit example OPERATION`. Pass `--out FILE` to save it to a new
file. The `machining_access` example deliberately fails on a clamp collision.
In Python, discovery does not initialize the native backend.

```python
from os_mech_kit import example, run

pair = example("thermal_gap")
assert run(pair)["status"] == "pass"
pair["args"]["start_c"] = 20
assert run(pair)["status"] == "unknown"  # outside the stated 304L interval
```

Each result includes the loaded `catalog_id`. Keep that digest with the original request
and kit version. The digest covers the catalog data, aliases, revisions and source URLs.
It can change when process rules change even if the hardware dimensions stay fixed.
Thread, hardware and material records also carry `origin`. A custom record keeps
`origin="caller"` even when its name and dimensions match a catalog item.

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

Python calls can also use NumPy integer and floating scalars. Dimensions must
convert exactly to a finite Python float. Counts such as `starts` and
`perimeters` require integers. Use lists or tuples for coordinates, or call
`.tolist()` on an array. The kit converts scalars before geometry calculations
and records plain numbers in its results. For example, a `numpy.uint8(12)`
screw length places the shank end at −12 mm. The corresponding request ID
matches the one obtained with the Python integer `12`. See `os-mech guide numbers`
for precision, replay and error handling.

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
sleeve = thread_solid(
    "M6",
    4,
    0.5,
    sex="internal",
    outer_mm=10,
    flanks={"root_width_mm": 0.25, "mouth_width_mm": 0.65},
)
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
data for a requested comparison gives `unknown`. An explicit `spacer_mm=0` requests a
register comparison even if neither side has a register. With two known registers,
omitting `spacer_mm` checks direct mounting with zero spacing.
See [camera.py](../examples/camera.py)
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
record works in this function, `fastener_joint` and `fastener_group`. Custom items have `name`, `source`,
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

Cap screws have a solid head by default. For a blind internal hex, supply
`socket_depth_mm` and optionally `socket_phase_deg` to `hardware`. Use
[`hex_driver` and `driver_access`](drivers.md) to check insertion into an installed
socket. The through-bolt and group checks retain their external tool envelopes.

```python
from os_mech_kit import hardware

custom = hardware(
    {
        "name": "fixture ring",
        "source": "example 1",
        "kind": "washer",
        "bore_mm": 3.4,
        "outer_mm": 8,
        "height_mm": 1,
    }
)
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
Inspect both `axis_status` and the end check's `footprint`. The probe measures the first
continuous material interval from the entry plane. Its `floor_mm` is an axial reading.
A good reading by itself cannot rule out an off-axis breakthrough.

- For `end="blind"` set `minimum_floor_mm` as needed. The original stock must contain the
  full cutter profile swept farther down the axis by at least the requested floor and
  the 10⁻⁶ mm contact guard. This includes a conical tip and any annular recess. The
  rule measures thickness along the axis. It does not determine the shortest 3D wall.
- For `end="through"` the entire entry profile must fit within the first continuous stock
  layer. A second test places a full-diameter cylinder through the finished part's
  projected bounds. It allows nominal contact with the bore wall and fails on residual
  material anywhere in the passage, including a boss or a second layer. The cylinder
  uses the pilot diameter for a tap.

The removal check compares measured volume with the analytic profile in the first layer.
If additional stock is removed on a through cut, it also checks the original stock/tool
intersection. The first-layer containment test assumes a planar, fully supported entry.
Cuts on an edge, on a slope or across existing openings can fail that requirement even
when a different machining setup would work. Preserve any unresolved probe or kernel
diagnostic with the candidate.

## Installed tapped joints

Use [`tapped_joint`](tapped.md) on an assembly with a smooth tapped-hole envelope.
The [example](../examples/tapped_joint.json) measures two clamped layers, a chamfered
tip, the full shank, the bore and the blind floor. Set independent requirements for
usable thread, bearing annuli, remaining wall and clearance. Optional tool access
and reference-shape checks retain their own results.

## Through-bolt audit

Both `fastener_joint` and `machining_access` return the selected `operation_id`. Supply
a unique name to reserve that name and its `.tool` counterpart. Otherwise the kit
allocates the first available pair using `bolt_hole` or `plunge` followed by `.2`,
`.3` and so on. An explicit duplicate is an input error. For successive cuts, pass
the previous joint's `assembly.parts.plate` or the previous plunge's `design` as stock.
The new joint checks only its own hardware and the supplied obstacles. Choose
[`fastener_group`](#multiple-bolts-on-one-plate) to retain all installed hardware.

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

## Multiple bolts on one plate

Use `fastener_group(stock, joints, obstacles=None)` to drill a single blank in array
order. Supply a nonempty `joints` array. Each row needs an `id` and `thickness_mm`.
All other options match `fastener_joint` except for the shared `stock` and
world-space `obstacles`. Run `os-mech-kit capabilities` and look under
`operations.fastener_group.joint_fields` for the complete row defaults.
Use a separate entry frame per joint. Different axes, thicknesses, hardware records,
protrusion limits and driver or socket options can coexist on the same stock.

Use the installed [fixture](../examples/group.json) to vary the spacing
without changing its tools or guard.

```python
from os_mech_kit import example, run

request = example("fastener_group")
for spacing, expected in [(20, "pass"), (13, "fail"), (10, "fail")]:
    left, right = request["args"]["joints"]
    left["frame"]["origin"][0] = -spacing / 2
    right["frame"]["origin"][0] = spacing / 2
    group = run(request)
    assert group["status"] == expected
    checks = group["audit"]["checks"]
    static = next(c for c in checks if c["kind"] == "static_pairs")
    socket = next(c for c in checks if c.get("id") == "left.nut_socket")
    print(spacing, static["status"], socket["status"])
```

| Spacing | Static evidence | Left Ø16 socket |
| --- | --- | --- |
| 20 mm | All pairs pass | Clears both nuts and the guard |
| 13 mm | All pairs pass | Intersects the right nut by about 4.765 mm³ |
| 10 mm | The Ø12 washers overlap by about 14.405 mm³ | Also blocked |

Inspect the top-level `status` and retain the whole request for replay. Local checks
can pass for every bolt while the group fails.

- Each entry in `joints` includes its `local_status`, cut and fit `checks`, hardware
  records, cutter and `operation_id`. The per-row `stock_id` and `design_id` chain
  successive cuts from the original stock to `assembly.parts.plate`. The kit reserves
  explicitly requested cut and cutter IDs before allocating automatic names.
- The `hole_pairs` entry in `checks` compares the oriented finite cutter solids.
  Positive overlap fails. Unresolved contact gives `unknown`. A one-row group has
  no pairs and reports `not_run`. A small positive web still needs its own minimum
  thickness and strength criteria.
- Replay the installed geometry with `os_mech.audit(group["assembly"], group["policy"])`.
  Every head and washer bearing annulus is checked on the finished plate. A later
  bore can remove supporting stock under an earlier washer even when the bores
  remain separate. Look for missing volume in the `keep_material` checks.
  Find cross-joint collisions in `static_pairs.witnesses` and blocked approaches in
  each `tool_access` check's `pairs`. Nominal contacts are allowed only within each
  stack and at its intended plate interfaces. Touching neighbors can yield `unknown`.

Joint IDs must be distinct ignoring case. The assembly names its plate `plate` and
uses names such as `left.screw`, `left.washer` and `left.nut`. Keep obstacle names
distinct from these names and each other, including differences only in case.
An omitted nut socket is listed in `unchecked`. The kit checks one modeled tool at
a time with all components already installed. An installation sequence, simultaneous
access for two tools, tolerances, preload and strength require separate analysis.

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
  The input dimensions establish the initial clearance independently of the temperature
  range. An initial violation fails the check even if the predicted final gap is unknown.
  The comparison uses exact fractions of the validated numbers' round-trip decimal
  values. A Ø100.002 bore around a Ø100 shaft meets a 0.001 mm initial radial minimum
  exactly. Even small negative gaps fail a zero minimum.
  This assumes concentric free expansion under uniform temperature. For a 25.4 mm
  6061 bore and 304L shaft, 30 to 50 °C adds about 0.0018034 mm radial clearance.

See [process screening and annotations](processes.md) for the other operations.
