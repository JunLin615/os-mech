# OS Mech protocol

This is the executable scope of the [design proposal](plan.zh-CN.md). All inputs describe
local geometry. This interface has no network, model, editor or display state.

## Calling the engine

```text
os-mech capabilities
os-mech run DESIGN [--requirements REQUIREMENTS] [--set NAME=NUMBER]... [--step NEW_FILE]
```

`python -m os_mech` has the same interface. Run `capabilities` for the installed schema
names, operations and their fields, units, versions and checks. It reads package metadata
without probing the native library. Use a real build to check the installation.

For `run`, supply UTF-8 files or use `-` to read one document from stdin. CLI files may
have a UTF-8 BOM. Each override is a JSON number for a declared parameter in the candidate.
Spell out option names. Supply each parameter name, requirements file and export path
at most once. Requests cannot override parameters in the requirements.
A single JSON document goes to stdout. Help prints usage text.

```sh
os-mech run examples/plate.json --set bore=11 --requirements examples/shaft.json
```

Use `os_mech.loads(text)` in Python to read JSON with duplicate-key and non-finite
number checks. `os_mech.build(design, overrides={"bore": 11})` returns a `Part`.
Use `part.volume_mm3`, `part.report(requirements)` and `part.step_bytes()` independently.
`part.report()` omits acceptance checks. Invalid documents raise `ModelError` with
`code` and `path`. Build and export failures raise `KernelError` with `code` and an
optional `feature`. A failed clearance requirement is an ordinary report.

## Design

The following shape uses an arbitrary polygon and an off-axis hole. All coordinates
are absolute in one right-handed Cartesian frame. Numbers are finite and expressed
in millimetres. Booleans are not numbers.

```json
{
  "schema": "os-mech/design/1",
  "units": "mm",
  "parameters": {"thickness": 4},
  "features": [
    {
      "id": "web", "op": "extrude",
      "profile": [[0, 0], [25, 0], [25, 8], [11, 18], [0, 18]],
      "z": 0, "height": "$thickness"
    },
    {"id": "drill", "op": "cylinder", "origin": [6, 9, -1], "radius": 2, "height": 12},
    {"id": "bracket", "op": "cut", "left": "web", "right": "drill"}
  ],
  "result": "bracket"
}
```

All shown top-level fields except `parameters` are required. Every object has a closed
set of fields. A nonempty `features` sequence executes in order. Each feature needs a
unique `id`, an `op` and exactly the fields below. The `result` names the feature
to return. Every feature, including each tool, must produce one valid solid with a
finite positive volume. Empty or disconnected results cannot serve as a feature.

| Operation | Fields | Geometry |
| --- | --- | --- |
| `box` | `origin`, `size` | Minimum XYZ corner and three positive side lengths along the world axes |
| `cylinder` | `origin`, `radius`, `height` | Lower centre XYZ, positive radius and positive height along +Z |
| `extrude` | `profile`, `z`, `height` | Polygon of XY pairs at the given Z, swept along +Z by a positive height |
| `revolve` | `profile` | Full revolution of a polygon of [radius, Z] pairs about world Z. Radii must be nonnegative |
| `cut` | `left`, `right` | Subtract right from left |
| `fuse` | `left`, `right` | Union |
| `common` | `left`, `right` | Volumetric intersection |

Use a simple profile of at least three distinct points with nonzero area. The closing
edge is implicit. Each Boolean operand must name a preceding feature. Feature IDs
identify construction results within a design. Face and edge references across edits
are outside this version.

Names are case-sensitive printable strings containing at least one non-space character.
Parameter names exclude `=`. Parameters map to numeric literals. A numeric field in
a feature can use an exact reference such as `"$thickness"`. Generate arithmetic,
branches, arrays or searches in the caller. There is no expression evaluator. Python
callers may pass plain lists or tuples for arrays. Resolving a design does not modify it.

## Requirements and evidence

Use the separate [shaft requirements](../examples/shaft.json) as a complete example.
A requirements object contains `schema` equal to `os-mech/requirements/1`, `units` equal
to `mm` and a nonempty `checks` array. Each entry has a unique `id`, `kind` equal to
`clearance`, `against` containing a complete design in the same coordinate frame, and
a nonnegative literal `minimum_mm`. Its parameters are local to that reference design.

A successful build returns a report with schema `os-mech/report/1`. The report includes
the selected `result`, effective `parameters`, `volume_mm3`, package `versions`,
`design_id`, `requirements_id`, the ordered `checks` and an aggregate `status`.
The two IDs are `sha256:` followed by the lowercase hex digest of each resolved document.
Resolution supplies `{}` for absent parameters, including in reference designs. Python
serializes the result with sorted keys, compact separators, ASCII escapes and float dimensions.
Save the original source and overrides as well. Equal geometry may have different IDs.
Implementations can add report fields. Readers should use field names.

Each measurement uses the two final solids. Overlap has priority over surface distance,
including when one solid fully contains another. For a resolved overlap, report positive
`interference_mm3`, zero `gap_mm` and null `nearest_mm`. Otherwise report zero overlap
and one closest pair of XYZ points, candidate first. Equally close pairs may vary.
The checks evaluate nominal geometry using OCCT's numerical tolerances.

| Condition, in priority order | Check status | Reason or detail |
| --- | --- | --- |
| Cannot build the reference or establish the measurement | `unknown` | `error` with code, message and optional feature |
| Positive intersection volume | `fail` | `interference` |
| Both measured gap and requested minimum at most 10⁻⁶ mm | `unknown` | `unresolved_contact` |
| Gap shortfall greater than `min(10⁻⁹ mm, minimum_mm × 10⁻¹²)` | `fail` | `insufficient_gap` |
| Other resolved measurements | `pass` | `clear` |

The near-contact guard prevents a nominal touch or tiny unresolvable overlap from earning
a zero-clearance pass. It is a conservative reporting choice. It does not bound all
kernel errors. The much smaller comparison allowance handles round-off at a positive
threshold. Neither quantity represents a manufacturing tolerance. Do not rely on this
check alone for press fits, extreme scales, degenerate geometry or safety decisions.

| Overall status | Exit | Interpretation |
| --- | ---: | --- |
| `pass` | 0 | All supplied checks passed |
| `not_run` | 0 | Build succeeded without requirements, `checks` is empty and `requirements_id` is null |
| `fail` | 1 | At least one check failed. Other checks may still be unknown |
| `error` | 2 | Input, CLI usage or file error |
| `unknown` | 3 | No confirmed failure and at least one unresolved check, or a build, backend or export error |

Inspect each check. A top-level operation error instead supplies `status` and
`error` with a code, message and available path or feature. An invalid requirements
document cannot silently turn into an unchecked success.

`--step` exports the built solid even when a check fails or is unresolved. This permits
inspection of rejected candidates. The parent directory must exist. The CLI refuses
to replace a file. When successful it adds `step` with the requested path to the report.
An export does not imply acceptance. [STEP](https://occt3d.com/dev/doc/overview/html/occt_user_guides__step.html)
carries geometry. Keep the design for future parameter edits.

## Use with an optimizer

Keep a trusted copy of the requirements and candidate source. Vary only the permitted
parameters, record both IDs and inspect the status before scoring or selecting a part.
A different shape placed far away may pass a clearance check. This version does not
enforce preserved mounting interfaces, swept paths, assembly sequence, optical performance,
strength, tolerance stacks or manufacturability. Run only trusted inputs locally. A host
processing arbitrary requests must isolate the native kernel and manage resources.
