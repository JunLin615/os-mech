# OS Mech protocol

This is the executable scope of the [design proposal](plan.zh-CN.md). All inputs describe
local geometry. This interface has no network, model, editor or display state.

## Calling the engine

```text
os-mech capabilities
os-mech kit capabilities
os-mech kit guide skill
os-mech kit example OPERATION [--out NEW_FILE]
os-mech kit run FILE_OR_STDIN
os-mech describe FEATURE_OR_TASK
os-mech example FEATURE_OR_TASK_OR_JSON [--out NEW_FILE]
os-mech guide TOPIC
os-mech task REQUEST [--in-process] [--timeout-s T] [--max-output-bytes N] [--out NEW_FILE]
os-mech import SOURCE [--format step|brep] [--units UNIT] [--repair] [--timeout-s T] [--out NEW_FILE]
os-mech compile PROJECT [--set NAME=NUMBER]... [--out NEW_FILE]
os-mech explain MODEL [--out NEW_FILE]
os-mech solve SKETCH_OR_LINKAGE [--set NAME=NUMBER]... [--out NEW_FILE]
os-mech audit MODEL [--requirements POLICY] [--set NAME=NUMBER]... [--position NAME=NUMBER]... [--out NEW_FILE]
os-mech run MODEL [--requirements REQUIREMENTS] [--set NAME=NUMBER]... [--position NAME=NUMBER]... [--step NEW_FILE]
os-mech inspect DESIGN [--set NAME=NUMBER]...
os-mech diff DESIGN [AFTER] [--set NAME=NUMBER]... [--requirements REQUIREMENTS]
os-mech assembly MODEL [--requirements CHECKS] [--position INSTANCE=NUMBER]... [--step NEW_FILE]
os-mech section DESIGN (--z NUMBER | --plane FRAME) [--deflection-mm NUMBER] [--set NAME=NUMBER]...
os-mech probe DESIGN --start X Y Z --end X Y Z [--set NAME=NUMBER]...
os-mech axial-profile DESIGN [--set NAME=NUMBER]... [--radius-mm NUMBER] [--out NEW_FILE]
os-mech paths ASSEMBLY PACKET --roles MAP [--position ID=NUMBER]... [--no-accelerate] [--out NEW_FILE]
os-mech probes ASSEMBLY REQUEST [--instance ID]... [--position ID=NUMBER]... [--no-accelerate] [--out NEW_FILE]
os-mech gauges ASSEMBLY REQUEST [--position ID=NUMBER]... [--no-accelerate] [--out NEW_FILE]
os-mech group-motion ASSEMBLY REQUEST [--position ID=NUMBER]... [--out NEW_FILE]
os-mech contacts ASSEMBLY REQUEST [--position ID=NUMBER]... [--out NEW_FILE]
os-mech intervals ASSEMBLY REQUEST [--position ID=NUMBER]... [--out NEW_FILE]
os-mech service MODEL PLAN [--position ID=NUMBER]... [--out NEW_FILE]
os-mech stations MODEL PLAN [--out NEW_FILE]
os-mech operating-envelope MODEL STUDY --requirements CHECKS [--set NAME=NUMBER]... [--position ID=NUMBER]... [--out NEW_FILE]
os-mech batch DESIGN CANDIDATES [--requirements REQUIREMENTS] [--cold | --max-features N]
              [--in-process] [--timeout-s T] [--max-output-bytes N] [--out NEW_FILE]
os-mech observe DESIGN [--set NAME=NUMBER]... [--position INSTANCE=NUMBER]...
                [--deflection-mm D] [--angle-deg A] [--out NEW_FILE]
os-mech pick DESIGN PACKET --triangle I --weights A B C [--instance NAME]
             [--set NAME=NUMBER]... [--position INSTANCE=NUMBER]...
```

`python -m os_mech` has the same interface. Run `capabilities` for the installed schema
names, operations and their fields, units, versions and checks. It reads package metadata
without probing the native library. Use a real build to check the installation.

`run` accepts a part, assembly or [parametric project](project.md).
`audit` uses an independent [engineering policy](audit.md) and lists coverage.
`import` produces an editable [STEP or BREP transfer](exchange.md).
`compile` expands shared expressions and solved profiles. `solve` reports
[sketch](sketch.md) or [mechanism](linkage.md) solutions and local freedoms.
`explain` traces the inputs that can affect a result. Use [tasks](tasks.md)
for multi-step calls, reference resolution, tolerance analysis, repair and
collaborative design. Task output may indicate successful execution without
checking requirements. Interpret the domain report before using its result.

Supply UTF-8 files or use `-` to read one document from stdin. CLI files may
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
optional `feature`. A failed requirement is an ordinary report.

`inspect` or `part.inspect()` exposes tight bounds and measured faces alongside
the unchecked report. `diff` compares a base to a candidate. Omit `AFTER` to edit
the base. Overrides apply only to the candidate. The exit status reflects its
verification. For automatic recovery after a failed edit see [revisions](revisions.md).

[Sections and probes](sections.md) return measurements with status `ok` or
`empty` and exit 0. A contact or incomplete measurement can give `unknown` and
exit 3. Use exactly one of `--z` for a plane parallel to XY or `--plane` for a
literal frame file. Supply the two ends of a probe in world coordinates.

For one part, [axial-profile](axial-profile.md) compares its local Z measurement
with independent off-axis fits. For an assembly, [paths and probes](probes.md)
return `clear` (exit 0), `blocked` (exit 1) or `unknown` (exit 3). An input
error exits 2. `--out` preserves the detailed report and prints the corresponding
workflow verdict with the original `result_status`. For finite body clearance
use [gauges](gauges.md). For installation and removal use [group-motion](group-motion.md).
These queries keep the stored assembly pose unchanged. The Python API also
accepts [losslessly representable numeric scalars](numbers.md).

[Batch evaluation](batch.md) applies independent parameter changes to a common
source. It returns one full result or diagnostic per candidate. The default
worker process shares a bounded [geometry cache](cache.md). A worker failure
starts a fresh process on the next row. See [limits and recovery](isolation.md).

[Observation](observation.md) and picking accept a part or an assembly. Use
`--set` only with parts and `--position` only with assemblies. A single part
omits `--instance`. Use the original overrides for a pick. Weights refer to
the selected triangle's listed vertex order. The [detached client](mesh-client.md)
shows how to compute these values independently. A successful export or exact
projection exits 0. A selection with no unique answer exits 3.

Both `batch` and `observe` support `--out`. This writes the complete JSON to
a new file and prints a small summary to stdout. A pick consumes the complete
observation. The summary alone lacks geometry.

For `contacts`, wrap the [required contact rows](contacts.md) in
`{"contacts":[...]}`. The [interval](intervals.md) request, [service](service.md)
and [station](stations.md) plans and [operating study](operating-envelope.md)
are their complete native documents. Each can also be supplied as a named
[task](tasks.md). Use `os-mech example OPERATION` to get the model and
request together.

## Design

The following shape uses an arbitrary polygon and an off-axis hole. Coordinates use
right-handed Cartesian frames. Lengths are finite numbers in millimetres. Booleans
are not numbers.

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
unique `id`, an `op` and the fields below. The `result` names the feature
to return. Every feature, including each tool, must produce one valid solid with a
finite positive volume. Empty or disconnected results cannot serve as a feature.

| Operation | Fields | Geometry |
| --- | --- | --- |
| `box` | `origin`, `size` | Minimum XYZ corner and three positive side lengths along the local axes |
| `cylinder` | `origin`, `radius`, `height` | Lower centre XYZ, positive radius and positive height along +Z |
| `extrude` | `profile`, `z`, `height` | XY profile at the given Z, swept along +Z by a positive height |
| `revolve` | `profile` | Full revolution of a [radius, Z] profile about local Z. Radii must be nonnegative |
| `loft` | `sections`, `ruled` | Join ordered, parallel sections with straight or smooth generators |
| `sweep` | `profile`, `path` | Transport an XY profile along an open tangent path starting along +Z |
| `shell` | `source`, `openings`, `thickness` | Offset inward while opening the indicated planar faces |
| `fillet` | `source`, `edges`, `radius` | Round edges selected by points on the source |
| `chamfer` | `source`, `edges`, `distance` | Apply equal setbacks on the faces meeting at selected edges |
| `cut` | `left`, `right` | Subtract right from left |
| `fuse` | `left`, `right` | Union |
| `common` | `left`, `right` | Volumetric intersection |
| `transform` | `source`, `frame` | Apply a rigid placement to a copy of a previous result |
| `sphere` | `center`, `radius` | Full sphere |
| `cone` | `origin`, `radii`, `height` | Cone or frustum along +Z |
| `mirror` | `source`, `point`, `normal` | Reflection across a plane |
| `scale` | `source`, `center`, `factor` | Uniform positive scaling |
| `combine` | `source`, `mode`, `tools` | Bulk Boolean against tool solids |
| `pattern` | `source`, `mode`, `tool`, `placements` | Multiple placed copies of a tool |
| `fragment` | `source`, `mode`, `tools`, `point` | One connected component identified by an interior point |
| `spline_extrude` | `curves`, `z`, `height` | Planar B-spline or NURBS boundary |
| `spline_sweep` | `path`, `radius` | Pipe on a spatial spline |
| `surface_thicken` | `surface`, `thickness` | Normal offset of a surface with optional trim |
| `sew` | `patches` | Close a collection of patches into a solid |
| `guided_loft` | `rails` | Join synchronized guide curves |
| `helix` | `radius`, `wire_radius`, `pitch`, `turns` | Round wire following a helix |
| `thread` | `profile`, `pitch`, `turns` | Screw motion of a meridional profile |
| `draft` | `source`, `faces`, `neutral`, `angle_deg` | Taper selected faces about a neutral plane |
| `offset` | `source`, `distance` | Signed solid offset |
| `deform` | `source`, `face`, `center`, `x`, `size`, `height` | Local deformation on a planar face |
| `sheet_metal` | `width`, `thickness`, `lengths`, `bends`, `k_factor` | Bent strip with matching flat-pattern calculation |
| `brep` | `data`, `sha256` | Validated embedded solid from the import operation |

The table lists required fields. Use `os-mech describe NAME` for optional
fields, examples and limitations. See [multi-body designs](solids.md),
[advanced operations](advanced.md) and [imported stock](exchange.md).

The optional top-level `frames` object defines named [work planes](frames.md). Every
other operation can also take a `frame` (name or inline definition). Build its local
result first, then place that result. For Boolean operations the input features have
already been placed. The optional top-level `datums` object selects surfaces on the
final solid in **world coordinates**. A named frame alone cannot verify an interface.

Use a polygon of at least three distinct points with nonzero area and implicit
closure or a [line and circular arc chain](profiles.md). See [finishing](finishing.md)
for opening and edge selectors. Each operand must name a preceding feature. Feature IDs
identify construction results within a design. Resolve named surfaces by geometry
at every revision. Never store a face list index as a persistent reference.

Names are case-sensitive printable strings containing at least one non-space character.
Parameter names exclude `=`. Parameters map to numeric literals or bounded
[expressions](parameters.md). A numeric field in a feature can use an exact
reference such as `"$thickness"`. Override only independent inputs. For cross-part
links and constrained profiles use a [project](project.md). Python
callers may pass plain lists or tuples for arrays. Resolving a design does not modify it.

## Requirements and evidence

Use the separate [shaft requirements](../examples/shaft.json) as a complete example.
A requirements object contains `schema` equal to `os-mech/requirements/1`, `units` equal
to `mm` and a nonempty `checks` array. Each entry has a unique `id` and a `kind`.
An [interface check](interfaces.md) binds a named surface and measures it against
independent criteria. A `clearance` check includes
`against` containing a complete design in the same coordinate frame, and
a nonnegative literal `minimum_mm`. Its parameters are local to that reference design.
The `wall` check specifies a finite probe, expected interval count and thickness
limits. A separate [rule pack](rules.md) can version any mixture of these checks
and their assumptions. Supply either document to `--requirements` or `part.report()`.

A successful build returns a report with schema `os-mech/report/1`. The report includes
the selected `result`, effective `parameters`, `volume_mm3`, package `versions`,
`design_id`, `requirements_id`, the ordered `checks` and an aggregate `status`.
The two IDs are `sha256:` followed by the lowercase hex digest of each resolved document.
Resolution supplies `{}` for absent parameters, including in reference designs. Python
serializes the result with sorted keys, compact separators, ASCII escapes and float dimensions.
Save the original source and overrides as well. Equal geometry may have different IDs.
Implementations can add report fields. Readers should use field names.

Each clearance measurement uses the two final solids. Overlap has priority over surface distance,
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

## Assemblies

Use `os_mech.Assembly(document)` to build the [parts and joint tree](kinematics.md)
once. Supply absolute joint values in mm or degrees. Omitted joints always start
at the documented rest pose. The object can produce a [static STEP](assembly-step.md)
at any valid pose.

```python
from os_mech import Assembly, example

scene = Assembly(example("barrel.json"))
criteria = example("insertion.json")
report = scene.report(criteria, positions={"ring": 8})
print(report["dof"], report["bom"])
for check in report["checks"]:
    print(check["id"], check["status"], check.get("coverage"))
```

`assembly` and `scene.report()` emit `os-mech/assembly-report/1` with the assembly
definition ID, pose ID, part occurrences, world frames, structural degrees of
freedom and explicit check results. See [motion](motion.md) for the separate
`os-mech/assembly-requirements/1` protocol. Paths interpolate the declared joint
coordinates. A path may be unresolved even when all sampled poses pass.
`scene.step_bytes(positions=...)` exports a specific pose independently of the
acceptance decision. A successful export cannot prove a path clear.

## Use with an optimizer

Keep a trusted copy of the requirements and candidate source. Vary only the permitted
parameters, record both IDs and inspect the status before scoring or selecting a part.
See [bounded design studies](repair.md), [variation](tolerances.md) and
[reusable sessions](session.md) for interfaces that implement this pattern.
A different shape placed far away may pass a clearance check. Add [interface checks](../examples/mount.json)
to protect mounting geometry. A part check cannot establish swept paths, assembly sequence, optical performance,
strength, tolerance stacks or manufacturability. Run only trusted inputs locally. A host
processing arbitrary requests must isolate the native kernel and manage resources.
