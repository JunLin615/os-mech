# Import, recognize and revise external geometry

`import_cad` accepts bytes from a caller and returns an `os-mech/import/1` record. Its
`document` is an ordinary [design or assembly](protocol.md). Keep the source bytes separately
if you need to reproduce the translation. The design embeds the solid and needs no source file
when replayed.

## Edit an imported hole

This example makes a STEP fixture, discards its feature history, then enlarges the 8 mm
through hole to 10 mm. The expected removed volume is `72π mm³`.

```python
import json
import math

from os_mech import build
from os_mech.exchange import compare_cad, edit_bore, import_cad, recognize

plate = {
    "schema": "os-mech/design/1", "units": "mm", "result": "result",
    "features": [
        {"id": "stock", "op": "box", "origin": [-20, -15, 0], "size": [40, 30, 8]},
        {"id": "tool", "op": "cylinder", "origin": [0, 0, -1], "radius": 4, "height": 10},
        {"id": "result", "op": "cut", "left": "stock", "right": "tool"},
    ],
}
source = build(plate).step_bytes()
packet = import_cad(source, format="step", units="mm")
design = json.loads(json.dumps(packet["document"], allow_nan=False))
analysis = recognize(design)
bore, = [f for f in analysis["features"] if f["kind"] == "hole"]
assert bore["access"] == "through"
candidate = edit_bore(design, bore["reference"], diameter_mm=10)
change = compare_cad(packet, candidate)
assert change["status"] == "changed"
assert math.isclose(change["volume_mm3"]["removed"], 72 * math.pi)
new_step = build(candidate).step_bytes()
assert compare_cad(candidate, import_cad(new_step, format="step"))["status"] == "unchanged"
```

`edit_bore` accepts a design and a [hole reference](references.md). It resolves the target
on the current solid. An ambiguous, split or missing target stops the operation. A larger
diameter appends a cylindrical cut. A smaller diameter fills the stage and drills it again.
Use `diameter_mm=0` to plug the stage. Positive cuts expose a parameter named `bore-radius`,
with a numeric suffix on collision. The new features keep the original solid and use the
measured frame, including oblique and blind stages.

The edit checks the signed volume change against the annulus and remeasures the new cylinder
and axial endpoints, or checks that the hole disappeared. A cut through a thin sidewall, a
partial collision with a neighboring hole or a disconnected result can fail these checks.
A subsequent manual parameter override is a new candidate. Recheck it independently against
the original requirements. The function does not recreate the supplier's sketches, constraints,
thread specification or manufacturing intent.

## Input and evidence

Use `import_cad(data, format="step")` for self-contained ISO 10303-21 STEP. For ASCII OCCT
BREP, supply `format="brep", units="mm"` or another explicit unit. The unit vocabulary is
`um`, `mm`, `cm`, `m`, `in` and `ft`. BREP carries no unit declaration. The caller owns that
choice and the reader cannot detect an incorrect but well-formed BREP unit.

STEP uses its representation contexts. Each shape representation must have one recognized
length declaration. Inch and foot conversion factors must agree with the named unit. Passing
`units` asserts the input dimension for every representation. OCCT targets mm for geometry
and instance translations. The reader rejects missing, inconsistent or unsupported units and
external document links. A STEP assembly with a single occurrence remains an assembly.

| Record field | Meaning |
| --- | --- |
| `source` | Input format, byte count, SHA-256, distinct source length scales and STEP warning counts |
| `versions` | Engine and OCCT binding versions used for transfer |
| `diagnostics` | Per-definition shape type, counts, closure, validity, maximum topology tolerance, signed volume, Boolean suitability, bounds and failure reasons when available |
| `repair_requested` | Whether the caller opted into extra repair of failed bodies |
| `occurrences` | Instance ID, identity status, part key, world frame and source path with product names, occurrence names and usage IDs |
| `document` | Rebuildable `os-mech/design/1` or `os-mech/assembly/1` in mm |

The primitive `{"id": "imported", "op": "brep", "data": "...", "sha256": "..."}` stores
canonical base64 wrapping ASCII OCCT V3 bytes for one mm solid without triangulations. The
digest is 64 lowercase hex digits over the decoded bytes. Validation checks the encoding,
envelope and digest without importing OCCT. Building rechecks the physical solid. A digest
detects accidental changes and provides no authentication. A translator or topology ordering
change can produce a different byte sequence for equivalent geometry.

The reader requires closed, valid, Boolean-ready solids of finite positive volume. It checks
the serialized replay against the measured volume and bounds. A compound produces one
definition per leaf solid. Loose faces, wires, open shells and empty members fail the import
even when a different member is usable. OCCT performs its standard STEP translation first.
By default the engine performs no additional repair. `repair=True` allows closed-shell
promotion, reorientation of inverted solids and OCCT ShapeFix on failing solids. ShapeFix
uses a nominal 1e-7 mm precision and a 1e-4 mm maximum repair tolerance setting. Inspect
`before`, `repairs` and `after` for each body. A successful repair still needs engineering review.

Invalid options, missing units and checksum errors raise `ModelError` with `code` and `path`.
Transfer failures raise `exchange.ExchangeError`, a `KernelError` with `diagnostics` accumulated
before failure. Import runs in a fresh subprocess with a default `timeout_s=60`. Crashes and
timeouts return no partial design. The process inherits caller permissions. Use trusted local
input or enforce host-level permissions and resource limits for untrusted CAD and design JSON.
Directly building an embedded feature uses the caller's normal [evaluation mode](isolation.md).

## Shared assembly definitions

```python
from os_mech import Assembly, Frame

pair = Assembly({
    "schema": "os-mech/assembly/1", "units": "mm",
    "parts": {"plate": design},
    "instances": [
        {"id": "first", "part": "plate"},
        {"id": "second", "part": "plate", "frame": Frame(origin=(60, 0, 0)).to_dict()},
    ],
})
assembly_import = import_cad(pair.step_bytes(), format="step")
assembly_doc = assembly_import["document"]
assert len(assembly_doc["parts"]) == 1
assert len(assembly_doc["instances"]) == 2
assembly_doc["parts"]["plate"] = candidate
assert Assembly(assembly_doc).parts["plate"].volume_mm3 == build(candidate).volume_mm3
```

STEP components sharing a product reuse one design. Nested placements compose from parent
to child. Static leaf occurrences use world frames and retain their source paths in
`occurrences`. A flat `NEXT_ASSEMBLY_USAGE_OCCURRENCE` ID stays literal, including
slashes and tildes. A nested ID starts with `~2path/`. Path components escape
`~` as `~0` and `/` as `~1` before joining with `/`. For example, parent `left/arm`
and child `jaw~1` yield `~2path/left~1arm/jaw~01`. OS Mech marks those flattened
paths in the STEP occurrence description for reimport. A flat source ID with
the reserved prefix and no marker is ambiguous. The display names remain in
the path. Keep the original source record, since exporters can regenerate usage IDs.

Missing or repeated sibling IDs and anonymous compound members receive local keys under
the reserved `~2unresolved/` prefix and `identity="ambiguous"`. These keys allow local
inspection. Cross-revision references withhold a match even if a key is reused.
For reliable binding the supplier must preserve the same distinct IDs between revisions.

Geometry, names and rigid placements are in scope. Colors, annotations, materials,
hidden-state conventions, motion and constraints are outside this transfer. Edit a shared
definition to affect all instances or copy it to a new key and redirect one occurrence.

## Recognition scope

`recognize` takes a design or built part. The `os-mech/recognition/1` report includes
`features`, [frames](frames.md) and [datum selectors](interfaces.md). IDs such as `hole-1`
are local to one report. Keep the geometric reference for future revisions. A split physical
wall can have several faces, in which case a datum selector may correctly report ambiguity.

| Candidate | Geometry required or measured |
| --- | --- |
| `planar_seat` | Planar face with outward normal and area. The frame origin is its centroid. `witness_mm` supplies a confirmed interior point when found, otherwise null. |
| `shaft` | Complete outer cylindrical wall, including a hollow shaft or boss |
| `hole` | Full inner cylindrical stage with no solid material in the bore volume. Shared half-walls can form one bore. Straight axial access is `through`, `blind`, `enclosed` or `unknown`. |
| `slot` | Two opposing inner semicylinders with matching radius and depth and two shared tangent planar flanks |
| `stepped_bore` | Coaxial stages with different diameters sharing an actual planar shoulder at the common end |
| `flange_pattern` | At least three like holes on a common pitch circle with even angular spacing. The report gives pitch and radial residuals. |

Recognition uses part coordinates and canonical axis directions. Boundary curves and
a Boolean intersection check the hole wall and cavity, including off-axis obstructions.
Straight access beyond the stage checks the centerline only. Verify tool clearance
separately. Interrupted walls, approximating
splines, tapers, threads and partial bolt patterns may have no candidate. Ring centers
come from group centroids and existing axes, plus isosceles triples for groups of up to
16 holes. A geometric pattern alone cannot establish that the holes accept fasteners.

## Compare external revisions

`compare_cad(before, after)` accepts two imports, two documents, built objects or a mix
of those forms for the same subject type. It rebuilds the documents independently of stored
diagnostics. Part reports use exact Boolean differences in the supplied coordinate frame.
`volume_mm3` and `material` describe both added and removed regions, even for zero net change.
A failed material partition gives `status="unknown"`. `references` records revised dimensions,
new and lost references, splits, ambiguities and possible merges. A topology-only edit can
have unchanged material and several affected references.

Assemblies compare named definitions once in part coordinates and list added, removed or
changed occurrences in world coordinates. Reusing a definition does not duplicate its volume
change. Changes in source IDs appear as removal and addition. If identities are uncertain,
the comparison reports `status="unknown"` with the affected keys in `instances.ambiguous`
and withholds inferred moves for those keys. No geometric registration, automatic name
association or union of potentially intersecting assembly volumes is implied.
