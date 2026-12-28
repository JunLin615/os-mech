# Geometric references across revisions

Use `os_mech.references.catalog` to capture a reference from actual geometry and
`resolve_reference` to bind it against a later revision. Both work with a design, a built
part or one named occurrence in an assembly. All returned values are plain JSON data in
part coordinates. Native face order, feature names and triangle indices play no role in
the search.

```python
import json
from copy import deepcopy

from os_mech.references import catalog, resolve_reference

original = {
    "schema": "os-mech/design/1", "units": "mm", "result": "stock",
    "features": [{"id": "stock", "op": "box", "origin": [0, 0, 0], "size": [40, 30, 8]}],
}
packet = catalog(original)
top, = [
    item for item in packet["references"]
    if item["kind"] == "face" and item["signature"].get("normal") == [0, 0, 1]
]
saved = json.dumps(top, allow_nan=False)

revised = deepcopy(original)
revised["features"].extend([
    {"id": "tool", "op": "box", "origin": [10, -1, 6], "size": [3, 32, 4]},
    {"id": "groove", "op": "cut", "left": "stock", "right": "tool"},
])
revised["result"] = "groove"
binding = resolve_reference(revised, json.loads(saved))
assert binding["status"] == "split"
assert binding["match"] is None
assert len(binding["candidates"]) == 2
```

## Capture and scope

`catalog` returns `os-mech/references/1`. Each `os-mech/reference/1` includes the source
`design_id`, `scope`, `kind`, geometric `signature` and a content digest `reference_id`.
Keep the full record. A digest alone cannot reconstruct the search. The digest detects
accidental mutations and does not authenticate a source. Each successful binding returns
a new record appropriate to the new design.

For an assembly, call `catalog(assembly, instance="left")`. Scope records the definition
key and root-to-occurrence path. A moved instance can keep its local binding. A missing,
renamed or reparented occurrence cannot silently bind to its sibling. Use
`assembly.frames()["left"].point(local_point)` to express a witness in world coordinates.
To change a shared definition, [recognize its part](exchange.md) and edit the corresponding
design in `parts`.

| Kind | Evidence |
| --- | --- |
| `face` | Oriented plane, inner or outer cylinder, trimmed area, centroid, bounds and neighbors. Planes also record available interior witnesses. |
| `edge` | Unique nondegenerate edge, length and witness. Lines use the supporting line and span. Circles use their center, axis, arc coverage and adjacent cylinder directions. |
| `axis` | Canonically oriented line and extent of complete coaxial cylindrical walls |
| `hole` | A complete empty-axis inner cylindrical stage, radius, axial ends, frame and access measurements |

Other face and edge geometries use exact trimmed BREP fingerprints. A new parameterization
or translator change can make these references unavailable. A witness on an edge may locate
a [finishing operation](finishing.md). The operation performs its own uniqueness check.

## Resolve without guessing

`resolve_reference(subject, reference, tolerance_mm=1e-5)` checks analytic support positions
to the supplied linear tolerance, with a fixed 1e-8 angular cross-product limit. A line or
cylinder needs positive shared axial extent. A shoulder touch alone does not qualify.
Partial cylinders and circles must overlap in angle. A changed planar face requires
at least one stored interior point to lie on the new trimmed face for a unique match.
The finite witness set is conservative and can miss a small surviving fragment.

| `status` | Interpretation |
| --- | --- |
| `matched` | One compatible candidate. Use `match` to obtain the current measurements. |
| `split` | Multiple compatible pieces fit within the original extent or measure. Inspect all `candidates`. |
| `ambiguous` | A tie, overlapping alternatives or insufficient evidence of trim overlap. No automatic choice. |
| `deleted` | No compatible target in the requested scope. A move outside tolerance or a changed support type can also cause this result. |

Only `matched` has a non-null `match`. Never select the first candidate after a failed
binding. A larger tolerance can admit more candidates. Search does not grant physical
acceptance. For example, a diameter change can preserve the axis, hole, cylindrical face
and rim identities while invalidating an independent bearing fit.

A geometric match cannot prove feature ancestry. A replacement at the same location with
the same supports can be indistinguishable from the original. For many-to-one changes,
[compare both revisions](exchange.md) to inspect `possible_merge` records, material
differences and dimensional changes. Preserve the source designs for critical decisions.
