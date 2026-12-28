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

For an [imported STEP assembly](exchange.md), take the instance ID from the returned
document. It represents the source usage path. Repeated display names can designate
different instances. Occurrences with missing or non-unique source identifiers still
support local inspection. Their references remain ambiguous across edits.

| Kind | Evidence |
| --- | --- |
| `face` | Oriented plane, inner or outer cylinder, trimmed area, centroid, bounds, neighbors and available interior witnesses |
| `edge` | Unique nondegenerate edge, length and witness. Lines use the supporting line and span. Circles use their center, axis, arc coverage and adjacent cylinder directions. |
| `axis` | Canonically oriented line and occupied intervals of complete coaxial walls, excluding gaps between separate stages |
| `hole` | An empty cylindrical stage, radius, axial ends, frame and centerline access measurements |

Other face and edge geometries use exact trimmed BREP fingerprints. A new parameterization
or translator change can make these references unavailable. A witness on an edge may locate
a [finishing operation](finishing.md). The operation performs its own uniqueness check.

## Resolve without guessing

`resolve_reference(subject, reference, tolerance_mm=1e-5)` checks analytic support positions
to the supplied linear tolerance, with a fixed 1e-8 angular cross-product limit. A line or
cylinder needs positive shared axial extent. A shoulder touch alone does not qualify.
Partial cylinders and circles must overlap in angle. On a new revision, each proposed
planar or cylindrical face needs a stored witness in the interior of the new trim.
For cylinders the test preserves the witness's angular direction and axial station,
allowing a change in radius and a moved parameter seam. Overlap of separate angular
and axial ranges alone cannot establish a match. Legacy cylinder records without
witnesses and small fragments missed by the finite sample set can remain ambiguous.

A single stage that differs in both radius and axial bounds, or a blind bore that now
opens in the opposite direction, cannot establish a unique match on its own. An
interrupted coaxial inner wall overlapping a former bore also blocks automatic selection.
For example, a cross-drilling can interrupt the pilot while leaving the counterbore
intact. Inspect the current geometry and select a fresh stage reference for an intentional
counterbore edit.

| `status` | Interpretation |
| --- | --- |
| `matched` | One compatible candidate. Use `match` to obtain the current measurements. |
| `split` | Multiple compatible pieces fit within the original extent or measure. Inspect all `candidates`. |
| `ambiguous` | A tie, uncertain instance identity, conflicting wall evidence or insufficient trim overlap. The list of eligible candidates may be empty. |
| `deleted` | No compatible target in the requested scope. A move outside tolerance or a changed support type can also cause this result. |

Only `matched` has a non-null `match`. Never select the first candidate after a failed
binding. A larger tolerance can admit more candidates. Search does not grant physical
acceptance. For example, a diameter change can preserve the axis, hole, cylindrical face
and rim identities while invalidating an independent bearing fit.

A geometric match cannot prove feature ancestry. A replacement at the same location with
the same supports can be indistinguishable from the original. For many-to-one changes,
[compare both revisions](exchange.md) to inspect `possible_merge` records, material
differences and dimensional changes. Preserve the source designs for critical decisions.
