# Building several solids and cutting arrays

A feature always returns a single connected solid. A single history can expose
several named outputs. Separate them by the position of physical material so
a split never silently selects the next solid in kernel traversal order.

```python
from os_mech import Assembly, body_assembly, build_bodies

stock = {"id": "blank", "op": "box", "origin": [0,0,0], "size": [20,10,4]}
slot = {"id": "tool", "op": "box", "origin": [9,-1,-1], "size": [2,12,6]}
half = {"op": "fragment", "source": "blank", "mode": "cut", "tools": ["tool"]}
design = {"schema": "os-mech/design/1", "units": "mm", "result": "right",
          "features": [stock, slot, dict(half, id="left", point=[1,2,2]),
                       dict(half, id="right", point=[19,2,2])]}
outputs = {"fixed": "left", "loose": "right"}
bodies = build_bodies(design, outputs)
assert abs(bodies["fixed"].volume_mm3 - 360) < 1e-6
scene = Assembly(body_assembly(design, outputs))
assert len(scene.instances) == 2
```

`build_bodies` evaluates the graph once and makes independent copies of selected
solids. Only the original result inherits its declared datums. `body_assembly`
instead emits editable part definitions with the required upstream features.
Instances use their modeled coordinates. Both accept optional `overrides`.

| Operation | Required fields in addition to `id` and `op` |
| --- | --- |
| `sphere` | `center`, positive `radius` |
| `cone` | Base `origin`, `radii` from bottom to top (unequal, one can be zero), positive `height` along +Z |
| `mirror` | `source`, plane `point` and unit `normal` |
| `scale` | `source`, `center` and positive uniform `factor` |
| `combine` | `source` stock, `tools` list of previous feature IDs, `mode` |
| `pattern` | `source` stock, a single `tool` feature ID, `placements` list of frames, `mode` |
| `fragment` | Same as `combine` plus a strictly interior `point` selecting the result |

Tools act together in one native operation. `mode` can be `cut`, `fuse` or
`common` (stock intersected with the union of the tools). `point` is evaluated
before any optional output `frame`. Boundary and empty selections fail.

`array_frames(count, step=(dx,dy,dz), angle_deg=a, axis=(0,0,1), pivot=(x,y,z))`
generates pattern placements. Index i starts at zero. Rotate i × a about the
axis through the pivot, then add i × step. Defaults are no rotation or translation,
world Z axis and a pivot at the origin. A tool does not need to intersect stock.
Changes in any referenced tool invalidate the corresponding cache entry.
