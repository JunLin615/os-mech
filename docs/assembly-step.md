# Exporting a posed STEP assembly

`Assembly.step_bytes(positions=None)` returns one in-memory STEP file for the requested
pose. The example places two occurrences of the same sleeve 50 mm apart. It leaves the
default joint coordinate at 40 mm.

```python
from pathlib import Path

from os_mech import Assembly, loads

sleeve = loads(Path("examples/sleeve.json").read_text(encoding="utf-8"))
scene = Assembly({
    "schema": "os-mech/assembly/1",
    "units": "mm",
    "parts": {"sleeve": sleeve},
    "instances": [
        {"id": "fixed", "part": "sleeve"},
        {
            "id": "sliding",
            "part": "sleeve",
            "joint": {
                "type": "prismatic", "axis": [1, 0, 0],
                "limits": [34, 70], "value": 40,
            },
        },
    ],
})
data = scene.step_bytes(positions={"sliding": 50})
with Path("two-sleeves.step").open("xb") as output:
    output.write(data)
```

## What the file contains

- A single assembly product with one component occurrence for every instance. The
  occurrence name and ID come from the instance ID. The product name and ID come from
  the part key. The writer preserves distinct names even when they differ only by
  surrounding spaces. Other CAD readers may normalize names.
- One solid definition per referenced part key. Repeated instances share it, including
  instances at the same location. Unused part definitions stay out of the file.
- World placements in millimetres. The writer evaluates all parent frames and joint
  coordinates first. Every occurrence is a direct child of the assembly product, so
  reading the geometry requires no joint solver.

Keep the [assembly document](kinematics.md) and pose alongside the STEP file to retain
the parent relationships, joint limits, editable features and exact revision identities.
To record verification at this pose, call `scene.report(requirements, positions=pose)`
with the same position values. Export is independent of the acceptance decision.

An invalid pose raises `ModelError`. A failed transfer, missing product or occurrence,
unexpected output unit or failed stream write raises `KernelError`. The writer uses a
local message handler so its transfer statistics stay out of the CLI JSON stream.

The [round-trip tests](../tests/test_assembly_step.py) use the Open CASCADE STEPCAF
reader to check product references, names, solid validity, volumes and world bounds.
For another CAD system, verify the same properties in that reader before relying on
its handling of names or assembly structure.
