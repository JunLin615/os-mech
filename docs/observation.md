# Neutral geometry observations

`observe` returns a JSON triangle packet for a built part or an assembly at
one pose. An external viewer can send an instance ID, a triangle index and
three barycentric weights back to `pick`. The engine then queries the trimmed
CAD face. Neither call requires a display or a renderer.

## Pick a point on a bore

For a CLI round trip see [picking from a detached mesh client](mesh-client.md).
Use `os-mech observe examples/plate.json --out mesh.json` to keep the full
packet out of the text context. The summary names the file and includes
per-instance face, vertex and triangle counts. Omit `--out` to send the
complete packet to stdout.

Run this example from the repository root. It selects a triangle on one of
the [plate](../examples/plate.json)'s cylindrical faces and queries its centre.
The mesh point lies on the flat triangle. The returned point lies on the
actual cylinder.

```python
from pathlib import Path
from os_mech import build, loads
from os_mech.observation import observe, pick

design = loads(Path("examples/plate.json").read_text(encoding="utf-8"))
part = build(design)
packet = observe(part, deflection_mm=0.05, angle_deg=15)
item = packet["instances"][0]
wall = next(face for face in item["faces"] if face["type"] == "cylinder")
hit = pick(part, packet, instance=None, triangle=wall["first_triangle"],
           weights=[1 / 3] * 3)
assert hit["status"] == "ok"
assert hit["distance_mm"] > 0
```

For an [assembly](kinematics.md), supply the instance ID and repeat the same
joint pose at pick time. Both calls default to the assembly's declared pose.
An explicit position belongs only to the current call.

```python
from pathlib import Path
from os_mech import Assembly, loads
from os_mech.observation import observe, pick

assembly = Assembly(loads(Path("examples/slider.json").read_text(encoding="utf-8")))
pose = {"slide": 15}
packet = observe(assembly, positions=pose)
hit = pick(assembly, packet, positions=pose, instance="slide", triangle=0,
           weights=[0.2, 0.3, 0.5])
assert hit["status"] == "ok"
assert 13 <= hit["point_mm"][0] <= 17
```

## Packet layout

`os-mech/observation/1` uses millimetres and right-handed world coordinates.
The header records `versions`, `subject`, `design_id` for a part or `assembly_id`
and `pose_id` for an assembly, the full `positions`, meshing controls and
`observation_id`. The default absolute linear deflection is 0.05 mm and the
default angular deflection is 15 degrees. Use at least 10⁻⁷ mm and an angle
above the kernel's angular confusion (10⁻¹² radians) up to 180 degrees.
Finer settings can require substantial time and memory.

Each entry in `instances` carries its `id`, `part`, `instance_path` from the
root to that instance, `design_id` and part-to-world `frame`. A standalone
part uses null for `id` and `part`, an empty path and the identity frame.
All indices are zero-based and scoped to this entry.

| Field | Interpretation |
| --- | --- |
| `vertices_mm` | XYZ coordinates already in world space, including the instance transform |
| `triangles[i]` | Three vertex indices in counterclockwise order when seen from outside the solid |
| `triangle_faces[i]` | Index into this entry's `faces` for triangle i |
| `faces[j]` | Surface type, first vertex and vertex count, first triangle and triangle count, estimated mesh deflection and count of omitted degenerate triangles |

The mesh keeps separate vertices for each face. Coordinate equality across
faces does not establish topological identity. Tessellation runs on copied
geometry. The requested deflection and each face's `estimated_deflection_mm`
describe approximation quality. They are not tolerances for engineering checks.
Use the exact [requirements and measurements](protocol.md) for acceptance.

## Requery and ambiguity

Supply weights in the order of the selected triangle's three vertex indices.
Each weight lies in [0, 1] and their sum must be within 10⁻¹² of one. The
engine normalizes that sum and treats weights at most 10⁻¹² as zero when
testing edge membership.

An `os-mech/pick/1` result identifies the packet, instance, triangle and
packet-local face. It includes the interpolated `mesh_point_mm`. A unique
interior projection returns `status: "ok"`, the surface `point_mm`, outward
unit `normal` and correction `distance_mm`. The query checks the trimmed
boundary and nearby faces using OCCT's linear confusion tolerance.

An internal triangle diagonal can give a unique face. On a real edge, even
when a circular rim's mesh chord lies inside its cap, the engine checks
the corresponding CAD edge. A boundary, seam, missing correspondence,
multiple closest points or unreliable normal gives `status: "unknown"`.
The kernel can classify a narrow band near a cylindrical parameter seam as
an edge even on an otherwise smooth surface. For example, a point within
0.00001 mm of the seam on a radius 100 mm cylinder can be inconclusive.
Move away from the seam before querying again. At large world offsets, the
engine allows for coordinate rounding at trim boundaries. When eight
floating-point spacings exceed the native linear confusion tolerance, a
pick returns `placement_precision`. Recenter and regenerate the packet.
Inspect `reason`, `candidate_faces` and `candidate_points_mm`. The selected
`point_mm` and `normal` remain null. Candidates refer only to the requested
instance. Resolving visibility, clipping and overlapping instances belongs
to the external viewer.

## Revision and trust limits

Keep the original packet and pass it back unchanged. Its content ID covers
the complete normalized packet except the ID itself. Picking first checks the
content and source revision, then regenerates the complete mesh and face table
from the current subject and checks the regenerated ID. An edited packet,
stale pose, changed backend or different triangle ordering raises `ModelError`.
Refresh the observation and select again. Face and triangle indices have no
persistent meaning across observations.

Content IDs help detect changes. They do not authenticate the sender. Use
trusted local inputs. A viewer should record its own camera, clipping and
visibility settings with the observation ID when reproducible views matter.
