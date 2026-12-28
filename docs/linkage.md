# Closing assembly loops

`solve_linkage` solves passive joint positions on an existing
[assembly tree](kinematics.md). Keep the parent graph acyclic. Additional
constraints close one or more loops between occurrences or between an
occurrence and the world. Drivers prescribe absolute joint values in
millimetres or degrees. The assembly's inclusive travel limits apply throughout.

## Four-bar linkage

The crank turns around the origin. The coupler starts 20 mm along the crank
and hinges in the crank frame. The rocker turns around the other ground pin
at (60, 0, 0). Their free ends must coincide. These boxes mark the link lengths.
A separate assembly check is needed for contact, clearance or interference.

```python
import math
from os_mech import Assembly, Frame
from os_mech.linkage import solve_linkage, trace_linkage


def bar(length):
    return {
        "schema": "os-mech/design/1", "units": "mm",
        "features": [
            {"op": "box", "id": "body", "origin": [0, -1, 0], "size": [length, 2, 1]}
        ],
        "result": "body",
    }


def hinge(name, pin_x, initial, parent=None):
    pivot = [pin_x, 0, 0]
    return {
        "id": name, "part": name,
        **({"parent": parent} if parent else {}),
        "frame": Frame(origin=pivot).to_dict(),
        "joint": {
            "type": "revolute", "axis": [0, 0, 1], "pivot": pivot,
            "value": initial, "limits": [-180, 180],
        },
    }


assembly = {
    "schema": "os-mech/assembly/1", "units": "mm",
    "parts": {"ground": bar(60), "crank": bar(20), "coupler": bar(50), "rocker": bar(40)},
    "instances": [
        {"id": "base", "part": "ground"},
        hinge("crank", 0, 30),
        hinge("coupler", 20, 10, "crank"),
        hinge("rocker", 60, 90),
    ],
}
document = {
    "schema": "os-mech/linkage/1", "units": "mm", "assembly": assembly,
    "parameters": {"angle": 30},
    "drivers": {"crank": "$angle"},
    "constraints": [
        {"id": "pin", "kind": "coincident", "refs": [
            {"instance": "coupler", "point": [50, 0, 0]},
            {"instance": "rocker", "point": [40, 0, 0]},
        ]}
    ],
    "seeds": [{"coupler": -90, "rocker": -120}],
}
report = solve_linkage(document)
assert report["solved"] and report["ambiguous"]
assert report["structural_dof"] == 3 and report["mobility"] == 1
assert report["rank"] == 2 and report["dof"] == 0

scene = Assembly(assembly)
for solution in report["solutions"]:
    frames = scene.frames(solution["positions"])
    a = frames["coupler"].point((50, 0, 0))
    b = frames["rocker"].point((40, 0, 0))
    assert math.dist(a, b) < 1e-7
    assert scene.report(positions=solution["positions"])["pose_id"] == solution["pose_id"]
```

At 30° the coupler pin lies on a 50 mm circle around the crank tip and a
40 mm circle around the rocker pivot. The circles meet twice. Both solutions
satisfy the same dimensions. Choose the desired branch from the full
`solutions` list. The first usable pose is also returned in `positions` and
`frames`. These positions can go directly into assembly checks and STEP export.

## References and residuals

Each constraint has an `id`, `kind` and ordered `refs`. Geometric references
are objects in the named instance's local coordinates. Omit `instance` for
world coordinates. Use XYZ triples and unit directions.

| Reference | Example |
| --- | --- |
| Point | `{"instance":"link","point":[20,0,0]}` |
| Direction | `{"axis":[1,0,0]}` |
| Axis line | `{"point":[0,0,0],"axis":[0,0,1]}` |
| Plane | `{"point":[0,0,5],"normal":[0,0,1]}` |
| Physical support | `{"instance":"shaft","datum":"boss"}` |

For a [named datum](interfaces.md) the solver requires exactly one measured
face. A cylinder supplies an axis line and a plane supplies a support plane.
Either supplies a direction. Face origins have no unique physical location
along the support, so use explicit local coordinates for point references.
Incidence, coaxiality and coplanarity use infinite analytic supports.

| Kind | Ordered refs | Condition |
| --- | --- | --- |
| `coincident` | Two points | World locations agree in XYZ |
| `distance` | Two points | Separation equals nonnegative `value` in mm. Zero uses all three coincidence equations |
| `point_on_line` | Point, axis line | Perpendicular separation vanishes |
| `point_on_plane` | Point, plane | Signed distance along the plane normal equals optional `value`, default 0 |
| `parallel` | Two directions | Aligned or reversed |
| `perpendicular` | Two directions | At right angles |
| `angle` | Two directions | Unsigned angle equals `value` from 0° through 180° |
| `coaxial` | Two axis lines | Parallel axes share one centreline |
| `coplanar` | Two planes | Parallel planes, with optional signed `value` offset of the second along the first normal |
| `ratio` | Two joint IDs | Second coordinate equals `ratio` × first coordinate + optional `offset`, default 0 |
| `linear` | Distinct joint IDs of one type | Dot product of `weights` and coordinates equals `value` |

For an 8 mm lead screw, use a ratio of 8/360 millimetres per degree.
A negative ratio reverses the travel. Supply the conversion in
[parameter expressions](parameters.md) to retain the engineering inputs.

```json
{
  "parameters": {"lead": 8, "rate": {"op": "div", "args": ["$lead", 360]}},
  "drivers": {"screw": 90},
  "constraints": [
    {"id": "advance", "kind": "ratio", "refs": ["screw", "slide"], "ratio": "$rate"}
  ]
}
```

The linkage's parameter scope covers drivers, constraint numbers, explicit
reference coordinates and seeds. Each embedded assembly design keeps its own
parameter scope.

## Diagnostics and motion samples

`structural_dof` counts all tree joints. `closure_rank` measures the local
constraint Jacobian at the solved pose with drives released. Subtract this rank
from the joint count to get `mobility`. With drives prescribed, `rank` measures
only the passive columns and `dof` gives the remaining infinitesimal freedom.
A planar pin can supply three scalar residuals and only two independent rows.
Rank can fall at a dead centre. Active joint limits constrain motion separately.
Large placement rounding can prevent a reliable closure result.

For each geometric constraint the solver computes the two attachments relative
to their nearest common ancestor, then expresses the resulting vector residual
in world axes. This removes the shared mounting translation and rigid motion
before testing closure. A slider contributes velocity along its axis. For a
revolute joint, the solver crosses angular velocity with the pivot-relative
lever arm before rotating both the arm and its velocity. A coaxial bearing
therefore allows shaft spin, even on an oblique axis. A second pin offset
from that axis can fix the rotation.

The solver estimates how coordinate rounding and loss of frame orthogonality
affect each derivative. Contributions that cancel within this estimate count
as zero. A pin held at a constant distance from its own pivot keeps its freedom
when the pivot is specified in world coordinates. A real eccentricity smaller
than the placement uncertainty may also be indistinguishable from zero.
For small offsets, define both attachments in a shared local frame when possible.
The rank calculation carries these error estimates through its projections.
For example, a pin on the inner shaft of two nested coaxial joints can fix
the sum of their angles. Their opposite rotations remain free. A separate
pin on the outer sleeve can fix the remaining angle.
See [interpreting rank](sketch.md#interpreting-rank) for the sensitivity limits.

The solver shares [tolerances, statuses and diagnostics](sketch.md#branches-and-local-diagnostics)
with the sketch solver. Additional `seeds` provide passive joint values by
instance ID. A seed cannot change a driver. Geometric systems also try a few
joint-range starts by default. Disable those extra starts with
`"search_branches": false`. Neither multiple starts nor a small residual
guarantees a unique or interference-free pose.

Reuse the four-bar document above for an ordered set of driver samples.

```python
path = {**document, "search_branches": False, "seeds": []}
trace = trace_linkage(path, [{"angle": a} for a in (20, 30, 40, 50, 60, 90, 110)])
assert trace["completed"] == trace["requested"] == 7
assert all(sample["max_residual"] < 1e-7 for sample in trace["samples"])
```

Every entry is an independent parameter override map. The assembly is built
once, and each successful passive pose seeds the following sample. A failed
or inconclusive sample remains in the report and stops the trace. `restarts`
lists zero-based sample indices where the previous pose did not provide the
selected solution and an alternative seed succeeded. A branch jump can also
occur from a warm start. Review samples near singularities or hard stops.

Coverage is limited to the requested samples. No continuous path, collision,
branch continuity, dynamics or load capacity is certified. Linear interpolation
of two closed joint poses generally opens the loop between them.
