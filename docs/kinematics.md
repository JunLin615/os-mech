# Assemblies with fixed and moving instances

An `os-mech/assembly/1` document gives each part definition a name. Each
instance has a unique ID and references one part. The mechanism builds each
definition once, even when several instances use it.

This example places two copies of a block on opposite sides of a gripper.
The right block slides along X. Its child finger rotates around a pin in the
right block's coordinate system.

```json
{
  "schema": "os-mech/assembly/1",
  "units": "mm",
  "parts": {
    "block": {
      "schema": "os-mech/design/1", "units": "mm",
      "features": [{"id": "body", "op": "box", "origin": [-2, -3, 0], "size": [4, 6, 8]}],
      "result": "body"
    },
    "finger": {
      "schema": "os-mech/design/1", "units": "mm",
      "features": [{"id": "body", "op": "box", "origin": [0, -1, 0], "size": [8, 2, 2]}],
      "result": "body"
    }
  },
  "instances": [
    {"id": "left", "part": "block"},
    {
      "id": "right", "part": "block",
      "joint": {"type": "prismatic", "axis": [1, 0, 0], "limits": [6, 30], "value": 12}
    },
    {
      "id": "tip", "part": "finger", "parent": "right",
      "frame": {"origin": [1, 0, 8], "x": [1, 0, 0], "z": [0, 0, 1]},
      "joint": {
        "type": "revolute", "axis": [0, 0, 1], "pivot": [1, 0, 8],
        "limits": [-90, 90], "value": 0
      }
    }
  ]
}
```

## Coordinate convention

The nonempty instance list can put a child before or after its parent.
Omit `parent` to attach an instance to the world. Parent cycles, missing
references and duplicate IDs raise `ModelError`. The optional local
[frame](frames.md) defaults to identity. Supply literal coordinates throughout
the assembly. Each part has its own [design parameters](protocol.md).

The joint axis and pivot are in **parent coordinates**. The axis must have
unit length within 10⁻⁹. Each joint uses finite, strictly increasing lower
and upper limits. The limits include their endpoints. A prismatic joint moves
by `value` millimetres along its axis. A revolute joint uses `value` degrees
by the right-hand rule about its axis through the required pivot. Omit
`joint` to fix the instance relative to its parent.

For column vectors, the order is
`T_world_instance = T_world_parent × motion(value) × frame`.
Each joint adds one structural degree of freedom. The total `dof` counts
independent coordinates in this tree model. It stays constant at travel limits.
This model does not solve closed loops, infer mating constraints or reduce the
count when two solids touch.

## Query a pose

With the example loaded as `document`, the finger moves from pointing along X
to pointing along Y. Its pin follows the slide.

```python
from os_mech import Assembly

mechanism = Assembly(document)
pose = {"right": 18, "tip": 90}
assert mechanism.frames(pose)["tip"].point((8, 0, 0)) == (19, 8, 8)
assert mechanism.frames()["tip"].point((8, 0, 0)) == (21, 0, 8)
assert mechanism.positions({"tip": 45}) == {"right": 12, "tip": 45}
assert mechanism.summary(pose)["dof"] == 2
```

Overrides are absolute joint values keyed by instance ID. Every query starts
from the declared pose. A fixed instance has no coordinate to override.
`instances` returns detached local definitions. `summary(pose)` gives world
frames, current coordinates, joint limits and a bill of materials grouped by
part with quantities, occurrence IDs and resolved design IDs. The assembly ID
hashes the resolved definitions and declared pose with instances sorted by ID.
Changing a temporary pose or reordering the input instances leaves that ID
unchanged. Save the pose alongside the ID.

## Motion bounds

`motion_bound(instance_id, start, end)` bounds the displacement in millimetres
of any point on the selected instance between any two poses on the linear
joint interval. A stationary instance has bound zero. A whole turn has
nonzero travel even when its endpoint frames coincide.

Start with a ball enclosing the local solid's bounding box. Walk from the
instance to its ancestors. Each fixed frame moves the centre and preserves the
radius. A translation of length `d` contributes at most `d` to displacement.
Move the enclosing centre to the midpoint pose and increase its radius by
`d / 2` to include the sweep.

For a rotation, let `r` be the distance from the incoming centre to the axis,
`R` the incoming ball radius, and `a` the absolute angular travel in radians.
The chord length is at most both the arc length and the diameter. The joint
contributes at most `(r + R) × min(a, 2)`. Rotate the centre to the midpoint
pose and increase the ball radius by `r × min(a / 2, 2)`. This encloses all
descendant motion before processing the next joint. Summing the contributions
is conservative by the triangle inequality and invariance of distance under
rigid transforms.

World placement adds joint travel and frame offsets separately, carries the
rounding residual to children and rotates pivot-relative offsets. Moving
intervals also reserve a numerical allowance based on floating-point spacing
at the chain's full extent and angle magnitudes. Very large cancelling
offsets can therefore leave a path unresolved even with passing samples.
At a single pose, if the estimated numerical allowance exceeds the contact
guard and consumes the apparent clearance margin, the check reports
`unknown` with reason `placement_precision`.
This guard is heuristic. Keep coordinates near the mechanism and joint
angles near the working range for reliable measurements.

The bound supports [path checks](motion.md) for nominal geometry. It can
overestimate the motion, especially when several joints move together.
A pose summary alone makes no claim about interference or path clearance.
