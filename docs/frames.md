# Workplanes and rigid placement

A frame maps local coordinates into its parent coordinate system. In a
[design](protocol.md) the parent is the design coordinate system. The local XY
plane is the workplane. For a point with local coordinates `[u, v, w]`,

```text
y = z × x
p_parent = origin + u x + v y + w z
```

The cross product makes the basis right-handed. A direction or a normal uses
the same rotation with no translation. All lengths are in millimetres.

## Drill from the end of a block

The named frame below aims a cylindrical tool along positive X. Its base is
1 mm before the block and it extends 1 mm past the other end. The last feature
turns a copy of the drilled block 90 degrees around Z and moves it into place.

```json
{
  "schema": "os-mech/design/1",
  "units": "mm",
  "parameters": {"offset": 1.5},
  "frames": {
    "end": {"origin": [0, "$offset", 4], "x": [0, 1, 0], "z": [1, 0, 0]}
  },
  "features": [
    {"id": "stock", "op": "box", "origin": [0, -6, 0], "size": [20, 12, 8]},
    {
      "id": "tool", "op": "cylinder", "frame": "end",
      "origin": [0, 0, -1], "radius": 2, "height": 22
    },
    {"id": "block", "op": "cut", "left": "stock", "right": "tool"},
    {
      "id": "placed", "op": "transform", "source": "block",
      "frame": {"origin": [12, 5, 0], "x": [0, 1, 0], "z": [0, 0, 1]}
    }
  ],
  "result": "placed"
}
```

The finished bore runs from `[10.5, 5, 4]` to `[10.5, 25, 4]` on its axis.
The volume is `1920 − 80π` mm³. The earlier `block` remains available in its
original position for subsequent operations.

Any feature can carry a `frame` name or an inline definition. Placement acts
on the result of the feature. For example, a Boolean first combines its
already placed operands, then applies its own frame. The `transform` operation
requires both a preceding `source` and a `frame`. Other features default to
identity placement.

Each definition requires exactly `origin`, `x` and `z`, each with three finite
coordinates. The origin can reference design parameters. Axis entries must be
literal numbers. The lengths of x and z must each be within 10⁻⁹ of one and
their absolute dot product must be at most 10⁻⁹. Larger deviations raise
`ModelError` with code `invalid_frame`. Small rounding errors are corrected
while preserving the direction of z. Frames cannot encode scaling, reflection
or a parent graph.

## Compose placements in Python

Use column vectors. In `A.compose(B)`, the child B acts first and the parent A
acts second. An axis-angle constructor takes a nonzero axis and a right-handed
angle in degrees. It normalizes the axis, rotates around the local origin and
then adds the supplied translation.

```python
from os_mech.frames import Frame

end = Frame(origin=(0, 1.5, 4), x=(0, 1, 0), z=(1, 0, 0))
placed = Frame.axis_angle((0, 0, 1), 90, origin=(12, 5, 0))
tool = placed.compose(end)
assert tool.direction((0, 0, 1)) == (0, 1, 0)
assert tool.point((0, 0, 20)) == (10.5, 25, 4)
assert tool.inverse().point((10.5, 25, 4)) == (0, 0, 20)
assert Frame.from_dict(tool.to_dict()) == tool
```

`Frame.identity()` leaves coordinates unchanged. Frame coordinates are immutable
tuples. Use `to_dict()` for a fresh inline JSON definition and `from_dict()`
to read a definition with resolved numbers. Allow for floating-point roundoff
when comparing arbitrary orientations.
