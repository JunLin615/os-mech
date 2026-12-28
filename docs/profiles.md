# Circular arcs, lofts and sweeps

An [OS Mech design](protocol.md) can use a polygon or a chain of straight
lines and circular arcs as a profile. Each profile describes one simple
planar boundary. Use a separate cut feature for a hole. The feature's
[frame](frames.md) places the finished solid.

## A straight run and a quarter bend

The profile below has two straight sides and two semicircular ends of radius
2 mm. Its area is `16 + 4π` mm². The spine starts along +Z and turns toward
+X on a radius of 12 mm. With the declared straight length, the nominal volume
is `(16 + 4π)(16 + 6π)` mm³, about 995.52533 mm³.

```json
{
  "schema": "os-mech/design/1",
  "units": "mm",
  "parameters": {"entry_z": -16},
  "features": [
    {
      "id": "bend",
      "op": "sweep",
      "profile": {
        "start": [-2, -2],
        "segments": [
          {"line": [2, -2]},
          {"arc": {"through": [4, 0], "to": [2, 2]}},
          {"line": [-2, 2]},
          {"arc": {"through": [-4, 0], "to": [-2, -2]}}
        ]
      },
      "path": {
        "start": [0, 0, "$entry_z"],
        "segments": [
          {"line": [0, 0, 0]},
          {"arc": {"through": [4.8, 0, 9.6], "to": [12, 0, 12]}}
        ]
      }
    }
  ],
  "result": "bend"
}
```

Each segment starts at the preceding endpoint. A `line` gives the next
endpoint. An `arc` gives a point on the chosen arc followed by its endpoint.
The through point can select a major arc and need not lie halfway along it.
The three points must be distinct and noncollinear. Use two or more arcs for
a full circle. Coordinates can use declared parameters. In the example,
changing `entry_z` to another negative value changes the straight length
and leaves the bend in place.

Profiles close with a straight line when the last endpoint differs from the
start. Repeated vertices, collapsed edges and self-intersections are rejected.
`extrude` uses XY coordinates at the specified `z` and a positive `height`.
`revolve` uses pairs of radius and Z and makes a full turn about local Z.
The entire curve must stay at nonnegative radius. For example, this feature
revolves a semicircle and its implicit closing diameter into a sphere.

```json
{
  "id": "ball",
  "op": "revolve",
  "profile": {
    "start": [0, -2],
    "segments": [{"arc": {"through": [2, 0], "to": [0, 2]}}]
  }
}
```

## Loft correspondence

A loft joins at least two closed sections in parallel XY planes, in strictly
increasing Z order. Each section supplies its own coordinates in the common
feature frame. This ruled transition has volume `140` mm³.

```json
{
  "id": "transition",
  "op": "loft",
  "ruled": true,
  "sections": [
    {"z": 0, "profile": [[-2, -1], [2, -1], [2, 1], [-2, 1]]},
    {"z": 7.5, "profile": [[-4, -2], [4, -2], [4, 2], [-4, 2]]}
  ]
}
```

The Boolean `ruled` is required. Set it to `true` for straight generators
between successive sections. Set it to `false` for OCCT smooth interpolation,
which can change the shape and volume between three or more sections.
OCCT's compatibility check aligns origins and winding to avoid unintended
twists and may subdivide edges to match sections. The first listed vertex
is not a prescribed seam. If a specific correspondence matters, check the
intermediate sections independently.

## Sweep convention and checks

The path is an open three-dimensional chain. Its initial tangent must be
positive Z. Each junction must share a tangent in the same direction
within 10⁻⁷ radians. A corner or a reversal fails the operation. Supply
a tangent circular bend for a turn and use a frame for another starting
orientation.

The XY profile is relative to the path start. It retains its specified
offset. A bend transports the section around the bend's axis. The builder
uses a corrected Frenet pipe and rejects a profile reaching the local bend
axis, since part of the sweep would stop or fold back. Segment joins,
coincident points and proximity to a bend axis use OCCT's linear confusion
tolerance (10⁻⁷ mm in the pinned kernel).

As a consistency check, the engine multiplies profile area by centroid travel.
On each circular segment that travel is `(radius − offset) × angle`, where
offset is the signed distance of the centroid toward the centre of curvature
and angle is in radians. The computed solid volume must agree within the larger
of 10⁻⁶ mm³ and 10⁻⁷ relative error. The common kernel also checks the placed
solid for validity and self-intersections. These numerical checks do not
certify manufacturing accuracy.
