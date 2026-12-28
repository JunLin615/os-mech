# Inward shells, fillets and chamfers

Each operation takes the solid named by an earlier feature's `id` as its
`source`. Describe landmarks in that solid's current coordinates. An optional
[frame](frames.md) places the result after finishing. The builder works on a
copy so the source can also feed another feature.

## A case with a rounded rim

This 40 × 28 × 16 mm stock gets four vertical R4 rounds, then an opening
at the top. The 2 mm inward offset produces a 2 mm floor and R2 inner corners.

```json
{
  "schema": "os-mech/design/1",
  "units": "mm",
  "parameters": {"wall": 2},
  "features": [
    {"id": "stock", "op": "box", "origin": [0, 0, 0], "size": [40, 28, 16]},
    {
      "id": "rounded", "op": "fillet", "source": "stock", "radius": 4,
      "edges": [[0, 0, 8], [0, 28, 8], [40, 0, 8], [40, 28, 8]]
    },
    {
      "id": "case", "op": "shell", "source": "rounded", "thickness": "$wall",
      "openings": [{"type": "plane", "normal": [0, 0, 1], "point": [20, 14, 16]}]
    }
  ],
  "result": "case"
}
```

At wall thicknesses 2 and 3 mm the volumes are about 5652.319 and 7987.407 mm³.
At 4 mm the inner radius would collapse and `case` fails with `shell_thickness`.
Operation order matters. Opening the square box first, then rounding only the
four outside edges, leaves square inside corners.

## Select the opening

`openings` contains one or more [plane selectors](interfaces.md). Each must
match exactly one physical face of the source. A split plane is ambiguous.
Naming the same face twice also fails. Positive `thickness` gives the inward
offset in mm. The closing faces leave openings in the resulting solid.

The engine measures the removed material separately. It checks for a decrease
in volume, rejects material outside the stock and compares the cavity volume
with the volume change. Each opening must meet the cavity over a positive area,
and each removed component must reach an opening. The minimum distance from
each retained source face to the cavity must match the requested thickness
within 10⁻⁶ mm. A valid-looking solid with a closed top fails these checks.

The offset tolerance is 10⁻⁶ mm. Both the thickness and the remaining radius of
each outer cylindrical face must exceed it. Offsets that consume a small face,
collapse an interior curve, intersect themselves or leave an unverifiable
cavity can fail. The distance checks concern retained faces of the current
operation. Check critical material sections again after later edits.

## Select the edges

`fillet` takes a positive constant `radius` in mm. For a symmetric chamfer
use a positive `distance` along the adjacent faces. For example, this feature
bevels one vertical edge of the original stock.

```json
{
  "id": "bevel", "op": "chamfer", "source": "stock",
  "distance": 1, "edges": [[0, 0, 8]]
}
```

`edges` is a nonempty list of XYZ points. Choose a point within 10⁻⁷ mm of
exactly one edge, farther than 10⁻⁷ mm from its vertices. Coordinates and
dimensions can refer to design parameters. The same physical edge can occur
twice in adjacent faces, so the search counts each topological edge once.

Missing, ambiguous and repeated selections give `edge_not_found`,
`ambiguous_edge` and `duplicate_edge`. A point at a vertex is ambiguous,
including the closing vertex of a circular edge. If a tangent chain would
extend a finish beyond the listed edges, `implicit_contour` identifies the
triggering selection. To finish the entire chain, specify a point on each
edge, including the arcs. The engine checks that the kernel generated geometry
for each requested edge and that each point moved off the final boundary.
