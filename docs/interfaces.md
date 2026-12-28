# Physical mounting interfaces

Add a `datums` object to a [design](protocol.md). Each name describes a plane or
cylinder on the final solid in world coordinates. The following fragment fits the
[plate](../examples/plate.json) with its original 11 mm bore.

```json
{
  "datums": {
    "seat": {"type": "plane", "normal": [0, 0, -1], "point": [0, 0, 0]},
    "bore": {
      "type": "cylinder", "axis": [0, 0, 1], "point": [0, 0, 0],
      "radius": "$bore", "side": "inner"
    }
  }
}
```

The plane's `normal` points out of the solid. Its `point` lies anywhere on the
infinite plane, even in the opening above. A cylinder's `point` lies on the axis.
Either axis direction describes the same line. The outward surface normal points
toward the axis on an `inner` wall and away on an `outer` wall. Unit vectors are
literal XYZ triples with length within 10⁻⁹ of one. A design can use parameter
references in point coordinates and the positive radius.

## Keep the criteria independent

The design identifies the features of interest. The requirements fix their
acceptable positions, orientations and dimensions with numeric literals.
For example, the two checks below constrain translation along all three axes.
Moving the design and changing its selectors to follow the move still fails.

```json
{
  "schema": "os-mech/requirements/1",
  "units": "mm",
  "checks": [
    {
      "id": "mount", "kind": "interface", "datum": "seat",
      "expect": {"type": "plane", "normal": [0, 0, -1], "point": [0, 0, 0]},
      "tolerance_mm": 0.0001, "tolerance_deg": 0.001,
      "surface_points": [[-20, 0, 0], [20, 0, 0]]
    },
    {
      "id": "locate", "kind": "interface", "datum": "bore",
      "expect": {
        "type": "cylinder", "axis": [0, 0, 1], "point": [0, 0, 0],
        "radius": 11, "side": "inner"
      },
      "tolerance_mm": 0.0001, "tolerance_deg": 0.001,
      "surface_points": [[11, 0, 1], [0, 11, 5]]
    }
  ]
}
```

The engine first compares the design selector with every analytic face of the
requested type on the final solid. Binding uses fixed limits of 10⁻⁷ mm and 10⁻⁷
degrees. A wider acceptance tolerance cannot expand that search. The report's
`datums` entry lists each selector, its status and all matching candidates.
An optional check then compares the **measured face** to `expect`.

| Datum status | Interface verdict | Meaning |
| --- | --- | --- |
| `missing` (check only) | `fail` | The requested name is absent |
| `not_found` | `fail` | No matching support remains |
| `ambiguous` | `unknown` | Multiple faces match, including after a split |
| `unknown` | `unknown` | A geometry query failed |
| `resolved` | Measured below | Exactly one face matches |

A resolved check requires the same surface type and cylinder side. The following
errors must each be at or below the corresponding tolerance. Length tolerance is
nonnegative. Angle tolerance ranges from 0 to 180 degrees. The comparison allows
rounding slack of `min(1e-9, limit × 1e-11)` in the quantity's units, including
for trimmed witness distances. Zero tolerance allows no slack.

- `offset_mm` is the distance from the expected point to the actual plane or
  cylinder axis. For a tilted support this measures position at the stated anchor.
- `angle_deg` compares outward normals for planes and takes the smaller angle
  between the two possible axis directions for cylinders.
- `radius_error_mm` is the absolute radius difference for a cylinder.
- Optional `surface_points` is a nonempty list of world XYZ locations. After
  support checks pass, `surface_distances_mm` gives the minimum 3D distance from
  each location to the trimmed face, including its boundary. Points in holes or
  past the end of a bore can fail here. Points never break a tie between faces.

The check records `datum_status`, a reason and, when available, `actual` face
measurements. Candidate metadata includes area in mm², surface centroid in mm
and axis-aligned `bounds_mm` with XYZ `min` and `max`. The support origin and
centroid can both lie outside the trimmed face. Face order has no identity
across edits. Other surface types can appear in geometry inspection but cannot
serve as these datums.

The checks describe nominal geometry at kernel precision. A single plane allows
in-plane translation, and a cylinder allows axial translation. A coaxial plane
and bore can still leave rotation about the axis unconstrained. Use an additional
off-axis bore to register that rotation. Point checks establish only the sampled
locations. Full-area contact, uninterrupted bore coverage and manufacturing
tolerances need separate criteria.
