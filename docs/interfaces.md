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

## Distinguish trims on a common support

Two ears of a fork can share an axis, radius and wall orientation. If the
first hole spans Z = 0 to 2 mm and the second spans Z = 8 to 10 mm, assign
one range inside each wall. Two rails on the same plane can likewise be
named by a point inside each top face. These are design `datums` entries.

```json
{
  "lower": {
    "type": "cylinder", "axis": [0, 0, 1], "point": [0, 0, 0],
    "radius": 2, "side": "inner", "axial_range_mm": [0.25, 1.75]
  },
  "upper": {
    "type": "cylinder", "axis": [0, 0, 1], "point": [0, 0, 0],
    "radius": 2, "side": "inner", "axial_range_mm": [8.25, 9.75]
  },
  "west": {
    "type": "plane", "normal": [0, 0, 1], "point": [0, 0, 2],
    "interior_point_mm": [-3, 0, 2]
  },
  "east": {
    "type": "plane", "normal": [0, 0, 1], "point": [0, 0, 2],
    "interior_point_mm": [3, 0, 2]
  }
}
```

Both optional fields accept parameter references. Use the part's own
coordinates before assembly placement. They are valid only in design datums.
Keep the independent `expect` and `surface_points` criteria below unchanged.

- `axial_range_mm` gives two strictly increasing signed distances from
  `point` along the specified unit `axis`. Reversing the axis converts
  `[lo, hi]` to `[-hi, -lo]` for the same band. The engine measures the
  trimmed face in this axis frame and verifies both extremes with closest
  points from planes beyond the face. This accounts for oblique end cuts.
  A common endpoint alone gives no overlap. More than one positive overlap
  stays `ambiguous`, including walls split around their circumference.
  A sole candidate must cover the requested interval within 10⁻⁷ mm.
  Insufficient measurement precision or overlap too small to resolve
  yields `unknown`. A gap or an uncovered interval yields `not_found`.
  Axial span alone cannot establish an uninterrupted bore. Check engagement
  with independent witnesses at the axial and angular positions of interest.
- `interior_point_mm` gives a separate XYZ position on the plane, within
  10⁻⁷ mm of the measured support. Its projection must lie strictly inside
  the trimmed face. An opening excludes that point. A point on a trim
  boundary yields `unknown`. Multiple matching interiors remain ambiguous.

For a completed query, `trim_measurements` records all analytic matches before
filtering. Each has `bounds_mm`. Cylinders provide `axial_span_mm` and
two part-space `axial_endpoints_mm` that realize its limits. Plane records
bind `plane_distance_mm` and `interior` to the requested `sample_point_mm`.
A selected plane also records `closest_point_mm` on the finite face.
These witnesses allow the parent process to check which query the worker
measured, even for a point inside a face's bounding box but over a hole.
The `candidates` list contains the
surviving faces. A selection never depends on the order of the list.

In an assembly audit, a `seats` mate can assign separate planes to its
world-space `stations_mm`. For example, use
`"left": {"instance":"tray","station_datums":["west","east"]}` with
`"right": {"instance":"bar","datum":"sole"}`. Each `land_checks` row gives
the ordinary mate result at that station. The two names must resolve to
distinct coplanar trims and each station must project inside both assigned
faces. See [seating a bridge](guided-motion.md#seat-a-bridge-on-separate-rails)
for the corresponding path check.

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
