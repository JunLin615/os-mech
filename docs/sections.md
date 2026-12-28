# Sections and material intervals

A section measures the intersection of a solid and a workplane. A material probe
measures every complete solid interval on a finite line segment. Both return JSON
data with the resolved `design_id`.

```python
from os_mech import Frame, build, example
from os_mech.sections import material_intervals, section

design = example("sleeve.json")
part = build(design)
cut = section(part, Frame(origin=(0, 0, 3)))
assert cut["status"] == "ok"
print(cut["area_mm2"])  # About 388.772 mm²

probe = material_intervals(part, [-20, 0, 3], [20, 0, 3])
assert probe["status"] == "ok"
print([span["thickness_mm"] for span in probe["intervals"]])  # [4.5, 4.5]
```

At this height the sleeve has radius 16 mm outside and 11.5 mm inside. The area is
π × (16² − 11.5²) mm². The bore separates two 4.5 mm walls.

## Reading a section

`section(part, frame, *, deflection_mm=0.02)` accepts a [Frame](frames.md) or a
literal frame object. Its local XY plane at Z = 0 defines the cut. Output schema
`os-mech/section/1` includes the frame and the requested positive sampling deflection.

- `regions` contains the resulting planar faces. Each record has net `area_mm2`,
  `perimeter_mm`, `centroid_mm` and boundary `loops`. The centroid can lie in a hole.
- Each loop has `role` equal to `outer` or `hole`, its own `perimeter_mm` and ordered
  `curves`. Total perimeter counts all boundaries including holes. The kernel integrates
  the BRep faces and curves independently of the sampling request.
- Each curve gives its `type`, `length_mm`, oriented `start_mm` and `end_mm` and optional
  `samples_mm`. Circular and elliptical arcs include `center_mm` and either `radius_mm`
  or `major_radius_mm` and `minor_radius_mm`. All section points use local XY pairs.
  To obtain a world point, apply `frame.point((x, y, 0))`.

For line segments the two endpoints suffice. For circles and ellipses, the chord
error is bounded by the larger radius times the squared angular step divided by
eight. For Bézier and B-spline curves, subdivision continues until each positive-weight
Bézier control polygon lies within the requested distance of its finite chord.
These bounds apply to the computed section curves, subject to numerical precision.
There is a shared budget of 65,536 sample points and subdivision operations, and
subdivision stops at depth 24. Unsupported curves, failed sampling or an exhausted
budget yield `samples_mm: null` for that curve. A consumer requiring a complete
polyline should check every curve.

## Reading a probe

`material_intervals(part, start, end)` accepts two different world XYZ points in mm.
Both must lie outside material. An endpoint can lie in a clear cavity or bore. Output
schema `os-mech/material-intervals/1` includes the points, total `length_mm` and an
ordered `intervals` list. Each interval contains the following measurements.

| Fields | Meaning |
| --- | --- |
| `start_mm`, `end_mm` | Distances from the first endpoint along the segment |
| `entry_mm`, `exit_mm` | World XYZ points at the boundary crossings |
| `thickness_mm` | Distance traversed inside this particular material interval |

The kernel checks alternating entry and exit hits against the segment clipped to
the solid and classifies the midpoint of every material interval and gap. For a
short probe far from the world origin it computes intersections near the segment
midpoint to reduce round-off. Reported points stay in world coordinates, and the
precision checks still use the original endpoints and segment length. A smooth
parameter seam on a cylinder can be crossed. A transverse probe measures thickness
along its direction. An oblique path can exceed the normal wall thickness. A rule
about the minimum on this probe cannot establish a global minimum over the part.

## Handling uncertainty

Both operations return `ok` for usable measurements and `empty` for a disjoint
query. Empty sections have zero area and perimeter. Empty probes cannot establish
a passing wall thickness. A result of `unknown` includes a diagnostic `reason` and
`error`, with no partial regions or intervals. Unknown sections have null totals.
Malformed inputs raise `ModelError`.

Use transverse cuts away from coincident faces and tangencies. The queries use
a 0.000001 mm contact guard. Unresolved contacts, a probe ending in material or
on its boundary, an ambiguous edge hit, crossings closer than twice the guard,
insufficient coordinate precision and failed native measurements can all give
`unknown`. This guard is a numerical convention for these queries.

The cutter tests for coincidence with planar supports and for grazing
cylinders, spheres, cones and tori, including internal cavities. A surviving
outer loop alone cannot establish that the kernel recovered every tiny inner
loop. For general freeform surfaces, avoid cuts near tangencies. A
[wall limit](rules.md) compares complete intervals along a specified segment.
