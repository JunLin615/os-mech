# Advanced solid construction

All features use [design documents](protocol.md) in millimetres. They return one
solid and accept an optional [frame](frames.md). The kernel applies the frame to
the finished local result. For an edit, locate the target in the coordinates of
the existing source. A frame on the edit moves the whole edited solid.

The examples below run in order in one Python session. The dictionaries work
unchanged as JSON feature data. As elsewhere, a numeric dimension or pole
coordinate can refer to a design parameter such as `"$pitch"`.

Spline weights can concentrate most of the physical length in a fraction of a
parameter interval. Spline lengths and trimmed face areas use adaptive integration
over the actual curves and surfaces, including inner boundaries. Volumes on these
supports use the kernel's adaptive Gauss–Kronrod rule with knot spans. Inspection,
reference signatures and import diagnostics use the same measurements. Error
estimates are numerical. An exhausted integration budget or unresolved integral
can return `integration_failed`. Changing weights can change shape, except for
special reparameterizations such as [these test cases](../tests/test_geometric_measures.py).

```python
import math
from os_mech import advanced, build

def part(*features):
    return build({
        "schema": "os-mech/design/1", "units": "mm",
        "features": list(features), "result": features[-1]["id"],
    })
```

## Screw motion, springs and grooves

`helix` sweeps a circular disk of radius `wire_radius` normal to the
centerline. `radius` measures from the axis to the **center** of the wire.
The start is at `[radius, 0, 0]`. `pitch` is rise per revolution along +Z.
`turns` accepts positive fractions up to 128. The default `hand` is
`"right"` and rotates from +X towards +Y. Use `"left"` for the opposite
rotation with the same positive rise.

```python
spring = {
    "id": "coil", "op": "helix", "radius": 8, "wire_radius": 0.8,
    "pitch": 4, "turns": 2.25, "hand": "right",
}
coil = part(spring)
center = advanced.helix_point(8, 4, 0.25)  # approximately [0, 8, 1]
assert math.isclose(coil.volume_mm3, math.pi * 0.8**2 * 2.25 * math.hypot(16*math.pi, 4))
```

`thread` moves a [polygon or line/arc chain](profiles.md) in the rotating
meridional plane. Give each point as **absolute** `[radius, z]` at the
start. The entire section must stay clear of the axis and its axial span must
be smaller than the pitch. This gives a single-start ridge or cutter with
flat end sections. There is no implicit stock, end relief, lead-in, thread
standard or fit allowance.

```python
stock = {"id": "stock", "op": "cylinder", "origin": [0, 0, -1], "radius": 5, "height": 10}
ridge = {
    "id": "tool", "op": "thread", "pitch": 2, "turns": 4,
    "profile": [[4.8, -0.6], [5.6, -0.15], [5.6, 0.15], [4.8, 0.6]],
}
outside = part(stock, ridge, {"id": "male", "op": "fuse", "left": "stock", "right": "tool"})
groove = part(stock, ridge, {"id": "slot", "op": "cut", "left": "stock", "right": "tool"})
assert outside.volume_mm3 > part(stock).volume_mm3 > groove.volume_mm3
```

The centerline query uses trigonometry directly. B-rep screw surfaces use
degree-13 Hermite interpolation of rotation, with exact linear rise. Each
span has at most a quarter turn. For maximum radius R and angular span h
in radians, the interpolation bound per coordinate is
`R (|h|/2)^14 / 14!`. The builder targets 1e-9 mm before floating-point,
knot reduction and sewing errors. It restores six derivatives of continuity
at internal knots within 1e-9 mm and builds separate patches of at most
two turns. The builder checks volume against wire area times path length
or, for a thread, profile area times centroid radius times swept angle.
Subsequent Booleans introduce their own tolerances.

For more than half a turn the spring clearance check uses the conservative
lower bound `pitch / hypot(1, pitch/(4*radius))` on centerline separation
from returning portions. A tightly wound or touching coil can be rejected.
The wire radius must also be strictly smaller than the centerline radius.
The end caps lie in the normal planes. A spring's axial extent therefore
exceeds its centerline rise.

## B-splines and NURBS

Curves have `degree` and `poles`, with optional `knots` and `weights`.
A pole has two coordinates for a sketch and three for a spatial path.
Surfaces have `u_degree`, `v_degree` and a rectangular grid of 3D `poles`
indexed by `[u][v]`. Optional `u_knots` and `v_knots` address each direction
separately. A surface weight grid has exactly the shape of the pole grid.

- Use degree 1 through 25 and at least degree + 1 poles per direction.
- The default knot sequence is uniform, clamped at both ends, on [0, 1].
  To choose another domain, supply the **full** nondecreasing sequence of
  length `pole_count + degree + 1`. Repeat each end exactly degree + 1
  times and interior values at most degree times. Distinct knots must be
  numerically separated by more than 1e-12 of the domain and one ULP.
- Weights default to 1. For rational geometry supply one positive weight
  per pole in the range 1e-9 to 1e9. A common scale leaves the geometry
  unchanged.
- `curve_point(curve, t, params=None)` and
  `surface_point(surface, u, v, params=None)` evaluate homogeneous de Boor
  recursions on the original knot domain. They reject extrapolation and
  return local coordinates as plain lists. A surface query evaluates the
  underlying support independently of trimming.

```python
q = math.sqrt(0.5)
arc = {"degree": 2, "poles": [[10, 0], [10, 10], [0, 10]], "weights": [1, q, 1]}
assert math.isclose(advanced.curve_point(arc, 0.5)[0], 10*q)
radial = {"degree": 1, "poles": [[0, 10], [0, 0]]}
sector = part({"id": "sector", "op": "spline_extrude", "z": 0, "height": 3,
               "curves": [arc, radial]})
path = {**arc, "poles": [[x, y, 0] for x, y in arc["poles"]]}
pipe = part({"id": "bend", "op": "spline_sweep", "path": path, "radius": 1})
assert math.isclose(pipe.volume_mm3, 5*math.pi**2, rel_tol=1e-7)
```

`spline_extrude` joins ordered 2D curves at matching endpoints and closes
the last gap by a line. `height` is positive along +Z. `spline_sweep`
transports a circular disk along an open regular C1 path in 3D. The initial
plane is normal to the path. The builder bounds curvature and total turning
on Bézier subarcs and compares control boxes for returning portions.
Unresolved near contacts and excessive curvature fail. The corrected
Frenet sweep must have a reported surface error at most 1e-7 mm and a
volume consistent with the integrated path length.

## Guided loft

Each rail follows one vertex from bottom to top. Provide at least three
3D B-splines in cyclic order. All rails must share a degree, knots, weights
and the same strictly increasing sequence of Z pole coordinates. Their X
and Y coordinates can vary independently. For example, these four rails
produce a wider and deeper middle section.

```python
corners = [(-1, -1), (-1, 1), (1, 1), (1, -1)]
rails = [
    {"degree": 2, "poles": [[x, y, 0], [1.5*x, 2*y, 5], [x, y, 10]]}
    for x, y in corners
]
loft = part({"id": "duct", "op": "guided_loft", "rails": rails})
assert math.isclose(loft.volume_mm3, 40*(1 + 3/6 + 2/30))
```

The side surfaces interpolate linearly between adjacent rails at a common
parameter. Their boundary curves follow the supplied rails exactly. The
two caps are planar. Section polygons must remain strictly convex. The
validator bounds the signed areas of each edge against every other vertex
using nonnegative basis products. A failed bound rejects the feature, even
when a highly twisted loft might still be feasible.

## Trim, sew and thicken surfaces

`surface_thicken` builds a solid from one B-spline or NURBS support.
A positive `thickness` follows the normalized cross product of the U and V
derivatives. A negative value reverses the offset. The original face remains
one boundary. The next example uses a rational quarter cylinder with a
trim at 45 degrees and half the height.

```python
skin = {
    "u_degree": 2, "v_degree": 1,
    "poles": [[[x, y, 0], [x, y, 5]] for x, y in arc["poles"]],
    "weights": [[1, 1], [q, q], [1, 1]],
}
assert math.isclose(advanced.surface_point(skin, 0.5, 0.5)[2], 2.5)
wall = part({"id": "panel", "op": "surface_thicken", "surface": skin,
             "thickness": 1, "trim": [[0, 0], [0.5, 0], [0.5, 0.5], [0, 0.5]]})
assert math.isclose(wall.volume_mm3, 5*math.pi*(11**2 - 10**2)/16, rel_tol=1e-7)
```

Omit `trim` for the full surface. A trim can be one polygon of UV pairs
with implicit closure, a UV circle with `center` and `radius`, or an
object with an `outer` loop and a nonempty array of `holes`. Each loop may
be a polygon or a circle. Supply simple, separate boundaries within the
knot domain. Holes must be strictly inside the outer loop. **All trim
coordinates and radii are parametric.** A UV circle on a curved or stretched
surface may have a noncircular shape in space. The exact parameter-space
curves stay on the face. OCCT fits their spatial edges with a 1e-8 mm
target tolerance.

```python
plane = {"u_degree": 1, "v_degree": 1,
         "poles": [[[0, 0, 0], [0, 10, 0]], [[10, 0, 0], [10, 10, 0]]]}
trim = {"outer": {"center": [0.5, 0.5], "radius": 0.4},
        "holes": [{"center": [0.5, 0.5], "radius": 0.2}]}
ring = part({"id": "washer", "op": "surface_thicken", "surface": plane,
             "trim": trim, "thickness": 1})
assert math.isclose(ring.volume_mm3, 12*math.pi, rel_tol=1e-7)
```

`sew` takes patches that already bound one closed solid. A patch is either
a `surface` with optional `trim` or a planar 3D `polygon`. The same UV
rules apply. Face order and winding can differ. The builder requires all
faces to survive and all boundaries to join in one orientable shell with
a 1e-7 mm sewing tolerance. It rejects open seams, disjoint shells and
nonmanifold edges. The roof below has a central rise of 1 mm.

```python
roof = {"u_degree": 2, "v_degree": 2, "poles": [
    [[5*i, 5*j, 6 if i == j == 1 else 2] for j in range(3)] for i in range(3)
]}
base = [[0, 0], [10, 0], [10, 10], [0, 10]]
patches = [{"surface": roof}, {"polygon": [[*p, 0] for p in base]}]
for i, p in enumerate(base):
    previous = base[i-1]
    patches.append({"polygon": [[*p, 0], [*p, 2], [*previous, 2], [*previous, 0]]})
cover = part({"id": "cover", "op": "sew", "patches": patches})
assert math.isclose(cover.volume_mm3, 200 + 400/9)
```

Surface solids require regular supports. Thickening also requires C1
continuity. A conservative Bézier subdivision check bounds the surface
Jacobian and tests positive definiteness of `I − thickness × II` using
the first and second fundamental forms. The check covers the entire
untrimmed support and rejects unresolved bounds after 16 binary splits.
It can reject valid cases, including supports with a singularity outside
the selected trim. The builder checks the generated normal offset at
knot and midpoint witnesses. These are local checks. As with other swept
parts, OCCT's global validity checks do not establish a mathematical proof
of freedom from every possible self-intersection.

## Draft, solid offset and local deformation

Use [physical face selectors](interfaces.md) on an existing `source`.
Each selector must identify exactly one face. All three edits isolate
the source before changing topology.

```python
block = {"id": "block", "op": "box", "origin": [0, 0, 0], "size": [10, 15, 8]}
base_plane = {"type": "plane", "normal": [0, 0, 1], "point": [0, 0, 0]}
right = {"type": "plane", "normal": [1, 0, 0], "point": [10, 0, 0]}
taper = part(block, {"id": "taper", "op": "draft", "source": "block",
                     "faces": [right], "neutral": base_plane, "angle_deg": 6})
grown = part(block, {"id": "grown", "op": "offset", "source": "block",
                     "join": "intersection", "distance": 1})
top = {**base_plane, "point": [0, 0, 8]}
raised = part(block, {"id": "pad", "op": "deform", "source": "block",
                      "face": top, "center": [5, 7, 8], "x": [1, 0, 0],
                      "size": [4, 6], "height": 2})
assert math.isclose(raised.volume_mm3, 1200 + 2*4*6*(8/15)**2)
```

- `draft` uses the normal of the supplied `neutral` plane as the pull
  direction. The plane need not coincide with a face. Select planar walls
  parallel to the pull direction or cylinders with a parallel axis.
  On the positive side of the plane a positive `angle_deg` removes material.
  A negative angle adds it. Use a nonzero magnitude below 90 degrees.
  Implicit propagation onto unlisted tangent faces fails.
- `offset` uses a positive `distance` to grow the whole solid and a negative
  one to shrink it. Magnitude must exceed 1e-6 mm. The default `"round"`
  join rolls around exposed edges. `"intersection"` intersects extended
  parallel faces. Supports must be C1. Every input face needs one
  corresponding offset face at the requested distance. The two volumes
  must change in the expected direction and one must contain the other.
  A disappearing face or bore can cause rejection.
- `deform` replaces a rectangular portion of a plane. Give a unit vector
  `x` in that plane. Local Y is the outward normal crossed with X.
  `size` gives both full lengths. A positive `height` raises the center
  along the outward normal, and a negative one forms a dent. On the unit
  square the normal displacement is
  `height × 16u²(1−u)² × 16v²(1−v)²`. It vanishes with its first
  derivatives at every edge. The entire footprint must clear cutouts and
  free edges, and its full height envelope must clear all other faces.

## Bent sheet and flat pattern

`sheet_metal` models a constant-width strip with parallel bend axes and
optional through holes on straight legs. The first leg starts along +X,
width runs along +Y, and the starting lower face is at Z = 0. Positive
bends turn the tangent from +X towards +Z. The signed change in tangent
direction must have magnitude above 0 and at most 180 degrees.

```python
sheet = {
    "id": "bracket", "op": "sheet_metal", "width": 20, "thickness": 1,
    "lengths": [20, 12, 14], "k_factor": 0.4,
    "bends": [{"angle_deg": 90, "inside_radius": 2},
              {"angle_deg": -90, "inside_radius": 3, "k_factor": 0.25}],
    "holes": [{"leg": 1, "center": [6, 15], "radius": 2}],
}
formed = part(sheet)
blank = part({**sheet, "state": "flat"})
layout = advanced.flat_pattern(sheet)
assert math.isclose(layout["length_mm"], 46 + math.pi/2 * (2.4 + 3.25))
assert math.isclose(blank.volume_mm3, 20*layout["length_mm"] - 4*math.pi)
```

Supply straight **tangent-to-tangent** lengths, with one bend between each
pair of legs. Radii are positive inside radii. The required `k_factor` in
[0, 1] locates the neutral axis as a fraction of thickness from the inside.
Each bend may override it. For each bend the developed allowance is
`abs(angle_rad) × (inside_radius + k_factor × thickness)`.
The geometric volume of the formed strip uses the mid-thickness radius.
K values other than 0.5 can therefore produce distinct formed and blank
volumes in this nominal constant-thickness model.

Hole legs are zero-based. A hole's `center` gives distance from that leg's
start tangent and distance across the width, in mm. Punches must clear
each other, tangent lines and free edges. Both `state: "formed"` (default)
and `state: "flat"` check the folded geometry before returning a solid.
The pure helper `flat_pattern(feature, params=None)` computes layout from
the feature dimensions in blank coordinates independently of placement.
It returns `os-mech/flat-pattern/1` with an outline, hole centers and
radii, and each bend's start, center, end, allowance, angle, radius and
K factor. Build the solid as well to check fold collisions.

The sheet model excludes reliefs, material stretch simulation, springback,
tool access and flattening an arbitrary imported solid. Choose the K factor
from the intended material and tooling. These calculations alone cannot
qualify a part for production.
