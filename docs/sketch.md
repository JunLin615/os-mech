# Planar constraint sketches

`solve_sketch` accepts an `os-mech/sketch/1` object. Lengths are in millimetres
and angles are in degrees. The solver uses Python arithmetic. Building a solid
from its output invokes the usual CAD backend.

This sketch anchors one corner, fixes the four edge directions and drives the
height from the width. Signed dimensions specify which side of the anchor to use.

```json
{
  "schema": "os-mech/sketch/1",
  "units": "mm",
  "parameters": {"width": 12, "height": {"op": "div", "args": ["$width", 2]}},
  "points": {"A": [0, 0], "B": [10, 1], "C": [11, 6], "D": [0, 5]},
  "lines": {"AB": ["A", "B"], "DA": ["D", "A"]},
  "constraints": [
    {"id": "origin", "kind": "fixed", "refs": ["A"]},
    {"id": "base", "kind": "horizontal", "refs": ["AB"]},
    {"id": "right", "kind": "vertical", "refs": ["B", "C"]},
    {"id": "top", "kind": "horizontal", "refs": ["C", "D"]},
    {"id": "left", "kind": "vertical", "refs": ["DA"]},
    {"id": "width", "kind": "distance_x", "refs": ["A", "B"], "value": "$width"},
    {"id": "height", "kind": "distance_y", "refs": ["A", "D"], "value": "$height"}
  ],
  "profile": ["A", "B", "C", "D"]
}
```

Load this JSON as `document`. With a width of 24 mm the profile encloses
288 mm². The resulting 3 mm extrusion contains 864 mm³.

```python
import math
from os_mech import build
from os_mech.sketch import solve_sketch

result = solve_sketch(document, overrides={"width": 24})
assert result["solved"] and result["dof"] == 0 and not result["ambiguous"]
assert result["rank"] == 8
part = build({
    "schema": "os-mech/design/1",
    "units": "mm",
    "features": [
        {"id": "plate", "op": "extrude", "profile": result["profile"], "z": 0, "height": 3}
    ],
    "result": "plate",
})
assert math.isclose(part.volume_mm3, 864)
```

## Geometry and constraints

`points` maps each point ID to an initial coordinate pair. Add optional directed
`lines` as pairs of point IDs and `circles` as objects such as
`{"bore":{"center":"O","radius":4}}`. All three maps share one namespace.
Each point adds two variables and each circle adds one variable for radius.
Lines refer to existing points. Initial numbers guide the solver. To keep
a location or radius fixed, add a constraint. Coordinates, radii and constraint
dimensions accept [parameter references](parameters.md).

Every constraint has its own `id`, a `kind` and an ordered array of entity
IDs in `refs`. In this table P and Q denote points, L and M lines, C and D
circles. Linear incidence and tangency use the infinite supporting line.

| Kind | Refs | Condition |
| --- | --- | --- |
| `fixed` | P | Pin both coordinates at their original values or an explicit `value` pair |
| `x`, `y` | P | Pin one coordinate at `value` |
| `coincident` | P, Q | Equal coordinates |
| `horizontal`, `vertical` | L or P, Q | Equal Y or equal X |
| `distance_x`, `distance_y` | P, Q | Signed component of Q − P equals `value` |
| `distance` | P, Q or P, L | Nonnegative separation equals `value`. Zero point separation constrains both coordinates |
| `length` | L | Positive line length equals `value` |
| `midpoint` | P, L | P lies halfway between the two endpoints |
| `point_on_line`, `point_on_circle` | P, L or P, C | P lies on the line or circumference |
| `distance_to_line` | P, L | Signed normal offset equals `value`, positive left of L |
| `parallel`, `perpendicular` | L, M | Relative angle is 0° or 90° modulo 180° |
| `angle` | L or L, M | Directed angle from +X to L or from L to M equals `value` modulo 360°, counterclockwise positive |
| `collinear` | L, M | Both endpoints of M lie on L |
| `equal` | L, M or C, D | Same length or same radius |
| `concentric` | C, D | Same centre |
| `radius`, `diameter` | C | Positive dimension equals `value` |
| `tangent` | L, C or C, L | Optional `side` selects `left`, `right` or `either` (default) for the centre |
| `tangent` | C, D | Default `mode` is `external`. With `internal`, C lies inside D |
| `symmetric` | P, Q, L | P and Q reflect across L |

An empty `constraints` array leaves every variable free. Unknown fields, malformed
values and dangling references raise `ModelError` with the offending path.

## Profiles

A requested `profile` becomes a numeric [native profile](profiles.md) for each
solution. Choose one of these forms.

* A polygon such as `["A","B","C"]` closes implicitly.
* A circle such as `{"circle":"bore"}` becomes two semicircular arcs.
* A chain such as
  `{"start":"A","segments":[{"arc":{"through":"T","to":"B"}},{"line":"A"}]}`
  uses point IDs throughout. Add `point_on_circle` constraints to control the
  three arc points from a centre and radius.

The solver rejects line lengths and circle radii at or below 10⁻⁹ mm, coincident
internally tangent circles, collapsed profiles and crossing polygon edges.
Arc intersections and solid validity still require the feature build. Retain the
sketch source to re-solve after an edit.

## Branches and local diagnostics

Two fixed pins at (0, 0) and (6, 0) and two links of length 5 give two isolated
positions for the third pin. Run both branches explicitly.

```python
report = solve_sketch({
    "schema": "os-mech/sketch/1", "units": "mm",
    "points": {"A": [0, 0], "B": [6, 0], "T": [3, 5]},
    "constraints": [
        {"id": "a", "kind": "fixed", "refs": ["A"]},
        {"id": "b", "kind": "fixed", "refs": ["B"]},
        {"id": "left", "kind": "distance", "refs": ["A", "T"], "value": 5},
        {"id": "right", "kind": "distance", "refs": ["B", "T"], "value": 5}
    ],
    "search_branches": False,
    "seeds": [{"points": {"T": [3, -5]}}],
})
assert report["ambiguous"] and report["dof"] == 0
assert [round(s["points"]["T"][1]) for s in report["solutions"]] == [4, -4]
```

The declared start is always first. Up to 32 additional `seeds` can replace a
subset of `points` and `radii` for individual attempts. By default a nonlinear
sketch can also try reflected and perturbed starts. Set `search_branches` to
`false` to disable these extra attempts. Roots within ten times the tolerance in
coordinate-space Euclidean distance are grouped together. The top-level geometry
is the first usable solution. Inspect `solutions` and `attempts` before selecting a
branch. Finding just one solution cannot establish global uniqueness.

The following controls and diagnostics also apply to [closed linkages](linkage.md).

* `tolerance` defaults to 10⁻⁷ in the native units of each scalar residual.
  `max_iterations` defaults to 80 per start and accepts 1 through 256. The dense
  solver accepts up to 256 scalar variables and 512 named constraints. It uses
  forward differentiation of the residuals, damped least squares, QR
  factorization and hard bounds.
* `status: "ok"` means a candidate met every scalar tolerance and geometry check.
  The local equality Jacobian gives `rank`, and `dof` is variable count minus
  rank. `movable` lists coordinates participating in infinitesimal motion.
  A positive count yields `diagnosis: "underconstrained"`. Singularities,
  extreme scales and hard stops can change the actual available motion.
* Each constraint records resolved references, residuals, units and the rank it
  added in input order. `dependent_equations` counts all dependent rows including
  partial dependencies. `redundant` lists satisfied groups that added zero rank
  to the solution. These are local linear diagnostics and can depend on ordering.
* `status: "fail"` reports a stationary estimate with remaining violations and
  dependent equations or active bounds. `conflicts` names the violated groups
  at this estimate. The set can include constraints that could be retained by
  relaxing others. It carries no global infeasibility or minimality guarantee.
* `status: "unknown"` covers exhaustion, numerical failures and unusable geometry.
  Unsuccessful solves report an `estimate` for diagnosis and omit usable geometry.
  In particular, `coordinate_precision` indicates that the remaining violations
  at a stationary point are comparable to floating-point coordinate spacing.
  Try local coordinates closer to the part.

### Interpreting rank

Fixing one corner of a 3–4–5 triangle leaves one rotation. Specifying the
right angle again or constraining an endpoint to its own line adds no
independent condition. A directed angle to the X axis fixes the rotation.
The project compiler rejects a profile with remaining degrees of freedom,
even when its initial coordinates satisfy every dimension.

The solver tracks the magnitude of derivative contributions before scaling.
This lets a tiny genuine gain survive while terms that cancel to roundoff
contribute zero. Components of one vector constraint share a scale and the
strongest independent component enters the basis first. Near a nonlinear
singularity a displacement can change a residual only to second order.
For these systems the solver treats a relative projected derivative below
about 1.2 × 10⁻⁷ as dependent. Affine systems use a tighter threshold tied to
machine precision and variable count. The resulting rank is a local numerical
estimate. A direction free to first order can still be blocked by curvature.
