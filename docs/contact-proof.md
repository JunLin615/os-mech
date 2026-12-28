# Evidence for nominal contact

Use `contacts` in an [assembly audit](audit.md) to allow a named pair to touch
at rest. This sets the pair's minimum to zero in the audit's static screen
and in its `paths` sweep. A moving pair still needs [path coverage](motion.md).
An allowance alone cannot authorize a touching sample during motion.
Separate [requirements](protocol.md) of kind `clearance` or `path`
retain their own minimum.

An empty solid intersection can coexist with shared material. Two slightly
crossing curved faces may produce an intersection curve without a closed
intersection solid. In that case the Boolean volume alone cannot establish
contact. OS Mech rechecks the placed solids when the Boolean returns no
volume and the measured gap is at most the 0.000001 mm contact guard.

## Reading a check

| Observation | Ordinary zero minimum | With explicit static contact |
| --- | --- | --- |
| Positive Boolean volume | `fail` | `fail` |
| Strict interior point in both solids | `fail` | `fail` |
| Gap above the guard with adequate pose precision | `pass` | `pass` |
| Near contact with verified support | `unknown` | `pass` |
| Near contact with insufficient evidence | `unknown` | `unknown` |

A rechecked measurement includes `contact_evidence`. Its `method` identifies
the evidence available for this pair at this pose.

- `common_interior` records a `point_mm` classified strictly inside each
  original solid. The two `boundary_distances_mm` are distances to the
  nearest shell of each body, in input order. Each exceeds `guard_mm`, the
  larger of the contact guard and the input topology tolerances. Assembly
  measurements also check that placement noise cannot exhaust either margin.
  The failure reason is `common_interior`. The raw `interference_mm3` remains
  zero because no volume was recovered. The distances describe this point
  alone and cannot be converted into an overlap volume.
- `separating_axis` gives a world `axis` and `limits_mm`. The upper extent of
  one complete solid is at or below the lower extent of the other. These
  bounds come from the BRep geometry without triangulation. No overlap
  allowance is added to either extent.
- `opposed_faces` records counts by surface type in `faces` and the largest
  discrepancy between paired original supports in `support_error_mm`. It
  requires two distinct valid cells, one per input, with every shared face
  oppositely oriented and all shared edges and vertices covered by those
  faces. Any additional section curve prevents this certificate.
- `sphere_plane` records a tangent between an exterior spherical patch and
  the interior of a trimmed supporting plane. The projected extent of each
  complete solid must agree with that tangent to representation precision.
  The checks below explain the recorded point and the signed residual.
- `unresolved` records a `reason` for missing support or an inconclusive
  recheck. A finite search that finds no interior point cannot authorize a
  contact.

A declared contact accepted on support has reason `nominal_contact_allowed`.
An unsupported contact retains `unresolved_contact`. A positive intersection
volume still has reason `interference`. A check whose placement uncertainty
exhausts an interior witness or exceeds the sphere-plane precision limit
has reason `placement_precision`.

The Kit uses `os_mech.engine.can_allow_contact(check)` on the ordinary
zero-minimum part report before applying a named allowance. A report alone
cannot authorize a discrepancy above the nominal `1e-12 mm` residual.
Missing or inconsistent evidence leaves the result unresolved.

Assembly audits can also inspect the original geometry. When pose
uncertainty and support discrepancy together exceed the nominal residual,
a declared allowance requires an independent `relative_check`. The
engine uses a local frame to preserve displacements that might round away
at the world origin. This check also applies at the actual starting pose
of a stationary path pair. A conflicting or unresolved measurement leaves
the pair at `placement_precision`.

For a shared face, the recheck follows the placement history back to
both source faces. It computes the plane offset, axis separation or
sphere-centre distance and the radius difference in the original frames.
It records the largest mismatch as `native_support_error_mm`. This prevents
the rounding of a translated centre from hiding real motion inside a
large bore or cup. Each contact face gets its own check even if the
nearest point is on a different face.

To replay a static failure, use the same assembly and the reported
`positions`, `left` and `right`. For a path use the failing sample's
`positions` and `t`. The point and nearest pair are in world millimetres.
[Material probes](sections.md) through the point offer a separate way to
inspect the local material intervals. A part check uses the part's own
coordinate system.

## A ball seated on a plane

A tilted ball's lowest polar vertex can sit above the true contact by
`R (1 − cos θ)`, where θ is the angle between its polar axis and the plane
normal. Project the sphere centre along the plane normal to locate the
contact. A probe through the polar vertex can show a real local gap even
when the ball is seated elsewhere. Even at zero gap the kernel may snap
the closest pair to a pole. If that vertex is within kernel precision of
the projected tangent, the check substitutes the analytic witnesses in
`nearest_mm` only after verifying both trims and both whole-body supports.
The same strict residual limits apply.

In `sphere_plane` evidence, `sphere_index` is the ball's zero-based index
in `nearest_mm`. The projection of `sphere_center_mm` is `point_mm`, and
`normal` points out of the plate towards the ball. The signed distance
from the centre to the plane minus `radius_mm` gives `signed_gap_mm`.
The two `limits_mm` are the plate maximum and ball minimum along this
normal, measured from `point_mm`. Every other face of the ball body must
lie beyond the contact guard. A rim, a cut through the contact patch or a
boss protruding past the supporting plane prevents this certificate.

The magnitudes of the residual, measured gap, projected limits and their
separation cannot exceed `limit_mm`. This is the smaller of 64 units in
the last place at `scale_mm` and
`1e-12 mm`. The scale is the largest absolute coordinate of either solid's
world bounds, with a floor of 1 mm. A single rounding unit larger than the
cap disqualifies this check. Combined placement uncertainty may be at most
twice the limit. These bounds apply only to this analytic contact.

Rounding in either direction can leave no intersection curve. A small
negative residual can also give a single full circle. Its centre, plane and
radius must match the analytic sphere-plane intersection, and the entire
circle must lie inside both trims. `section_radius_mm` is zero when no
curve exists. An unexpected section, an intersection warning or a positive common
volume precludes this certificate.

## Limits of the recheck

The support check reuses the intersection data from the original Boolean.
It compares the **input** planes, cylinders and spheres before accepting
any shared face created by the split. Plane and cylinder offsets are capped
at 64 units of floating-point roundoff at the coordinate scale and at the
kernel's intersection precision. For spheres, the sum of the centre offset
and absolute radius difference must fit within that intersection precision
(0.000000001 mm). This limits disagreement even when two short revolved arcs
reconstruct slightly different sphere centres. An orientation warning on
degenerate pole edges alone may accompany a verified spherical interface.
Other unresolved split warnings prevent acceptance.

The intersection precision alone cannot authorize a shifted ball or a
radius change. For a discrepancy above `1e-12 mm`, two independently
revolved profiles need a separate geometric check. The current certificate
covers one common spherical face with a unique minor arc on each simple,
coaxial profile in the same orientation. The calculation includes the
relative axial offset at the requested pose.

To establish `support_fit: shared_meridian`, the engine constructs a
candidate sphere from the two axial extremes of the defining points.
It checks each complete arc against that sphere using rational arithmetic.
Squared distance to the sphere centre, minus the squared radius, is affine
on the arc's circle. A minor arc lies inside the triangle formed by its
endpoints and their intersecting tangents. Bounding the affine expression
at those three vertices bounds it on the whole arc. Each arc has at most
one quarter of the nominal residual in radial error. Ambiguous matches and
unsupported profiles receive no extra allowance.

The material search uses up to eight pairs of closest points. It tests their
centre and the centre of the overlapping bounds, then tries chord midpoints
and coordinate slices if the face check is inconclusive. This is a bounded
search for a counterexample. Other point contacts without a separating
world axis may remain unknown. These checks describe nominal geometry at
kernel precision. They do not establish manufacturing tolerances or
continuous contact along a moving path.

## Small analytic regression

[The generated regression](../tests/test_contact_proof.py) extrudes two
quadratic profiles over a height of 3 mm. The facing curves are
`y = ±(0.01 x² − d/2)` for `−1 ≤ x ≤ 1`. For `d = 0.000003 mm` the common
region includes `[0, 0, 1.5]` and its volume is
`4 d sqrt(d / 0.02)` in cubic millimetres. Either a measured positive volume
or a verified shared interior point must fail the pair in both orders.

Run the engine and Kit controls from the worktree root.

```sh
uv run --no-sync pytest -q tests/test_contact_proof.py
uv run --no-sync pytest -q kit/tests/test_contact_proof_kit.py
```
