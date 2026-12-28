# Evidence for nominal contact

Use `contacts` in an [assembly audit](audit.md) to allow a named pair to touch
at rest. The declaration reduces that pair's static minimum to zero. A
separate [clearance requirement](protocol.md) keeps its own minimum. A moving
pair still needs [path coverage](motion.md).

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
- `unresolved` records a `reason` for missing support or an inconclusive
  recheck. A finite search that finds no interior point cannot authorize a
  contact.

A declared contact accepted on support has reason `nominal_contact_allowed`.
An unsupported contact retains `unresolved_contact`. A positive intersection
volume still has reason `interference`. A check whose placement uncertainty
exhausts an interior witness has reason `placement_precision`.

The Kit uses `os_mech.engine.can_allow_contact(check)` on the ordinary
zero-minimum part report before applying a named allowance. Missing or
inconsistent evidence leaves the result unresolved. Assembly audits also
check the placement precision of both instances.

To replay a static failure, use the same assembly and the reported
`positions`, `left` and `right`. For a path use the failing sample's
`positions` and `t`. The point and nearest pair are in world millimetres.
[Material probes](sections.md) through the point offer a separate way to
inspect the local material intervals. A part check uses the part's own
coordinate system.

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

The material search uses up to eight pairs of closest points. It tests their
centre and the centre of the overlapping bounds, then tries chord midpoints
and coordinate slices if the face check is inconclusive. This is a bounded
search for a counterexample. A tangency without a separating world axis or
a supported face partition may remain unknown. These checks describe
nominal geometry at kernel precision. They do not establish manufacturing
tolerances or continuous contact along a moving path.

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
