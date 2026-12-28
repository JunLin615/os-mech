# Check an axial thickness against off-axis chords

Use `axial_profile` on a part whose nominal axis is its local Z axis through
X = Y = 0. Each end of the sampled region should be a coaxial sphere or a
plane perpendicular to Z. The two ends can belong to the same spherical
face. The result describes the sampled region in millimetres.

## Measure a sphere

The [sample design](../examples/axial-profile.json) is a sphere of radius
10 mm. Its two vertices lie at Z = −10 and +10 mm.

```python
from os_mech import build, example
from os_mech.axial import axial_profile

part = build(example("axial-profile.json"))
profile = axial_profile(part)
assert profile["status"] == "ok"
direct = profile["center"]["intervals"][0]["thickness_mm"]
estimate = profile["fit"]["center_thickness_mm"]
print(direct, estimate)  # Both approximately 20 mm
print(profile["center"]["events"])  # Original and resolved crossing directions
```

The command accepts `os-mech axial-profile DESIGN [--set NAME=NUMBER]
[--radius-mm NUMBER] [--out FILE]`. For example, this invocation sets the
sampling scale to 8 mm.

```sh
os-mech axial-profile examples/axial-profile.json --radius-mm 8 --out profile.json
```

The [task interface](tasks.md) accepts the operation `axial_profile` with
`document` and optional `overrides` and `radius_mm`. For an assembly, measure
the local part definition of the selected occurrence. Its assembly pose
can then map the reported vertex positions into world coordinates.

## Understand the evidence

`axial_profile(part, *, radius_mm=None)` returns `os-mech/axial-profile/1`
with the part's `design_id`. A positive finite `radius_mm` sets the scale
of the sampling rings. By default the scale is the smallest distance from
the origin to one of the four XY sides of the local bounding box. The box
can contain empty space, so the selected scale may be unsuitable.

1. **Direct measurement.** `center` holds the complete
   [material_intervals](sections.md) result. The finite probe runs in +Z
   from 1 mm below the lower Z bound to 1 mm above the upper bound.
2. **Sampling.** `chords` lists four parallel probes at each of 9%, 22%,
   39% and 57% of `radius_mm`. Azimuths begin at 0.337 radians from +X and
   advance in quarter turns. Each row records `xy_mm`, ring radius,
   `role`, measured end heights `ends_mm`, surface types and status.
3. **Independent fit.** The first azimuth of the innermost and outermost
   rings supplies the two `fit` chords. For each side, their two radii and
   heights determine the center and radius of a candidate sphere on Z.
   A height change within `limit_mm` gives a plane candidate. All other
   chords are `holdout` rows. Their measured heights do not enter the fit.
   The direct center measurement also stays out of the fit.
4. **Validation.** Each row's `residual_mm` contains the absolute errors
   on the entry and exit sides. The largest error must be at most
   `limit_mm`, twice the numerical contact guard (0.000002 mm). The
   actual supporting faces must agree with the candidates on both sides.
   A shallow cylinder can have a small residual and still fail this check.
5. **Agreement.** Overall `status: "ok"` requires one complete interval
   on every probe, a consistent fit, compatible central surfaces and
   `center_difference_mm` within the same limit. The difference is the
   larger of the two absolute errors in the fitted central heights.

For an accepted fit, `fit.sides` is in entry, exit order. Each side has
`type`, `vertex_local_z_mm`, `signed_radius_mm` and `max_residual_mm`.
A positive radius places the center of curvature toward +Z from the
vertex. A negative radius places it toward −Z. A plane has a null radius.
`fit.center_thickness_mm` is the difference of the fitted vertex heights.
Use the interval in `center` for the measured central thickness.

## Read unresolved results

An `unknown` result carries a `reason`. Check both `center` and `fit` before
drawing a conclusion. A good fit can coexist with a central hole, a small
recess or a contact that the finite probe cannot distinguish.

| Reason | Evidence to inspect |
| --- | --- |
| `unusable_local_axis`, `unusable_radius` | Check the local origin, scale and numerical resolution. |
| `incomplete_station` | Find a chord with missing ends, several intervals or an unresolved contact. |
| `not_spherical`, `holdout_residual` | Review the height errors and any localized features at the sampled positions. |
| `unsupported_surface` | Check for a cylinder, a decentered sphere, a tilted plane, an unresolved curvature or a change of support. |
| `radius_mismatch` | A shallow sag can give a small height residual and an inaccurate radius. Compare `signed_radius_mm` with the unsigned `support_radius_mm` and `max_radius_error_mm`. Widen the sampling rings within the clear aperture or rebuild near the local origin. |
| `unresolved_center` | The center is empty, uncertain or has multiple intervals. The fit may still be available. |
| `disagrees_with_center`, `center_surface_mismatch` | Inspect the center for a feature missed by the sampling rings. |

If the kernel cannot establish bounds, `center` is null and there are no
chords. Malformed radii raise `ModelError`. An accepted sample cannot
establish the full surface prescription or exclude features between
probes. The numerical limit does not specify a manufacturing tolerance.

## Read a spherical pole event

Each entry in a material probe's `events` list identifies a native face hit
by `distance_mm` from the start, `point_mm` in the caller's frame,
`surface`, `face_state` and `native_transition`. At a sphere pole the
longitude derivative collapses. The kernel can label a perpendicular
crossing `tangent`. The analytic radius still gives a normal after accounting
for face orientation and coordinate handedness.

For those hits, `method: "spherical_pole"` requires a nearby full collapsed
pole edge and a smooth seam, separation from physical trims, and an
absolute direction cosine `normal_dot` of at least 0.5. The sign gives
`transition: "enter"` for negative and `"exit"` for positive values.
`witness_states` must confirm the expected change across the hit. The two
witnesses stay within the neighboring probe intervals. The original
clipping, endpoint, alternation, separation and midpoint checks still
apply to the whole segment.

An unresolved hit has a null `transition` and a local `reason` such as
`grazing`, `physical_trim`, `short_neighbor` or `unconfirmed_sides`.
Ordinary crossings use `method: "native"`. Events can remain available
when a later check gives `unknown`. Only a successful probe supplies
material intervals.
