# Checking an assembly path

Keep the assembly and its requirements separately. A check names two distinct
instances. An omitted pair has no verdict. A static check applies to the current
pose. A path check follows one specified trajectory.

```json
{
  "schema": "os-mech/assembly-requirements/1",
  "units": "mm",
  "checks": [
    {
      "id": "installed", "kind": "clearance",
      "left": "slide", "right": "stop", "minimum_mm": 0.5
    },
    {
      "id": "stroke", "kind": "path",
      "left": "slide", "right": "stop", "minimum_mm": 0.5,
      "start": {"slide": -15}, "end": {"slide": 25},
      "segments": 4, "refine": 1
    }
  ]
}
```

In this example the slide joint translates along X. Suppose its box spans
X from −2 to 2 before translation, the stop spans −1 to 1 and their Y and Z
intervals overlap. At X = 25 the installed gap is 22 mm. Four equal segments
give five gaps of 12, 2, 2, 12 and 22 mm. Every grid pose clears. With
`refine` set to 0 the path remains `unknown`. One level of refinement finds
interference at `t = 0.375`, where the slide is centred on the stop.

## Coordinates and limits

Use `scene.report(requirements, positions=None)` on an [assembly](kinematics.md).
It returns the current pose, `status`, `requirements_id` and the
ordered `checks`. A missing requirements document gives `not_run`. Every
check needs a unique ID and a nonnegative numeric `minimum_mm`. An invalid
instance, joint, coordinate or limit is an input error. Validation covers
the whole document before measurement.

The current pose combines the mechanism's declared joint values with any
caller overrides. Both endpoints must supply the same nonempty set of joint
IDs. These coordinates are absolute. Every other joint keeps its current
value. The requirements ID covers the resolved criteria, including the
default `refine` of 0. Inherited coordinates appear in the evidence.

All named coordinates interpolate simultaneously and linearly from start
at `t = 0` to end at `t = 1`. Prismatic coordinates are in mm. Revolute
coordinates are in degrees, with the specified winding retained. A turn
from 0 to 360 traverses one revolution. Every pose recomputes the complete
kinematic chain.

## Reading the evidence

Each static check and each sampled pose uses the [nominal clearance
policy](protocol.md), including the near-contact guard. A path reports
`sampled_status` and the actual `samples` in increasing time order. Each
sample includes `t`, full joint `positions`, a verdict and the gap, nearest
points and interference volume when measured.

For a sampled interval from a to b with midpoint m, the mechanism bounds
the displacement of any material point over each half. Add the two bodies'
bounds on [a, m] to obtain U and on [m, b] to obtain V. The triangle
inequality gives this lower bound for the nominal separation throughout.

```text
lower_bound_mm = max(0, min(gap(a) - U, gap(b) - V))
```

The midpoint pose used to obtain these bounds needs no additional geometry
measurement. A `bounded` interval requires passing endpoints, a lower bound
at least equal to the required gap and a lower bound strictly above 10⁻⁶ mm,
even for a zero minimum. A zero distance bound still allows overlap.
This argument uses the reported kernel measurements at nominal precision.
It provides no certified error estimate for Open CASCADE.

The final `intervals` partition [0, 1]. Each records `t0`, `t1`, refinement
`depth`, status and reason. Available `half_motion_mm` values hold [U, V].

| Path status | Evidence |
| --- | --- |
| `fail` | At least one measured failure. `witness` gives the earliest sampled failure. A `failed` interval has a failing endpoint. |
| `pass` | Every interval is `bounded` and `coverage` is `complete`. |
| `unknown` | No observed failure and at least one `unresolved` interval. Check its reason and any kernel error. |

Coverage is `partial` whenever the whole path has yet to be established clear.
Static and path check failures take precedence over unknowns in the overall
verdict.

The initial grid always measures all `segments + 1` poses. Use an integer
`segments` from 1 to 4096 and optional integer `refine` from 0 to 24.
Refinement bisects unresolved intervals breadth first. It stops after a
failure witness, at the requested depth or at 4097 samples per path. A
remaining interval can report `stop` equal to `witness_found` or `sample_limit`.
Resolving one insertion direction makes no claim about other trajectories.
