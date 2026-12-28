# Temporary solid gauges

Use `check_gauges` to ask whether a solid fits at a fixed world location in one assembly
pose. A gauge can model a pin through a bore, a fixture stop or a required opening.
Keep its frame tied to the independent reference you want to test. A gauge that follows
a misplaced component could miss the error.

## Try the barrel

The [request](../examples/gauges.json) checks a radius 6 mm pin against both instances of
the [barrel](../examples/barrel.json) and a 1 mm cube against the ring alone.

```sh
os-mech gauges examples/barrel.json examples/gauges.json
os-mech gauges examples/barrel.json examples/gauges.json --no-accelerate
os-mech gauges examples/barrel.json examples/gauges.json --position ring=2
```

At rest, the pin clears the housing by 2 mm and the ring by 1 mm. The cube is at least
the required 0.5 mm from the ring. Turning off acceleration measures its actual 5 mm gap.
Moving the ring to 2 mm puts the cube inside the ring material. The last command reports
`fail` with 1 mm³ of interference and exits with code 1.

```python
from os_mech import Assembly, check_gauges, example

scene = Assembly(example("barrel.json"))
gauges = example("gauges.json")["gauges"]
rest = check_gauges(scene, gauges)
moved = check_gauges(scene, gauges, positions={"ring": 2})
assert rest["status"] == "pass" and moved["status"] == "fail"
assert rest["requirements_id"] == moved["requirements_id"]
assert rest["pose_id"] != moved["pose_id"]
hit = moved["checks"][1]["instances"][0]
assert hit["instance"] == "ring" and hit["reason"] == "interference"
assert scene.positions()["ring"] == 8
```

## Specify the scope

`check_gauges(assembly, gauges, *, positions=None, accelerate=True)` accepts an
`Assembly` or an `os-mech/assembly/1` document. The CLI request wraps the nonempty
array in `{"gauges": [...]}`. Each entry has the following fields.

| Field | Meaning |
| --- | --- |
| `id` | Nonblank printable name unique within the batch. |
| `design` | Complete `os-mech/design/1` document for one solid, with its own parameters and features. |
| `frame` | [Local-to-world frame](frames.md) with literal `origin`, `x` and `z`. The transform applies to the finished gauge. |
| `minimum_mm` | Required finite, nonnegative surface clearance in millimetres. |
| `instances` | Optional nonempty array of distinct instance IDs. Omitting it selects every occurrence. |

Supply partial [joint positions](kinematics.md) by instance ID. Omitted joints keep their
declared values. Only assembly instances follow the joints. The gauges remain independent
of each other, the bill of materials and exported geometry. The check covers the requested
pose and pairs only. Use [motion checks](motion.md) for a path or an [audit](audit.md)
for assembly-wide checks.

## Read the evidence

The `os-mech/gauge-report/1` report lists `checks` in request order. Each check records
its `design_id`, world frame, minimum, status and one row per target in `instances`.
Explicit target lists retain their order. The default order is by instance ID.

* `method: aabb` means a separating axis between padded world bounding boxes established
  a `lower_bound_mm` above the minimum plus the contact guard. Padding includes native
  shape tolerances, placement precision and roundoff. The row has no measured gap,
  volume or nearest points.
* `method: exact` selects the Open CASCADE solid check. A positive `interference_mm3`
  fails even for full containment. In that case `gap_mm` is zero and `nearest_mm` is null.
  Otherwise the row gives the surface distance and two world XYZ points, gauge first.
  Set `accelerate=False` to request this check for every pair. An unavailable broad-phase
  box also leads to the solid check.

The [clearance policy](protocol.md) accepts equality at a positive minimum above the
10⁻⁶ mm guard when placement precision permits. With no resolved interference, a gap
and a minimum both at or below the guard give `unknown`. A nominal touch below a
larger minimum fails. Insufficient placement precision can turn a nominal pass into
`unknown`. Invalid requests raise `ModelError`. A failed gauge build or measurement
leaves an `unknown` row with error details and the remaining checks continue.

At both gauge and batch level, `fail` takes priority over `unknown`, then `pass`.
`pair_count` equals `culled_count` plus `narrow_count`, including unresolved checks
in the latter. `complete` means `unresolved_count` is zero, even if some pairs failed.
The `assembly_id`, `positions` and `pose_id` match the assembly report.
`requirements_id` tracks the ordered, resolved gauge requests independently of pose
and acceleration. `query_id` also binds the pose, acceleration setting, report schema,
units and software versions.
