# Install or remove a rigid group

Use `check_group_motion(subject, request, *, positions=None)` to check one
specified move of a subassembly. The [example assembly](../examples/group-motion/assembly.json)
has a lid and grip that touch. Both travel together. A rail stays in place and
the clamp has already been removed. The [request](../examples/group-motion/request.json)
requires the lid to reach a particular face of the base.

For long insertions and local endpoint support, try `"proof": "straight"`.
See [guided motion](guided-motion.md) for the continuous swept-face method.
Use a [service plan](service.md) to derive the obstacles after each move.
Use [per-station datums](guided-motion.md#seat-a-bridge-on-separate-rails)
for disconnected rails and [trim selectors](interfaces.md#distinguish-trims-on-a-common-support)
to disambiguate coaxial holes or coplanar lands.

```sh
os-mech group-motion examples/group-motion/assembly.json examples/group-motion/request.json
```

```python
from os_mech import Assembly, check_group_motion, example

scene = Assembly(example("group-motion/assembly.json"))
request = example("group-motion/request.json")
forward = check_group_motion(scene, request)
back = check_group_motion(scene, {**request, "direction": "removal"})
assert forward["status"] == back["status"] == "pass"
assert forward["pair_count"] == 4
assert back["start_frames"] == forward["end_frames"]

# Keep the clamp installed. The grip now hits it at the staged position.
blocked = {**request, "fixed": ["base", "rail", "clamp"], "removed": []}
hit = check_group_motion(scene, blocked)
assert hit["status"] == "fail"
pair = next(p for p in hit["pairs"] if p["status"] == "fail")
assert (pair["moving"], pair["fixed"]) == ("grip", "clamp")
assert pair["path"]["witness"]["t"] == 0

# A different installed joint coordinate leaves a 0.25 mm gap at the seat.
away = check_group_motion(scene, request, positions={"lid": 2.25})
assert away["reason"] == "missing_contact"
```

## Specify the stage

Supply an assembly document or a built `Assembly`. The joint values in
`positions` override the declared values for this call. The engine resolves
the original world frames first, including all ancestors. It freezes this
pose and applies one common world transform to the moving members.

- Give the occurrence IDs in a nonempty `moving` array and a `fixed` array.
  Optionally list `removed` IDs, defaulting to an empty array. Account for
  each occurrence exactly once. Repeated, unknown or missing IDs are errors.
  If `fixed` is empty, there are no external pairs and the result is `not_run`.
- By default, `moving` lists the complete group. It can span several branches.
  Set `descendants` to `true` to expand through parent links. An explicitly
  removed child cuts that link. Assign any children below it separately.
  A fixed descendant in the expanded group is an error.
- Give a nonzero world offset in mm as `approach`, or use an object such as
  `{"offset":[0,0,5], "pivot":[1,1,0], "axis":[0,0,1], "angle_deg":90}`.
  The transform rotates about a world pivot, then translates. The defaults
  are the world origin, +Z unit axis and zero degrees. Pure rotation is allowed.
- In `"assembly"` direction (default), the offset and angle are scaled by
  `1 - t`, from staged at `t = 0` to installed at `t = 1`. Use `"removal"`
  with the **same** approach to follow the reverse path, scaling both by `t`.
  A witness reports this directed time. Its internal `positions.u` is the
  assembly parameter, equal to `1 - t` during removal.
- `minimum_mm` defaults to zero. The [interval checks](motion.md) use
  `segments` (default 4, range 1–4096) and `refine` (default 6, range 0–24).

Every moving member is checked against every fixed occurrence. Internal
contacts travel unchanged. Check internal fit and fixed-to-fixed fit separately
with a [static audit](audit.md). An explicit partition describes the assumed
stage. It cannot establish that a joint can be detached, the starting position
is reachable or the listed removals can be performed.

## Require a named endpoint seat

Omit `seats` for ordinary clearance, including the near-contact guard. A seat
is a positive requirement for nominal contact at the installed endpoint.
It requires `minimum_mm` of zero. Supply one uniquely identified record per
intended moving–fixed pair. Each record needs both named [datums](interfaces.md)
and at least one world-space witness.

```json
{
  "id": "lid_seat",
  "moving": {"instance": "lid", "datum": "land"},
  "fixed": {"instance": "base", "datum": "top"},
  "stations_mm": [[1,1,2], [7,1,2], [2,5,2]]
}
```

The ordinary path must have exactly one unresolved interval at the installed
end, caused by contact at that endpoint. Every other sample must pass and
every other interval must be bounded. Measured interference always fails.
An observed clear gap at the installed endpoint fails a required seat.

The extra check accepts only a straight, outward offset along ±X, ±Y or ±Z.
Both named planes must bind uniquely, with opposite normals and the fixed
normal pointing along the offset. The endpoint must have zero measured
interference. Its gap, the signed face separation in magnitude, distances
to the trimmed faces and the combined placement allowance must each be at
most 10⁻¹⁰ mm. Each station must lie on the shared support plane and inside
both trims. A witness on an edge alone cannot qualify.

Project the **complete** placed solids' bounds onto the outward normal.
The fixed maximum and moving minimum must coincide exactly. No tolerance
widens this condition. At every earlier assembly time the gap is then at
least `(1 - t) × travel_mm`, strictly positive for `0 ≤ t < 1`. During
removal the lower bound is `t × travel_mm` for `0 < t ≤ 1`. An overhang
crossing the plane, a side slide, a rotation, an earlier graze or an
ambiguous face cannot use this proof. Other pairs keep their own verdicts.

## Read the report

The `os-mech/group-motion-report/1` report records the expanded inventory,
moving members' start and end frames, resolved joint positions and every pair.
`subject_id` is the assembly pose ID. Compare it and `request_id` before
reusing evidence. The latter binds the resolved route, controls, inventory
and seats. A failure takes precedence over any unknown.

For straight travel, a padded bounding box enclosing the complete sweep can
prove separation along a world axis (`path.method = "swept_bounds"`). All
other checks use solid measurements and motion bounds. Inspect `path` for
sample and interval counts, clearance lower bounds, witnesses and unresolved
reasons. At most eight unresolved intervals are shown. The proof uses the full
partition. A successful seat preserves the original `path.status = "unknown"`
and adds `seat.endpoint`, `seat.mate` and `seat.support` evidence. The overall
reason is then `nominal_seating_only`.

For any observed path failure, `first_obstruction` names the pair with the
earliest failing sample. A violation may begin anywhere between
`possible_from_t` and `witness_t`. Earlier unresolved pairs widen this range.
Each failing path retains its `first_failed_interval`. Time runs from 0 at
the start of the requested direction to 1 at the end. The sample locates a
violation within that sweep, without establishing an exact time of impact.
A null `first_obstruction` means no failing motion sample was found. Always
check the overall status for unverified travel and missing seats.

These checks use nominal Open CASCADE measurements without certified error
bounds. The witnesses establish local engagement only. They establish no
contact area, load capacity, preload, sliding fit, tool access, manufacturing
tolerance or dynamic safety. For a search over single-body approaches use
[`plan_assembly`](audit.md).
