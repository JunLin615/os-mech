# Engineering audits

Use `audit(subject, policy, *, overrides=None, positions=None)` with a source document,
`Part` or `Assembly`. The same independent `os-mech/audit/1` policy works as the requirements
argument to `evaluate(document, policy)`. Its identity stays separate from the candidate model.
All lengths are in mm and all motions use degrees. A minimal policy includes just `schema` and
`units`. These examples use the Python API and ordinary JSON data.

```python
from os_mech import audit, example

policy = {
    "schema": "os-mech/audit/1", "units": "mm",
    "minimum_mm": 0.25,
    "paths": [{"id": "insert", "start": {"ring": -4}, "end": {"ring": 8},
               "segments": 4, "refine": 6}],
    "sequence": {"approaches": {"ring": [[0, 0, 20], [0, 0, -12]]}},
    "screen": {"sealed": "forbid", "minimum_edge_mm": 0.1},
    "required": ["assembly_sequence", "static_pairs", "path_pairs"]
}
report = audit(example("barrel.json"), policy)
assert report["status"] == "pass"
assert "global_walls" in report["coverage"]["unchecked"]
order = next(r["order"] for r in report["checks"] if r["kind"] == "assembly_sequence")
assert order[0]["approach"]["offset"] == [0, 0, -12]
```

## Reading the verdict

`pass` is scoped to the listed checks. `fail` has at least one counterexample. `unknown`
covers missing required scope, unresolved measurements and exhausted search. A check that
was skipped can be `not_run`. A failure takes priority over uncertainty. Inspect `findings`,
`checks` and `coverage` together. `evaluated` records topics with evaluated checks, including
failures. `sampled` records sampling. `unchecked` lists topics with no corresponding completed
check. An empty pair set, a sequence with no path checks or a check of an unused
part definition cannot fill required coverage. Broad-phase exclusion of a real
pair does count. Requiring a topic is an existence test, never a claim about every possible check in
that discipline. Each policy defines its own acceptance scope. `global_walls`,
`manufacturing_variation` and `loads` always remain unchecked by this nominal audit. A wall
sample, a variation study and a strength calculation have different scopes.

The default part audit records successful solid construction and checks for sealed
interior shells and unresolved datums. It also measures the shortest edge and the
shortest observed wall chord (up to 64 targeted lines including a 2 × 2 grid per axis).
Edge and wall limits allow arithmetic round-off up to the smaller of 10⁻⁹ mm
and 10⁻¹² times the minimum. Measurements retain their unrounded numeric values.
Without a numeric limit these measurements are informational, with acceptance status
`not_run`. `screen.sample_walls: false` disables the exploratory probes for an expensive
model. It cannot disable a declared wall requirement. The default
assembly audit also checks every static instance pair. Provide independent fit, wall and
access requirements for a particular job. Keep the policy in the acceptance harness, outside
the design being optimized. A part uses `requirements` for an existing part check or rules
document. An assembly uses it for pair/path requirements and can additionally supply
`part_requirements` keyed by part definition. Each definition is screened once. Poses and
paths use occurrence IDs. Use `positions` for the installed pose.

## Fixed datums and occupied space

Every `regions` item has `id`, `kind`, an independent closed solid design in `region`
and optionally `instance`. All region solids are authored directly in **world** space.
Without an instance, tests cover every occurrence separately. On a single part its key is
`part`. A material check on multiple bodies must name the occurrence that owns the stock.

- `keep_empty` checks exact interference and optionally `minimum_mm`. A cylindrical screw
  envelope can protect a hole even if the part's mounting datums do not mention that hole.
- `keep_material` checks that all the requested stock is present in the nominated body.
- `inside` checks the inverse containment relation. It reports every piece outside the
  permitted envelope and its world bounds. Containment uses regularized solid differences
  and checks volume balance. Boundary coincidence is allowed.

```python
screw = {"schema":"os-mech/design/1", "units":"mm", "result":"shaft",
         "features":[{"id":"shaft", "op":"cylinder", "origin":[-21,-8,-1],
                      "radius":1.9, "height":11}]}
check = {"schema":"os-mech/audit/1", "units":"mm", "requirements":example("mount.json"),
         "regions":[{"id":"fastener", "kind":"keep_empty", "region":screw, "minimum_mm":0.05}],
         "required":["interfaces","keepouts"]}
assert audit(example("bracket.json"), check)["status"] == "pass"
```

## Topology and section samples

`screen.sealed` chooses `report` (default, unknown if internal shells were found),
`allow` or `forbid`. The test identifies closed interior shells of one valid solid.
It cannot detect air trapped between separate parts. `minimum_edge_mm` screens
nondegenerate topological edges, including seams. An edge length alone gives no tool
access guarantee.

The wall screen first looks for thin webs between parallel bores, from an eccentric bore
to a cylindrical exterior, and from a bore to a plane parallel to its axis. For example,
two Ø4 mm through holes on a 4.2 mm pitch leave 0.2 mm along the line between their
axes, even at 22.5° to the grid. The search considers positive gaps up to the greater of
the specified minimum and one bore radius (the smaller radius for two bores). It tries
the middle and then the quarter points of the shared axial range until both facing
points lie on the trimmed faces. It probes the shortest candidate gaps first.

The face geometry proposes a short segment. The [material probe](sections.md) must
confirm a single continuous interval with both expected crossings. A segment interrupted
by another void is unresolved. A distant fillet beyond this segment cannot contribute a
short chord to it. The screen also measures full lines normal to planar faces, diameters
across cylindrical axes and three orthogonal grids. These lines can clip corners.

With `minimum_wall_mm`, set `grid` from 0 to 32 (default 3) and `budget` from 1 to 4096
(default 256). All probes share the line budget. The search also examines at most
`32 × budget` candidate face pairs during its spatial sweep. Exhausting either limit sets
`truncated`. A confirmed violation still fails. Otherwise truncation or an unresolved
probe makes the measurement `unknown`. Without a wall limit, read `measurement_status`
for that distinction. The acceptance status stays `not_run`.

Even a complete set of samples can miss oblique defects, narrow trimmed regions or
features between lines. `global_walls` stays unchecked. Inspect the measured interval
endpoints and require explicit probes or material envelopes for critical walls.

## Moving pairs, tools and sequences

Static and path pair checks use a conservative bounding-box sweep, then solid measurements
and the [motion interval bound](motion.md). `minimum_mm` defaults to zero. The broad phase
expands the starting bounds by each instance's full travel and placement allowance. Exact
work is capped by `max_pairs` per pose or trajectory, default 10,000. A truncated report
never clears a scene. Every distinct explicitly declared `paths` trajectory and every path
in `requirements` initiates a sweep against **all** other occurrences. Omitted joint values
inherit the installed pose. Path-specific `minimum_mm` overrides the general threshold.
The original pair-specific checks remain in force.

An intentional seating pair can be named in `contacts` as
`{"left":"a","right":"b","reason":"seated shoulder"}`. This sets that pair's audit
threshold to zero and permits a supported nominal static contact. The allowance alone
also accepts separation. Add `"required":true` to demand proximity and optionally
specify directed [contact patches](contacts.md) at this pose.
Include `"contacts"` in `required` to detect an omitted obligation.
Contact during motion still
requires a conservative bound. No allowance masks a measured positive overlap or weakens
a separately supplied pair requirement.

### Interfaces between occurrences

An optional `mates` array checks named, uniquely bound datums in world space at
the installed pose. Each entry includes `id`, `relation`, `left` and `right` as
`{"instance":"...","datum":"..."}` and `tolerance_deg`. `parallel` and `perpendicular`
compare support directions (plane normals or cylinder axes). Two other relations
add a nonempty `stations_mm` array of world points and a `trim_mm` limit.

- `axes` projects each station onto both cylinder axes. Their projected centres
  must be within `maximum_mm`. Each cylinder is sampled at four cardinal points
  on its local ring in world space. `diametral_mm:[low,high]` optionally bounds
  twice the difference between the left inner and right outer radii.
- `seats` requires opposing plane normals. At each station the signed separation of
  the projected points along the left normal must lie in `gap_mm:[low,high]`.

The distance from every probe to its physical trimmed face must be within `trim_mm`.
These samples can detect a shaft that has slipped out of a bore even when both axes
still align. They establish engagement at the requested witnesses only. Include
the relevant part requirements to freeze the absolute interface locations.

Each `tools` entry accepts the same request as `check_tool(subject, request)`. Provide
`id`, a world-space `design` for the swept portion of the tool in its final pose and an
`approach`. Include any handle and holder. Each route runs from the given initial
offset to the modeled final pose. A vector translates the tool. The object form also
rotates it about a fixed unit axis and pivot, followed by translation. Both motions
decay linearly to zero. For example, a wrench half-turn uses
`{"offset":[0,0,0],"pivot":[0,0,0],"axis":[0,0,1],"angle_deg":180}`. Model the free
portion explicitly, since every installed solid is checked including the fastener.
Both tool and sequence requests accept `minimum_mm`, `segments` (default 4) and
`refine` (default 6).

`plan_assembly(subject, request)` searches the listed `approaches` by reverse removal.
Each key is a movable instance, with a list of routes in world space. Omitted bodies
stay fixed. The search removes any provably free part, then retests blocked choices
against the remaining subset. Removing obstacles can only open additional routes in
this rigid one-at-a-time model. On success, `order` gives forward placement, evidence
and selected approaches. With no list, six axial offsets are generated heuristically.
A failed automatic search remains unknown. An explicit failure covers only the given
routes. The start positions are user-defined staging positions. Check that they are
reachable from outside the fixture. This model excludes elastic assembly, simultaneous
motion, gravity and process forces. `max_checks` defaults to 2,000 pair-route checks.
