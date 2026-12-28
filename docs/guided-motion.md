# Check a straight insertion or removal

Add `"proof": "straight"` to a [group motion](group-motion.md) request to check
a long guided translation or a local endpoint seat. The public Python function,
`Assembly.check_group_motion` and the `group-motion` command all accept the same
request. A nonzero `angle_deg` is invalid in this mode. Omit `proof` for the
original motion bounds and strict global seating rule.

## Insert a pin through a sleeve

The sleeve has radius 4.01 mm at its bore. A radius 4 mm pin should maintain
at least 0.005 mm clearance throughout a 20 mm stroke. Use one group check
in each direction, keeping the same installed frames and approach vector.

```python
from os_mech import Assembly

def cylinder(name, radius, z, height):
    return dict(id=name, op="cylinder", radius=radius, origin=[0, 0, z], height=height)

def part(*features):
    return dict(schema="os-mech/design/1", units="mm",
                features=list(features), result=features[-1]["id"])

def fixture(radius):
    sleeve = part(
        cylinder("stock", 5, 0, 10),
        cylinder("tool", 4.01, -1, 12),
        dict(id="sleeve", op="cut", left="stock", right="tool"),
    )
    return Assembly(dict(
        schema="os-mech/assembly/1", units="mm",
        parts=dict(bush=sleeve, pin=part(cylinder("shaft", radius, 0, 10))),
        instances=[dict(id=name, part=name) for name in ("bush", "pin")],
    ))

move = dict(moving=["pin"], fixed=["bush"], approach=[0, 0, 20],
            minimum_mm=0.005, segments=4, refine=0, proof="straight")
scene = fixture(4)
for direction in ("assembly", "removal"):
    result = scene.check_group_motion(dict(move, direction=direction))
    path = result["pairs"][0]["path"]
    assert result["status"] == "pass"
    assert path["method"] == "swept_faces"
    assert 0.00999 < path["lower_bound_mm"] <= 0.01

tight = fixture(4.007).check_group_motion(move)
assert tight["reason"] == "insufficient_gap"
assert tight["pairs"][0]["path"]["witness"]["interference_mm3"] == 0
```

The tighter pin leaves 0.003 mm of clearance. Its fit fails the specified
minimum without a volume overlap. A positive minimum applies to every external
pair. Use zero minimum for a move with endpoint seats.

## How a continuous bound is obtained

The engine first tries the padded whole-sweep box and ordinary displacement
bounds. When these leave an interval open it can use the installed solid and
the **advancing faces** along the offset. A line parallel to travel cuts the
solid into material intervals. Translation extends each interval from its
leading endpoint. These endpoints lie on the advancing boundary, with edges
and tangent lines covered by closure. The same swept region applies in reverse.

Each advancing patch must have a separating swept box or a measured prism
extruded from its actual planar trim, including holes. A cylinder wall parallel
to the stroke has no advancing area. A shoulder, off-centre obstruction or
lip on the opposite body remains part of the measured solid. The least bound
over the installed solid and all patches covers the entire translation.
If a nearby cylinder axis is used to bound a slightly oblique translation,
the largest displacement difference along the stroke is at most the length
of the vector difference at its end. This amount, including rounding, is
deducted in `projection_allowance_mm`. A side drift larger than the available
clearance cannot qualify by that construction.

`path.sweep` gives the installed measurement, the sweep vector, the allowance,
counts and the limiting measurement or bound. Face numbers are local to this
query. For nonplanar advancing surfaces whose boxes overlap, failed prism
construction or insufficient clearance bounds, the remaining motion check
uses `segments` and `refine`. A partial result stays `unknown` unless a failure
is observed or the complete interval gets an independent bound.

An intersection or shortfall on a swept prism can suggest a time to check.
The engine projects the common solid's centre or the closest swept point onto
the face normal and replays the **original pair**. A failing replay has
`path.method = "swept_face_replay"`. Its witness describes the actual pose.
A prism overlap volume describes a region swept over time and cannot be
read as a pair interference volume at one pose.

## Verify the seat even when a skirt extends below it

Use the same `seats` records as [group motion](group-motion.md). Supply named
outward planes and interior `stations_mm` in world coordinates. The offset
must follow the fixed normal along ±X, ±Y or ±Z. If a datum binds several
coplanar trims, exactly one must contain every supplied station strictly in
its interior. A station on an edge, in a hole or straddling several trims
cannot establish that selection. The selection is local to this pair.

The endpoint still requires nominal contact, zero measured interference,
the stated mate and the original 10⁻¹⁰ mm limit on witness errors and combined
placement noise. Every other measured pose must be clear. The supplemental
`seat.support.method = "opposed_faces"` check covers the full path. On each
line parallel to the stroke it considers the fixed upper boundary and moving
lower boundary, with “upper” in the direction of the approach vector.
Each opposing face pair must satisfy one of two conditions.

- The moving extreme is at or beyond the fixed extreme in that direction.
  The gap then increases by the outward travel.
- The transverse face boxes have a positive gap after padding. This gap is
  independent of travel. The smallest such bound appears in `lateral_limit`.

This permits a skirt outside the post footprint. A lip crossing the support
plane over an overlapping footprint prevents that proof. A successful seat
has `coverage = "complete"` on the pair and preserves the ordinary path's
endpoint contact diagnostic. Read `seat.support.gap_lower_bound_mm` for the
bound along the stroke, including any transverse limit.

The placed datum anchors and all station coordinates must agree **exactly**
on the travel axis. Aligned planar faces use the analytic plane coordinate,
so a trim box protruding by one floating-point step cannot move its support.
Parallel planes receive no axial offset allowance. For a tiny nonparallel
normal residual, the limit is two floating-point steps at unity. The departure
over the entire selected trim must also fit four steps at the coordinate
scale, capped at 10⁻¹⁰ mm. The residual at the datum anchor must fit two steps
at the plane coordinate scale, with a 1 mm scale floor. These measured
residuals and limits are recorded on the support. The sum of the plane
departure bounds reduces the reported gap near the installed endpoint.
Within this residual band the result describes nominal seating only.

## Seat a bridge on separate rails

Use one seat for the pair. In this example the tray has two top faces at
Z = 2 mm, separated by a slot from X = −1 to 1 mm. The bar's underside is
a single face at that height. Define the tray's `west` and `east` planes
with [interior points](interfaces.md#distinguish-trims-on-a-common-support)
in part coordinates. Then specify the two bearing locations in world coordinates.

```json
{
  "moving": ["bar"], "fixed": ["tray"], "approach": [0, 0, 4],
  "segments": 1, "refine": 2, "proof": "straight",
  "seats": [{
    "id": "bridge",
    "moving": {"instance": "bar", "datum": "sole"},
    "fixed": {"instance": "tray", "station_datums": ["west", "east"]},
    "stations_mm": [[-2, -1, 2], [2, 1, 2]]
  }]
}
```

Each endpoint takes either `datum` for all stations or `station_datums`
with one name per station in order. A list must use at least two different
names. Repeat a name for additional stations on the same face. Either or
both endpoints can use a list. This form also works with the default global
support check and with `"direction": "removal"`.

With explicit assignments every name on both ends must bind uniquely
before the station tests. The single-face ambiguity rule above is disabled.
Distinct names on one side must identify distinct coplanar faces. Two labels
on a merged face fail. All stations must lie strictly inside their assigned
trims on both sides. A missing rail, a station in the slot or an edge-only
contact cannot establish the seat.

Read `seat.mate.land_checks` in station order and
`seat.support.fixed.lands` or `seat.support.moving.lands` by name.
`station_indices` are zero-based. Every selected face must meet the support
conditions. The straight proof takes the largest plane departure on each
side and still examines **all** opposing faces, including any lip above the
rails. The global proof requires every selected plane and its datum anchor
to coincide exactly with the corresponding whole-body support.

## Locate a blockage

`travel_mm` is the full stroke. `path.intervals` records the complete directed
partition for a measured path. Each entry is bounded, unresolved or contains
a failed measurement. If a clear endpoint can bound a prefix of the first
open interval, that prefix is recorded separately. Time runs from zero to
one in the requested direction. `first_obstruction` names the pair with the
earliest observed violation. Its `possible_from_t` and `witness_t` bracket the
first possible violation. `possible_from_mm` and `witness_mm` measure travel
from the requested start. Earlier unresolved pairs can widen the bracket.
A null obstruction can accompany an unproved path or a missing seat.

These are nominal rigid-body checks using Open CASCADE geometry. The
allowances do not certify kernel accuracy. Internal group fit, manufacturing
variation, forces, deformation and the feasibility of preceding removals
require separate evidence.
