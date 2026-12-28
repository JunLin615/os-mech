# Single-axis tilt cell

Run `python -I -B solve.py --out NEW_DIRECTORY` with the installed OS Mech
interpreter. The directory must be new. The script builds both physical solids
from `design.json`, exports their +15° pose to `result.step`, and reads that
STEP file back to check both solids, volumes, world frames and mechanical gap.
The default pose is +15°. Override the one joint with
`Assembly(design).frames({"cell": angle_deg})` to pose the editable source.

`evidence.json` contains measurements, named verdicts and the STEP digest.
`verification.json` adds the reserved beam as a rigid child of the cell for
checks only. To replay the continuous checks, use
`os-mech assembly verification.json --requirements path-requirements.json`.
`path-report.json` stores the full SDK result, including all interval bounds
and nearest-point witnesses.

## Datum measurements

The common pivot is **(6, −4, 24) mm**. At each pose the two trunnion and
two cheek-bore cylinder supports have direction +Y and intersect the world
plane Y = −4 at that point. The cell bore and beam supports intersect Z = 24
there as well. These lines come from inspected analytic faces transformed by
the assembly's world frames. The sign convention selects +Y and forward +Z.

| Tilt | Measured optical unit vector | Cell–fork, mm | Beam–cell, mm | Beam–fork, mm |
|---:|---|---:|---:|---:|
| −15° | (−0.258819, 0, 0.965926) | 0.300 | 1.500 | 1.019356 |
| 0° | (0, 0, 1) | 0.300 | 1.500 | 4.500000 |
| +15° | (+0.258819, 0, 0.965926) | 0.300 | 1.500 | 1.019356 |

## Continuous proof

Use local coordinates relative to C and millimetres throughout. Each pin
starts at |y| = 10. Its entire starting disk lies inside the ring because
10 ≤ √(x² + y²) ≤ √104 < 12 and |z| ≤ 2 < 3. This gives positive fusion
overlap while leaving the radius-8 bore clear. There is no cross shaft.

Write s = sin θ, c = cos θ for −15° ≤ θ ≤ +15°. The moving optical axis
is (s, 0, c). Rotation preserves y and the distance to the Y axis.

**Cell and fork.** The cheek material has |y| ≥ 13, the ring |y| ≤ 12.
The pins remain inside radius 2 about Y, while each drilled cheek stays at
least 2.3 from Y. The radial gap of 0.300 is attained inside each bearing.
The deck ends at z = −8. The pins stay above −2 and the ring stays above
−(12|s| + 3c). This downward excursion increases with |θ| because
12 cos |θ| − 3 sin |θ| stays positive. Thus the pin and ring gaps to the deck
are at least 6 and 1.99639. The overall minimum is **0.300**.

**Beam and cell.** In cell coordinates the beam extends over z = [−22, 22]
at radius 6.5. Its radial gap to the annulus is 8 − 6.5 = **1.500**. The pins
are at least 10 − 6.5 = 3.500 away along Y. These bounds hold for all angles
because the beam and cell move together.

**Beam and fork.** The cheek gap is at least 13 − 6.5 = 6.500 along Y.
For a deck point (x, y, z), put r = √(x² + y²) ≥ 11. The perpendicular
distance to the infinite optical axis satisfies

    ‖(cx − sz, y)‖ ≥ ‖(cx, y)‖ − |sz| ≥ cr − 12|s| ≥ 11c − 12|s|.

Subtracting 6.5 bounds the gap to the entire finite beam, including its ends.
The smallest bound occurs at either travel limit and equals
**11 cos 15° − 12 sin 15° − 6.5 = 1.0193555479**. For positive tilt the lower
rim point (−11, 0, −12) attains the bound. Its axial projection
−11s − 12c is within the beam's [−22, 22] interval. Reflect x for negative
tilt. This calculation uses the true perpendicular distance to the beam.

| Pair | Required, mm | SDK interval lower bound, mm¹ | Analytic minimum, mm |
|---|---:|---:|---:|
| Cell–fork | 0.20 | 0.210659 | 0.300000 |
| Beam–cell | 0.75 | 0.902003 | 1.500000 |
| Beam–fork | 0.75 | 0.824288 | 1.019355… |

¹ Rounded down. All 64, 20 and 12 respective intervals were bounded by OS
Mech using endpoint distances and half-interval motion limits. The analytic
proof independently covers the full continuous range.

## Scope

The single revolute degree of freedom is prescribed about +Y through C.
The checks cover nominal rigid geometry at kernel precision. The fixed fork
and integral trunnions do not establish a rigid insertion sequence, retention
or practical assembly process. Manufacturing tolerances, actuation, locking,
loads and optical performance remain outside this study.
