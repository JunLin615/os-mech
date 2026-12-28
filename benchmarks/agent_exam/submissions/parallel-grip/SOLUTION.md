# Parallel gripper with a reversible jaw

The right jaw has a through relief on its local positive-Y side. The removed
stock occupies X = 0 to 6, Y = 2.75 to 6 and Z = 6 to 12.75 mm. The cutter
overruns the free edges. The remaining lower web extends 0.75 mm beyond the
tongue on the relieved side. The entire tongue joins this web over a 4 by 4 mm
patch. All stock above the relief roof remains. One jaw has volume
1,100.375 mm³.

The closed assembly in `design.json` has one fixed guide
with integral sensor, one fixed coupon and two instances of this same jaw.
The left instance turns 180° around local Z. The two prismatic axes point
outward. For 0 ≤ t ≤ 1, command both coordinates to q = 22 − 12t mm. The
opening is g = 2q, and each jaw travels 12 mm. The SDK represents two separate
slides. Their simultaneous motion is specified by `motion.json`.

## Rebuild

Run the following command using the Python interpreter with OS Mech installed.
The output directory must be new.

```text
python -I -B solve.py --out NEW_DIRECTORY
```

The script rebuilds from the JSON it writes, checks the part volumes and the
motion, audits seating, then exports and reopens the closed STEP assembly.
`evidence.json` contains the three absolute poses, measured
distances, named checks and assembly identifiers. `step-check.json`
compares the part definitions and placed occurrences against the native model.
The STEP file stores a static assembly. Keep the JSON to edit or animate it.

## Nominal geometry

All distances are in mm. The left and right origins have Y = Z = 0.

| Pose | Opening | Left X | Right X | Travel each | Coupon gap each | Left sensor gap | Right sensor gap |
|---|---:|---:|---:|---:|---:|---:|---:|
| Open | 44 | −22 | 22 | 0 | 12 | 39.50 | 1.677051 |
| Halfway | 32 | −16 | 16 | 6 | 6 | 33.50 | 0.750000 |
| Closed | 20 | −10 | 10 | 12 | 0 | 27.50 | 1.677051 |

**Guide clearance.** Throughout the move each tongue lies within
11 ≤ |X| ≤ 27. The nearest slot end is at least 4 away. The floor gap is
1 − 0.5 = 0.5 and both side gaps are 2.5 − 2 = 0.5. The jaw block starts
1 above the guide top. The guide excluding its sensor therefore has an exact
0.5 gap to each jaw throughout the stroke.

**Sensor clearance.** Every point of the right jaw satisfies Y ≤ 2.75 or
Z ≥ 12.75. Every point of the sensor satisfies Y ≥ 3.5 and Z ≤ 12. This
establishes a 0.75 separation even as the jaw crosses the sensor. At halfway
the jaw point (19, 2.75, 9) and sensor point (19, 3.5, 9) attain the bound.
On the left, X ≤ −10 on the jaw and X ≥ 17.5 on the sensor. At closure the
points with Y = 5 and Z = 9 at those X limits attain a gap of 27.5.
Including the sensor leaves **0.50 mm minimum on each side**, 0.10 mm above
the specified guide clearance.

Sweep measurements in `sweep.json` use the exact swept volumes. Every
fixed Y,Z section of a jaw along X consists of an interval or is empty.
Translating a nonempty interval continuously through 12 extends it by 12 in
the direction of travel. The diagnostic model extends the block, relief and
tongue accordingly and separates the sensor from the channel for measurement.
Only the fused guide appears in the delivered design.

The independent motion report in `motion-report.json` bounds every
interval against that fused guide. With 64 intervals the half-step displacement
is 0.09375. The conservative bound of approximately 0.40625 exceeds 0.40.

**Centering and seats.** Both pads reach their inner X limits on the complete
coupon side rectangles. Jaw separation is g ≥ 20. The coupon gap on each side
is q − 10 = 12(1 − t), strictly positive before closure with infimum zero.
At closure each jaw shares only the limiting plane X = ±10 with the coupon,
so their interiors are disjoint. Both complete rectangles Y ∈ [−5,5],
Z ∈ [14,20] lie in uncut material. Contact is **60 mm² per side, 120 mm²
total**, with zero contact before closure. The closure audit in `closure-report.json`
checks both full upper blocks, both tongues, opposing planes at nine stations
per seat and zero interference. Only the two jaw-to-coupon pairs receive a
contact allowance at closure. A generic zero-clearance check alone returns
`unknown` for nominal touch under the SDK contact guard.

This verification covers nominal rigid geometry and the prescribed motion.
It excludes fabrication variation, forces, friction and actuation.
