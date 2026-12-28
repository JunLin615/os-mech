# Fixture bridge

The adapter is a 64 × 40 × 12 mm plate occupying X [−32, 32], Y [−20, 20] and Z [0, 12]. Its measured volume is **28,452.342077 mm³**. The assembly uses the original world frame throughout.

## Rebuild

Run `python -I -B solve.py --out NEW_DIRECTORY` with OS Mech installed. Keep both input STEP files alongside the script. The output directory must be new.

| File | Contents |
| --- | --- |
| `design.json`, `result.step` | Editable adapter history and single-solid export |
| `assembly.json`, `assembly.step` | Three fixed occurrences, including the two imported fixture solids at identity |
| `evidence.json` | Measured interfaces, individual clearances, all ten cut pairs, edge margins, contact areas, optical gauge and STEP comparisons |
| `contact-audit.json` | OS Mech audit of seated pairs and four contact stations per land |

## Measured interfaces

All values are in mm. The near and far fixture bases occupy X [−36, 36], Y [−24, 24] and Z [−6, 0] and [12, 18], respectively. Both through-bores have radius 6 on the Z-parallel line through (3, −1). The plate adds 0.40 to the larger radius, yielding a 6.40 radius passage. The common opening of all three solids is 12 mm in diameter.

| ID | Centre (X, Y) | Projection | Root → tip Z | Blind pocket | Floor Z | Side gap | Tip gap |
| --- | --- | --- | --- | --- | --- | --- | --- |
| near-1 | (−20, −9) | R3 | 0 → 3 | R3.25, depth 3.40 | 3.40 | 0.25 | 0.40 |
| near-2 | (19, −10) | R2 | 0 → 2.50 | R2.25, depth 2.90 | 2.90 | 0.25 | 0.40 |
| far-1 | (2, 12) | 16 × 6 | 12 → 8 | 16.5 × 6.5, depth 4.40 | 7.60 | 0.25 on every side | 0.40 |
| far-2 | (22, 6) | R2.50 | 12 → 8.50 | R2.75, depth 3.90 | 8.10 | 0.25 | 0.40 |

The rectangular key and its pocket have sides parallel to X and Y with square corners. All round clearances in the table are radial.

## Geometric checks

1. I identified each broad inward plane from its area and outward normal. Sections at Z = 1.25 and 10.25 expose every projection. Analytic circles and four straight edges determine the profiles. Axial material intervals locate tips. A bidirectional Boolean comparison of each reconstructed fixture against its input yielded zero added and removed volume.
2. I reimported the finished adapter. A local box clipped each actual fixture projection to the plate span. Its minimum distance from the adapter was 0.25 mm in all four cases. Independent sections measured the pocket walls and axial probes measured the floors. Subtracting the delivered plate from local windows recovered each complete void. Boolean comparison with the measured constant-section prisms verified the full depths and square corners.
3. The minimum distance among the ten void pairs was **3.35 mm**, from the top of the passage at Y = 5.40 to the rectangular pocket at Y = 8.75. The smallest perimeter margin was **4.75 mm** from that pocket at Y = 15.25 to the edge at Y = 20. The smallest blind floor left 7.60 mm of stock. Blank volume minus the five measured void volumes agrees with the delivered solid.
4. Both fixture bases cover the plate footprint. Each exclusion in a fixture land lies inside the corresponding larger adapter opening. Consequently the entire remaining land on each adapter face is supported. Contact area is **2,382.232980 mm²** at Z = 0 and **2,300.312070 mm²** at Z = 12. The static audit found zero gap and zero overlap volume for each pair. Four trimmed-face stations per land confirmed opposing normals and coincident surfaces. Contact allowances apply only to the seating audit. Projection gaps use separate positive-distance checks.
5. A coaxial R5.99 gauge spanning Z [−7, 19] cleared the fixtures by 0.01 and the adapter by 0.41. Its undersize permits a positive-distance check. Through-bore recognition, full-void comparison and the two reconstructed fixtures establish the exact common radius. Reimporting the posed assembly also confirmed all three identity placements and unchanged material.

## Scope

The script handles this family of axial fixtures with circular pins and axis-aligned rectangular keys separated in plan. Dimensions describe nominal solids. They do not certify process tolerances, strength, optical performance or a fabrication route for sharp internal corners. Opposing pins capture the plate while both fixtures are held fixed. Removal requires separating the fixtures axially to disengage their straight projections. The submitted assembly keeps the original poses and makes no claim of removal with both fixtures locked in place.
