# Fan bracket with a right-angle cable passage

Rebuild from this folder with `python -I -B solve.py --out NEW_DIRECTORY` and the installed OS Mech wheel. The directory must be new. All coordinates are in mm.

Open `result.step` for the part alone. Overlay `air.step` and `cable.step` at the origin to see operating space. Their editable counterparts are `design.json`, `air.json` and `cable.json`. Run `os-mech run design.json --requirements requirements.json` in the output directory to repeat the five solid clearance checks. Each check includes a full reference solid.

## Material budget

The 80 × 50 × 4 base and the 80 × 4 × 24 rear flange share the face at Z = 4 over Y = 46 to 50. The blank volume is 23,680 mm³. Each tool overtravels 1 mm at both ends. The cuts are mutually disjoint within the stock.

| Cut | Geometry | Location |
| --- | --- | --- |
| Fan | Ø30 along Z | XY (24, 22) |
| Four mounts | Ø3.2 along Z | XY (7, 5), (7, 39), (41, 5), (41, 39) |
| Base port | Ø10 along Z | XY (64, 16) |
| Rear port | Ø10 along Y | XZ (64, 16) |
| Two tie slots | 3 × 8 along Z | XY (55, 36), (73, 36) |
| One rear window | 38 × 14 obround along Y | XZ (27, 16) |

The window joins a 24 × 14 rectangle to two R7 semicircles centered at X = 15 and 39, Z = 16. The complete profile occupies X = 8 to 46 and Z = 9 to 23. It leaves 5 mm above and below the opening in the upright flange. Its area is 336 + 49π = 489.938040 mm². The measured XZ section at Y = 48 checks that area independently after allowing for the rear port and the 4 mm base.

The finished volume is 23,680 − 4[π(225 + 4 × 1.6² + 2 × 25) + 48 + 336 + 49π] = **17,943.816286 mm³**. This leaves 556.183714 mm³ below the limit. STEP reimport checks for one solid and compares the material with the source.

## Continuous clearance proof

The Ø8 cable section follows two tangents and an exact circular arc in the X = 64 plane. For the bend, C(θ) = (64, 28 − 12 cos θ, 4 + 12 sin θ) for 0 ≤ θ ≤ π/2. The start tangent is +Z and the end tangent is +Y. The through point uses cos θ = 0.6 and sin θ = 0.8.

| Route | Start | End | Length (mm) | Minimum to bracket (mm) |
| --- | --- | --- | ---: | ---: |
| Rise | (64, 16, −8) | (64, 16, 4) | 12 | 1 |
| Bend | (64, 16, 4) | (64, 28, 16) | 6π ≈ 18.849556 | 1 |
| Run | (64, 28, 16) | (64, 58, 16) | 30 | 1 |
| Total | | | 42 + 6π ≈ 60.849556 | 1 |

Each straight crosses its coaxial R5 port, so the radial gap is 5 − 4 = 1 mm. The rise remains at least 26 mm from the flange. The horizontal run remains at least 8 mm above the base.

For the bend, put e = 12(1 − cos θ) and h = 12 sin θ. These give the center's horizontal offset from the vertical bore axis and its height above the base. Then h² = e(24 − e). All base material is at Z ≤ 4 and at radial distance ≥ 5 from the bore axis. The squared distance from the center to that material is at least h² + max(5 − e, 0)².

- For 0 ≤ e ≤ 5 the bound is 25 + 14e ≥ 25.
- For 5 ≤ e ≤ 12 it is e(24 − e) ≥ 95.

Every point of the section lies within 4 mm of its center, so every slice of the bend clears the base by at least 1 mm. The pair (68, 16, 4) and (69, 16, 4) attains this bound at the inlet. The bend center stays at Y ≤ 28, giving at least 46 − 28 − 4 = 14 mm to the flange. The proof covers every angle. The SDK also measures the complete swept solid and each segment separately.

The R14 air cylinder runs from Z = −5 to 32 through the R15 aperture, giving 1 mm there and at least 10 mm to the flange. Air ends at X = 38 and the cable starts at X = 60. Their 22 mm separation is attained at Y = 22. The full rectangular tie corridors span Z = −8 to 32. Each stays 3.5 mm from the cable and at least 15.5 mm from air by X separation. Both lie forward of the flange. The through cuts leave each slot interior clear.

## Evidence and scope

- `evidence.json` records named outcomes, measured bores and slots, lengths from swept volume divided by 16π, and nearest point pairs.
- `report.json` contains the SDK bracket checks. `access.json` records cable separation from air and the rectangular tie corridors.
- `sections.json` contains the two sections and vertical probes. `transfer.json` contains STEP diagnostics and the material comparison.
- The assessment covers nominal geometry. It excludes manufacturing tolerances, structural strength, airflow, cable stiffness and actual tie or connector dimensions. The tie corridors model straight access through the specified slots.
