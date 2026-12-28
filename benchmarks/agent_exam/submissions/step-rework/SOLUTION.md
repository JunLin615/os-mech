# Replacement bushing rework

Run `python -I -B solve.py --out NEW_DIRECTORY` with the OS Mech wheel installed.
The directory must be new. The script reads `donor.step` beside itself, leaves it
untouched and writes three files.

- `design.json` embeds the imported solid and the three successive cylindrical cuts.
- `result.step` contains the edited solid in its original coordinates.
- `evidence.json` records input and output digests, geometric selections, translator
  diagnostics, named checks and measurements from reimporting the exported file.

The original input had 33,989 bytes and SHA-256
`77fb6af83f5f73c30b2a5c507182bad9503a4397d68f9714f5a907f8d719b36e`.

## Selection and geometry

The main faces are the largest opposing horizontal seats. They lie at Z = 3 and
11 mm. The raised outer cylinder begins on the upper seat. Only one vertical
through bore spans exactly the main seats and lies entirely outside the boss.
The code passes its measured geometric reference to `edit_bore`. It stops on an
ambiguous selection. No face number or source coordinate is used to pick the bore.

| Reimported feature | Axis XY (mm) | Z interval (mm) | Diameter (mm) |
| --- | --- | --- | --- |
| Lower bore | 21, −14 | 3 to 9 | 8, originally 6 |
| Counterbore | 21, −14 | 9 to 11 | 12 |
| New through hole | 39, −14 | 3 to 11 | 3 |
| Preserved boss wall | 51, 0 | 11 to 14 | 12 |
| Preserved boss bore | 51, 0 | 3 to 14 | 4 |

All axes are parallel to +Z. The flat annular seat faces +Z and has area
20π mm². A vertical material probe at (26, −14) crosses solid only from Z = 3
to 9 mm, confirming the 2 mm recess opens above the seat. The SDK's `through`
label on a coaxial stage describes centerline access. Its Z interval gives the
actual wall extent.

## Material balance and preservation

The first cut removes (4² − 3²) × 8π = 56π mm³. The second removes
(6² − 4²) × 2π = 40π mm³ around the already enlarged hole. The offset drill
removes 1.5² × 8π = 18π mm³. The total loss is **114π ≈ 358.141562509 mm³**.
The original volume of 18,614.867258771 mm³ becomes 18,256.725696262 mm³.

The SDK's Boolean comparison of the original and reimported solids reports
zero added volume. The two connected removed regions have the expected volumes
and bounds. The two cuts on the target axis touch and form a single removed
region. Both regions lie away from the boss and corner. All six vertical side
faces retain their original normals, extents, centroids and areas. The inset
walls at X = 58 and Y = −19 bound the open 10 × 7 mm corner. The probe at
(63, −22.5) finds no material before or after the edit. The boss keeps its
32π mm² top annulus and its full outer and inner walls.

The output is one closed, valid, Boolean-ready solid. Reimport and comparison
against the serialized design show zero added and zero removed volume. A fresh
replay produced an identical design. The STEP export timestamp changed, so the
STEP digest changed as well. The geometry remained identical.

## Scope

The selection assumes a single solid in mm with horizontal main seats, one
recognizable vertical raised boss, a unique qualifying bore and an axis-aligned
open corner. All comparisons are nominal geometry checks. The numerical limits
are 10⁻⁶ in the corresponding length, area or volume units and 10⁻⁹ for unit
vector distance. They do not specify manufacturing tolerances, installation fit
or cutter accessibility. A modified design or a different donor needs fresh checks.
