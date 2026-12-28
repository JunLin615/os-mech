# Double-Gauss rear baffle

Run this example from the OS Mech repository root with its environment active.
Choose a new output directory for each run.

```sh
python -I -B examples/double_gauss/baffle.py --out out/double-gauss
```

The script builds three annular solids, exports each to STEP, reads those files back
and probes each original and imported solid with the same 33 finite rays. The example
uses only OS Mech and the bundled JSON. OS Optics is needed only to regenerate the rays.

| Candidate | Bore radius | Clear | Blocked | Minimum radial margin |
| --- | ---: | ---: | ---: | ---: |
| `clear` | 7 mm | 33 | 0 | +0.409120 mm |
| `blocked` | 6 mm | 27 | 6 | −0.590880 mm |
| `sized` | 6.85 mm | 33 | 0 | +0.259120 mm |

The `blocked` design is a negative control. The run succeeds when both controls give
the expected decisions, including the six named obstructions, and the sized bore
meets the requested margin. Exit 0 indicates success, 1 a failed check, 2 an input
or output error, and 3 an inconclusive measurement.

## Read the evidence

The output directory contains editable `*.design.json` files, their corresponding
`*.step` files, `report.json` and `sha256.json`. The last file records byte digests
for all seven preceding files. STEP headers contain the export time. The report keeps
the geometry measurements and design identifiers independent of these timestamps.

Open `report.json` and find `candidates.blocked.rays`. For example, `plus5_05` enters
the front face at (6.590880, 0, 45) mm and reaches the bore at (6, 0, 52.140201) mm.
The straight segment inside the wall measures 7.164608 mm. This is the geometric
length that would cross opaque material. A physical ray stops at the first hit.
The `native` and `step` entries give the paired measurements. Each interval has
world XYZ entry and exit points, distances measured along the ray from its start,
and the length inside material. A verified clear ray has zero material length.

Each probe must agree with the radial bound and its counterpart after STEP import.
An unresolved boundary contact yields `unknown` with null material length for that
probe. A ray that could pass outside the outer wall, differing interval counts,
or witnesses that differ by more than 0.000001 mm also give an inconclusive result.
The same guard applies near the bore. A changed or incomplete fixture fails the
digest check before any designs are written.

## Size a replacement

The default example asks for a 0.25 mm radial reserve. Change it with
`--margin-mm 0.5` to obtain a 7.10 mm bore radius. Sizing enlarges the 6 mm bore
in steps of 0.01 mm while leaving the outer radius and both face positions fixed.
The margin criterion applies to the sized bore. The two controls always test for obstruction.
The report gives the preceding grid radius and its margin. For the default request,
6.84 mm would leave only 0.249120 mm. The chosen 6.85 mm is the smallest radius
on this grid that meets the request. A positive wall is required. No manufacturing
minimum wall thickness is assumed.

The margin is bore radius minus the largest sampled transverse radius between the
two faces. It measures radial reserve at equal Z. It does not give the shortest
three-dimensional distance between a ray and the solid.

## Reference rays

The `segments` array in [double_gauss_rays.json](double_gauss_rays.json) holds 33 finite lines
in millimetres. Each entry gives a stable `ray_id`, the original OS Optics `path_id`, a field
angle, normalized entrance pupil coordinates and two XYZ endpoints. Reading the file requires
only a JSON parser.

The frame is right-handed with the first lens vertex at the origin. Light travels toward +Z.
Positive field angles rotate +Z toward +X about +Y. The last lens vertex is at z = 38.81 mm and
the prescribed image plane is at z = 69.41 mm. Both endpoints are interpolated on the final
traced air segment, at z = 40 and 68 mm. They bound the usable interval for a mechanical check.
The axial field's largest sampled radius shrinks from 4.881 to 0.269 mm across this interval.

## Independent radial check

Place an opaque annular cylinder on the Z axis from z = 45 to 55 mm with an outer radius of 8
mm. A ray's radial distance is convex along a straight line, so the larger radius at the two
ends of this slab determines whether the ray stays inside the bore. All samples stay inside the
cylinder's outer radius. The largest radius in the slab is 6.590880070 mm.

The narrow bore blocks `minus5_08`, `minus5_09`, `minus5_10`, `plus5_05`, `plus5_06` and
`plus5_12`. All 13 axial samples pass. These counts describe the sampled geometry only. They do
not certify continuous pupil coverage or account for tolerances, diffraction, scattered light,
ghosts or optical power.

## Optical source and sampling

The [public OS Optics fixture][lens] is a six-element objective constructed for OpenSci tests.
Its repository carries the [MIT license][license], copyright (c) 2026 JunLin615. This example
distributes derived coordinates. The optional exporter reads the original CSV, including its
two inline glass models, from that checkout.

[lens]: https://github.com/JunLin615/os-optics/blob/dd23cc18c12b490b3145c5dd6d1b9decbfac3637/tests/fixtures/prescriptions/double_gauss_6.csv
[license]: https://github.com/JunLin615/os-optics/blob/dd23cc18c12b490b3145c5dd6d1b9decbfac3637/LICENSE

The exporter uses `import_prescription`, `merge_into_project` and `trace_system_pupil`. The
object lies at infinity. The vacuum wavelength is 550 nm. The air is at 20 °C and 101325 Pa. The
`FLOAT_BY_STOP` setting projects the physical iris to an entrance pupil of radius 8.472639779 mm
at z = 29.465397663 mm. Each of the −5°, 0° and +5° fields launches one central sample, four at
half radius and eight at full radius. For each tilted field, three rim samples hit the optical
stop. The `optical_clips` array records all six separately from the 33 direct image arrivals. No
launched samples were otherwise omitted. Each arrival crossed ten refracting surfaces and the
iris. OS Optics reported `BULK_LOSS_NOT_ESTABLISHED` for both glasses. The trace supplies
geometric positions only.

## Optional optical reproduction

Use an editable checkout of `JunLin615/os-optics` at `dd23cc18c12b490b3145c5dd6d1b9decbfac3637`.
The imported source reports engine 0.18.0 and schema 1.14.0. The reference environment used
CPython 3.14.8, NumPy 2.5.3, SciPy 1.18.1, Pydantic 2.13.5 and Shapely 2.1.2. No catalog,
network or renderer is required.

Run the following in PowerShell from the directory containing this file, with `$optics` set to
the absolute checkout directory. The first command checks the existing JSON against a fresh
trace. Pass `--write` to replace it. The second command independently replays the CSV with
Python's standard library, using paraxial pupil projection, sphere and plane intersections,
vector Snell refraction and the two bore checks.

```powershell
& "$optics\.venv\Scripts\python.exe" -I -B .\export_double_gauss.py
& "$optics\.venv\Scripts\python.exe" -I -B .\verify_double_gauss.py $optics
```

The independent check matched all six iris clips and all 66 endpoint positions, with a maximum
Euclidean discrepancy of 5.45 × 10⁻¹⁰ mm after rounding to nine decimal places. The reference
JSON SHA-256 with LF newlines is
`30f907056e8111911ae72ff47f04929bf45b174cda1576cab9ecd46ad3160b84`.
