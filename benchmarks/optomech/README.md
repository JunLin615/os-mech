# Six optomechanical design flights

A finite ray can miss the rim of a bad cell at every coarse sample. The zoom
case below keeps both the original and revised cells so a test can demonstrate
that failure and detect the difference on a second set of launches.

## Run

Use Python 3.14 and the frozen environment from the repository root. Use a
new output directory for each run. The default flight runs offline with OS
Mech, its matching kit and the native CAD kernel.

```sh
uv sync --frozen --python 3.14
uv run --no-sync python -I -B benchmarks/optomech/flight.py --kit-source --out out/optomech
```

Repeat `--case NAME` for a subset. The manual [flight job](../../docs/flight.md)
runs all six. Ordinary unit tests do not rebuild these assemblies. With the
two mechanical wheels installed, omit `--kit-source` and use that environment's
Python. The benchmark inputs live in this checkout, outside the runtime wheels.

To regenerate the optical evidence, install [OS Optics 0.19.0](https://github.com/JunLin615/os-optics/tree/a5ef9ea938875a3db76cdcf3a80159d675c8d7ae)
and the [OS Optics Kit revision with finite export](https://github.com/JunLin615/os-optics-kit/tree/52eb01d075333a0960b1884186779f939d26621c)
alongside the two mechanical packages in a separate environment. Match the
commits when building wheels. The original optical kit with the same development
version predates this exporter.

```sh
python -I -B benchmarks/optomech/replay.py --only published zoom
python -I -B benchmarks/optomech/flight.py --optics --out out/retraced
```

`replay.py` needs just the two optical packages. It launches the original
Projects from `launches.json`, which stores initial conditions and the historical
IDs to compare. It checks the complete ordered vertex sequence for every
selected path against the retained samples within 10⁻⁷ mm. The combined
`--optics` run checks the producer's original packets directly. It also
repeats the physical controls with the new vertices mapped to the historical IDs.
Some recorded polarization branches have identical geometry. They retain
separate identities on direct handoff. The optomechanical scope is the supplied
finite lines at the specified poses. Use optical exclusion counts to account for
dropped or incomplete samples.

## Corpus and controls

| Case | Installed bodies | Regular paths | Physical control and expected result |
| --- | ---: | ---: | --- |
| [lens](cases/lens) | 28 | 168 | Six-element double Gauss. Reduce the front retainer radius from 16.35 to 11.2 mm. It clips 48 paths. Inserting the bonded pair from the wrong end also hits the barrel partway through travel. |
| [published](cases/published) | 24 | 144 | 299.981 mm objective. Reduce the cap opening from 20.55 to 18.4 mm. It clips 59 paths. A 2.65 mm driver interferes with the front screw. |
| [zoom](cases/zoom) | 127 | 523 | Wide, middle and telephoto. Both revisions pass the sparse set. The original cells obstruct all 11 targeted records and the revised cells pass them. The same 20 mm group lift clears at Wide and strikes the adjacent optics at Tele with the guide removed. |
| [spectrograph](cases/spectrograph) | 81 | 128 | Folded reflection grating. Narrow the camera bezel to 4.2 mm radius and 24 paths hit. The nominal slit admits a rectangular gauge with 3.345 µm side clearance. Foil shifts of 10 and 40 µm cause interference. |
| [interferometer](cases/interferometer) | 68 | 388 | Michelson branches. Insert an opaque part and 48 paths hit. A short tool puts the holder into the cover even though its bit fits. |
| [sheet](cases/sheet) | 15 | 97 | Cylindrical light sheet at 488 nm. A narrowed throat clips 32 paths. A valid central thickness must still leave the spherical fit unresolved. |

The 11 zoom records correspond to eight distinct launches. One launch can
hit several cell rims. Keep each address and check the obstructing instance,
segment and measured length. In all, the regular and targeted archives contain
1,459 path records, 34,604 vertices and 33,145 segments. A clear result cannot
establish clearance for untraced rays, a beam envelope or intermediate zoom states.

## Interpret the evidence

- Each case contains an editable mechanical assembly, BOM, instance roles,
  optical project inputs, finite samples and a separate reference. The harness
  rejects changed or missing inputs using [MANIFEST.sha256](MANIFEST.sha256).
  Original archive hashes in the references describe the initial files before
  repacking. The manifest covers the distributed data, canonicalizing CRLF to LF.
- At the default pose, audit all 14,278 unordered pairs across the six assemblies.
  The exact inventory includes 406 permitted contacts. A changed contact set,
  overlap or unresolved pair cannot pass. The interferometer has two contact
  components of 60 and 8 bodies because the nominal model simplifies threads.
- Generate each assembly STEP, import it and compare all 200 product definitions,
  volumes, instance references and frames against the source and earlier
  measurements. Check 42 lens or filter occurrences forwards and backwards,
  in world coordinates and through independent chord fits. The STEP is a
  snapshot. The source assembly retains the joints.
- Three cover studies supplement existing parts with named planes. Test
  137 moving/fixed pairs per direction, including five explicit seats. Dropping
  the seat requests must leave contact unresolved. The zoom rail control also
  remains unresolved. The group checks assume the declared removals.
- Thirteen driver trials include clear, failed and unresolved approach controls.
  The spectrograph compares 243 accelerated and exhaustive gauge pairs.
  The evidence addresses nominal geometry. Preload, stress, turning torque,
  manufacturing tolerance and physical alignment require additional work.

`report.json` records package versions, input manifest, enabled optical checks,
per-case results, totals and failures. Each design directory contains the STEP
and full measurement evidence. A failed expectation returns nonzero. The runner
continues through the other selected cases and records their outcomes. Never
use a failed control to establish that a design passes.

## Provenance

[Source revisions](source.json) describe the original studies. The optical
prescriptions and numerical projects are included with their source notices.

- [Double Gauss](cases/lens/LICENSE) uses the OS Optics `double_gauss_6.csv` test prescription.
- [Objective attribution](cases/published/attribution.json), [its upstream notice](cases/published/licenses/notice-01.txt)
  and [OS Optics Lens license](cases/published/LICENSE) accompany `lens-10e970334502`,
  revision 3, citing US4324458.
- [Zoom provenance](cases/zoom/provenance.json) and [license](cases/zoom/LICENSE)
  accompany `lens-07265ceeb309`, revision 1, citing US20250172790A1, numerical example 1.
- [Spectrograph data notice](cases/spectrograph/NOTICE.md) identifies the source
  of the glass coefficients. The nominal interferometer uses custom components.
- [Light sheet license](cases/sheet/LICENSE) accompanies the OS Optics Kit example.

The study dimensions, support assumptions and material labels have no supplier qualification.
