# Ten machine design flights

This manual suite rebuilds seven independent machine designs and three follow-up
designs. The inputs are editable native assemblies, alternative states, small
studies and fixed references. The scripts use the installed OS Mech API and Kit.
No fixture executes Python supplied by a design, loads a rendering package or
requires an optics installation.

## Run locally

From the repository root, choose a new directory for evidence.

```sh
uv sync --frozen --python 3.14
uv run --no-sync python -I -B benchmarks/machines/flight.py --kit-source --out out/machines
uv run --no-sync python -I -B benchmarks/machines/flight.py --kit-source --case toggle --case carriage --out out/stations
```

Omit `--kit-source` when the corresponding Kit wheel is installed. A repeated
`--case` selects a subset. The default is all ten. The [manual workflow](../../docs/flight.md)
uses the complete set only for `flight`. The normal unit tests check manifest
integrity without running these assemblies.

The runner returns zero when **the measured outcomes match the expectations**.
For example, accepting the shallow gear penetration or overlooking the retained
cover screw fails the flight. The counterexample can remain in a design after a
successful replay. Read `report.json` for the actual case list, identities and
totals, then inspect each case directory's `handoff.json`, new `assembly.step`
and one JSON record per group of controls. An unexpected failure leaves a
nonzero result even if later cases succeed.

## Cases and controls

| Original assembly | Instances | Definitions | What the engine has to detect |
| --- | ---: | ---: | --- |
| [Hand-cranked reducer](inputs/reducer/assembly.json) | 11 | 8 | A late engagement fault on a raised tooth, deep interference, and an earlier 1.23 µm material chord when the common Boolean reports zero volume. Retest both body orders and both section directions. A longer retainer screw exceeds blind depth. |
| [Six-position indexer](inputs/indexer/assembly.json) | 19 | 12 | Outward journal play widens the handoff window. A joint and radius corner at 61.85° admits 0.503° of bounded connected travel on the stated pairs. A short sampled run leaves the physical upper bound open. |
| [Over-centre toggle](inputs/toggle/assembly.json) | 27 | 13 | Both equal-radius ears must engage the intended pin. A wrong ear misses by 14.8 mm. Dimensional corners combined with pivot displacements violate the retained stroke even when separate sweeps pass. |
| [Belt carriage](inputs/carriage/assembly.json) | 59 | 27 | A 75 mm slide coordinate drives both pulleys −675°. Rebuild the belt and ribbon together. Reject a stale ribbon and premature reader removal. A bridge gauge has to bear on both rails. |
| [Folded instrument chassis](inputs/chassis/assembly.json) | 51 | 15 | The hood follows a reversible 80 mm move with four caps removed. One retained screw stops it. Check split lands, 18 seating controls, a fan insertion and driver and tapped geometry independently. |
| [Three-way valve](inputs/valve/assembly.json) | 15 | 11 | A compact OFF state can cross-connect. Recheck three sets of 7,200 angular cells. A +10° channel offset can pass a thin probe while blocking a 4 mm bent gauge. |
| [Snap-fit counter](inputs/snap/assembly.json) | 7 | 7 | A thicker arm reaches the PCB. The single-tool exchange has sampled clearance despite the intended two-tool constraint. |

| Follow-up assembly | Instances | Definitions | What remains conditional |
| --- | ---: | ---: | --- |
| [Revised indexer](inputs/indexer_robust/assembly.json) | 15 | 10 | The revised fit narrows the sampled window for the declared offsets. This covers specific handoffs and tolerance choices. |
| [Long-pin counter](inputs/snap_robust/assembly.json) | 7 | 7 | Longer pins block the earlier exchange while smaller rolls still permit sampled exchanges. |
| [Dual-input interlock](inputs/interlock/assembly.json) | 13 | 11 | The 56 prescribed roll paths to 28 endpoints are obstructed. A hook can hold the yoke away from its reset pose. Single-tool opening in general remains undetermined. |

Controls on constrained shapes use prescribed positions, section assumptions
and rigid parts. They do not measure load, friction, pressure, physical
insertion force, spring response or leakage. The procedures declare initial
removals explicitly. The carriage starts its two-step service test after four
screws have been removed and the connector unplugged. The separate direct
lift control starts from the installed geometry. Local contact samples do not
establish preload or full-area support. Read the coverage in each result.

## Evidence and regeneration

[manifest.json](manifest.json) lists 55 inputs. For each input hash the parsed
tree as UTF-8 JSON with sorted keys, non-ASCII preserved, no whitespace and
finite numbers. An unlisted or unconsumed input, a changed digest or a missing
case fails the run. Keep the acceptance data separate from the current
evaluator. Regenerating expected outcomes from the run under test would hide
regressions.

- The first seven submissions have 189 occurrences and 93 part definitions.
  With follow-ups these totals become 224 and 121, counting definitions per
  assembly. Each case's `reference.json` combines the submitted per-instance
  BOM and an independent inspection of the submitted STEP snapshot.
  [Handoff checks](handoff.py) verify product identities, world frames, bounds,
  volumes, the solids and their new STEP round trip. They inject a missing or
  duplicated occurrence, a wrong reference and a 10 µm displacement.
- Nominal audits include 3,893 within-assembly pairs. The frozen obligations
  require 223 contacts within 0.000002 mm (2 nm) and remeasure 145 nearby openings.
  One independent distance originally used the tilted local pole of the
  toggle's spherical button. The world minimum lies under the sphere centre.
  `spherical_contact` keeps the original 0.000603713 mm **pole** gap. The
  flight measures the pole and the true support on both native and reimported
  solids. Only the latter is a required bearing contact.
- The seven original [local contact checks](land_checks.py) use 397 fixed
  interior stations. Repeat the declared lands after lifting, rolling and
  embedding the opposite member. A side stop can retain zero pair distance
  while an entire bearing patch separates.
- [Motion and variation checks](operation_checks.py) use reduced active
  assemblies for repeated trials, with additional original-assembly witnesses.
  The 18-point toggle study retains the two failing extremes with isolated
  and combined controls. The 42-point indexer study separates sampled runs
  from bounded motion. The [station checks](station_checks.py) drive the
  supplied follower variants and explicitly test stale selections.
- Native solids and the finite controlling inputs are under [inputs](inputs).
  Larger STEP files, rendered previews, execution logs, and precomputed
  verdicts are generated or omitted. No precomputed verdict substitutes for a
  new query. Review changes to native inputs, tolerances and controls together.
