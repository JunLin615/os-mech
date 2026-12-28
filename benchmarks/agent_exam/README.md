# Seven mechanical design exercises

These [briefs](tasks.json) test whether an agent can construct a mechanical design,
explain its fit and export usable nominal geometry. The evaluator measures the submitted
STEP bodies in the prescribed world frame. It also rebuilds the editable JSON and checks
selected reported numbers against its own measurements.

## Issue a blind assignment

Use a clean checkout and a Python environment with this project installed. The following
commands use the repository root and a new run directory.

```sh
uv sync --frozen --python 3.14
uv run --no-sync python -I -B benchmarks/agent_exam/make_stock.py out/exam/stock
uv run --no-sync python -I -B benchmarks/agent_exam/make_stock.py out/exam/stock --verify
uv run --no-sync python -I -B benchmarks/agent_exam/issue.py --stock out/exam/stock --out out/exam/packets
```

Keep the generated stock and its digest file with the evaluator. The writer creates
synthetic AP214 files with generic product names and a fixed timestamp. Verification
checks millimetre units, closed solids, signed volume, face supports, extents and
material probes. Compare digests within a run. A different platform can change bytes.

The staging command checks the recorded hashes before creating any files. It writes
one folder per selected task and prints a separate JSON manifest of file hashes and
byte counts. Repeat `--case ID` for a subset. Use a new output directory for each run.
Keep the manifest with the evaluator.

Give each solver the installed SDK and only its own folder under `out/exam/packets/`.
It contains one task object from `tasks.json` as `brief.json` and any files in
the last column. Keep unrelated briefs, the generator, checks,
previous solutions, tests and control descriptions out of the solver's environment.
A replay after publication measures reproducibility. A claim of blindness also needs
an access record from the original run.

| Task ID | Physical output in `result.step` | Issued files |
| --- | --- | --- |
| `offset-barrel` | Installed barrel, window and ring | None |
| `fixture-bridge` | Adapter plate | `near.step`, `far.step` |
| `tilt-cell` | Fork and cell at +15° | None |
| `gasket-case` | Base, lid and compressed gasket | None |
| `parallel-grip` | Guide, coupon and two closed jaw occurrences | None |
| `duct-bracket` | Bracket alone | None |
| `step-rework` | Edited donor alone | `donor.step` |

Freeze the first output and record any later attempts separately. Review trusted
solver source before running it in an isolated environment. For the archived script
convention, run `python -I -B solve.py --out NEW_DIRECTORY` alongside its issue packet.
Compare the issued file hashes before and after execution. Retain the script and
`SOLUTION.md` for the process review. The grader never runs a solver script.

## Submit artifacts

Use one folder per task, such as `out/exam/results/tilt-cell/`. Include the following
files alongside any explanatory reports.

- `design.json` contains an OS Mech design or assembly. Set the exported pose as the
  default or supply joint overrides in `positions.json`.
- `result.step` contains the physical bodies listed above, in mm. An unnamed compound
  works if it retains all the separate solids in world coordinates.
- `evidence.json` contains the reported measurements. The original trials used different
  field names. To reuse the automatic numerical checks, provide an object named
  `claims` with the scalar keys listed for that task in [the evidence mapping](oracle/evidence.py).
  Dots in those keys are literal. For the barrel, add `rear_witness_z_mm` under
  `claims`. Record the issued donor SHA-256 as `source_sha256.donor` using a nested object.
  The grader checks measured values independently and ignores self-awarded verdicts.
- The gasket task needs an editable `gasket_free.json` outside the installed assembly.
  A separate `gasket_free.step` is checked if present. The bridge task can use the
  registered original fixtures. If supplied, `assembly.json` and `assembly.step` are
  compared to those originals and the submitted adapter. For the bracket, supplied
  `air.step` and `cable.step` are compared to the prescribed envelopes.

The original reports are recognized automatically. For an unfamiliar evidence format,
a reviewer can map the existing fields in the evaluator and rerun it against the frozen
submission. Do not change the solver's geometry or invent missing observations.

## Grade a run

```sh
uv run --no-sync python -I -B benchmarks/agent_exam/grader.py --results out/exam/results --stock out/exam/stock --out out/exam/grade.json
uv run --no-sync pytest -q tests/test_agent_exam.py
```

Repeat `--case ID` to grade a subset. Choose a new output filename each time.
The CLI prints a JSON summary. Exit 0 requires every selected submission to pass
and each associated control to fail the intended physical checks. Exit 1 indicates
a failed or unresolved grade or a missed control. Exit 2 indicates a usage error.

Read `cases[ID].checks` for dimensions, clearances, overlap volumes, intended contact
areas, model comparisons and measured claims. A failed criterion produces `fail`.
Missing inputs or an inconclusive measurement produce `unresolved` unless another
criterion already failed. The control has its own checks, named targets and invariants.
The [evaluator notes](oracle/README.md) explain the formulas and negative controls.

## What this establishes

The evaluator calls Open CASCADE directly for STEP transfer, solid validity, Boolean
material differences, distances and contact areas. It uses the SDK separately to
rebuild the submitted histories. Both use the same kernel. Run trusted CAD inputs in
a suitable isolated environment. Python isolated mode alone does not sandbox native
parsers.

A passing machine report covers nominal geometry and selected numerical claims.
Review the actual solver code, issue records, measurement method and continuous
arguments in the accompanying write-up before judging the whole assignment.
Use a separate review for manufacturing tolerances, loads, materials, sealing
performance or optical performance.
