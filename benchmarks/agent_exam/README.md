# Seven mechanical design exercises

These [briefs](tasks.json) test whether an agent can construct a mechanical design,
explain its fit and export usable nominal geometry. The evaluator measures the submitted
STEP bodies in the prescribed world frame. It also rebuilds the editable JSON and checks
selected reported numbers against its own measurements.

## Replay the seven submitted solutions

Use a trusted source checkout with OS Mech installed. Each replay command
creates a new directory. The last command runs just the two tasks that inspect
incoming STEP files.

```sh
uv sync --frozen --python 3.14
uv run --no-sync python -I -B benchmarks/agent_exam/replay.py --out out/exam-replay
uv run --no-sync python -I -B benchmarks/agent_exam/replay.py --out out/exam-step --case fixture-bridge --case step-rework
```

[replay.py](replay.py) regenerates and verifies the stock, then calls
[issue.py](issue.py) for fresh temporary packets. It copies only the corresponding
reviewed `solve.py` and `SOLUTION.md` alongside each packet. It checks the published
script digest before launch and verifies the packet's file list and SHA-256 digests
before and after execution. Each script runs once in its own directory under the
same interpreter with `-I -B`. The independent [grader](grader.py) then reads the
artifacts and tests its negative controls. Review the checkout before running it.
Digest checks and isolated Python imports provide no sandbox.

| File under the new directory | What to inspect |
| --- | --- |
| `replay.json` | Overall `passed`, per-case solver exit, wall seconds, input verification, grade and control rejection |
| `issue.json`, `stock/` | Issued byte counts and hashes, generated STEP inputs and their verification record |
| `logs/<id>.log` | Combined solver output and diagnostics |
| `results/<id>/` | Editable design, STEP export, measured evidence and task-specific reports |
| `grade.json` | Independent measurements, reported-value comparisons, design and export hashes, and control checks |

Exit 0 requires every solver to finish successfully with intact inputs, every
selected design to pass and every corresponding control to be rejected. Exit 1
indicates a failed run or grade. Exit 2 indicates invalid arguments or an unavailable
destination. Check the top-level `passed` flag even when the grade summary looks good.
A script can exit unsuccessfully after writing usable geometry. Use a fresh output
directory for each run. Repeated IDs run once.

The `first_packet_match` and `first_design_match` fields compare raw bytes with the
original trial. They are diagnostic. Generated STEP stock, embedded BREP data and
JSON line endings can vary across platforms. Export timestamps can change even on
the same host. The run checks input integrity against its own issue manifest and
judges geometry through the grader. The issued brief must match the original.

## What happened in the first trials

[first_run.json](first_run.json) records the SDK commit and wheel digest, original
file sizes and hashes, process timings, recorded errors and later review outcomes.
The links below open each solver's reasoning. Times in seconds include interpreter
startup and the solver's own measurements. They exclude authoring and independent
grading. Model billing data was unavailable.

| Submission | First complete build (s) | Repeat (s) | Recorded errors |
| --- | ---: | ---: | --- |
| [Offset barrel](submissions/offset-barrel/SOLUTION.md) | 7.189 | 7.404 | None |
| [Fixture bridge](submissions/fixture-bridge/SOLUTION.md) | 7.865 | 6.942 | One Python error before building |
| [Tilt cell](submissions/tilt-cell/SOLUTION.md) | 4.313 | 3.919 | One CLI discovery error |
| [Gasket case](submissions/gasket-case/SOLUTION.md) | 2.598 | 3.080 | None |
| [Parallel grip](submissions/parallel-grip/SOLUTION.md) | 4.103 | 3.755 | One API error in a separate diagnostic |
| [Duct bracket](submissions/duct-bracket/SOLUTION.md) | 2.865 | 2.664 | None |
| [STEP rework](submissions/step-rework/SOLUTION.md) | 3.497 | 3.606 | None |

Six scripts completed on the first invocation. The fixture bridge solver stopped
after 2.868 seconds while parsing section points and ran again after a Python fix.
All seven first **complete** builds passed their solver checks. No trial recorded
a geometry repair. Some solvers subsequently added verification evidence. An
independent replay of the submitted scripts reproduced all seven initial
`design.json` files byte for byte, passed all seven grades and rejected all seven
controls. This result covers the submitted evidence, including those refinements.
Replaying the scripts cannot measure a new agent's ability to solve an unseen brief.

The original `solver_sha256` and `bytes` for `solve.py` and `SOLUTION.md` refer to the
archived submission before formatting and cleanup of local output links. Earlier
script revisions are unavailable. The `design_sha256`, `first_step_sha256` and output
byte counts refer to the first complete build. `published_solver_sha256` pins the
reviewed source here. Publication changes include import ordering, formatting,
explicit default `zip` behavior and removal of an unused loop binding.

## Measure context and inference separately

[Text sizes](text_sizes.json) count each published UTF-8 artifact independently
with `o200k_base`. Across the seven cases the briefs use 2,952 tokens, the
published Python files 28,211 and the design notes 7,720. These figures estimate
the cost of reading the saved text. They exclude the STEP stock, prompts, tool
traffic, retries, hidden reasoning and model output outside those files. Actual
inference usage for the original trials is unavailable and remains `null`.

Recompute with a separate environment. The optional tokenizer may download its
vocabulary on first use. Neither the engine nor the grader imports it.

```sh
uv run --no-project --with tiktoken==0.14.0 python -I -B benchmarks/agent_exam/text_budget.py
```

For a new measured run use `--submissions DIRECTORY --usage FILE --out NEW_FILE`.
The directory must contain the seven case subdirectories with `solve.py` and
`SOLUTION.md`. The usage JSON maps each case ID to measured integer
`input_tokens` and `output_tokens` from the caller, including retries. Keep
model, cache and accounting policy with the source log. The tool requires a
complete log before summing it. Artifact counts have no effect on grading.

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
uv run --no-sync pytest -q tests/test_agent_exam.py tests/test_exam_replay.py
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
