# Flight checks

Use a flight to inspect a specific revision after a set of changes, when investigating
platform differences or before a release decision. Day-to-day work can use
[focused checks](../CONTRIBUTING.md#choose-the-checks). A flight is advisory and manual.

## Pick the revision

Record the target commit SHA, the question under investigation and the expected results.
Once [CI](../.github/workflows/ci.yml) is on the default branch, use **Actions → CI →
Run workflow** with the selected branch and `flight`, or run this for `main`.

```sh
gh workflow run ci.yml --ref main -f suite=flight
```

Compare the run's **head SHA** with the recorded commit before interpreting the result.
If the branch moved, keep the evidence with the revision that actually ran.

| Job | Checks |
| --- | --- |
| Linux, Python 3.14 | Frozen development environment, separate core and kit tests, Ruff lint and formatting. This job also runs alone for `focus`. |
| Six optomechanical designs, Linux 3.14 | [Rebuild real assemblies and negative controls](../benchmarks/optomech/README.md), compare STEP and optical evidence, and test optional NumPy inputs. This job runs only for `flight`. |
| Ten machine designs, Linux 3.14 | [Rebuild seven originals and three follow-ups](../benchmarks/machines/README.md), verify BOM, STEP, required contacts and operating faults. This job runs only for `flight`. |
| Linux 3.11, Windows 3.14, macOS 3.13 | Each runs both test suites, replays original fixtures, builds two wheels and tests both installed CLIs in a fresh environment. |

The sample covers both ends of the supported Python range. A passing run says nothing
about untested combinations. For a local wheel check, from a checkout with uv installed run

```sh
uv run --no-project --python 3.14 python .github/scripts/smoke_wheel.py
```

The [script](../.github/scripts/smoke_wheel.py) builds into a temporary directory, installs
the wheel with its declared runtime dependencies and runs the installed `os-mech` outside
the checkout. It checks JSON output, two clearance decisions, a mounting interface edit,
both insertion paths and STEP exports. It also checks a clipped shell, a wall
rule, cold and incremental batch results, and a posed observation round trip.
It reads an installed guide, builds a discovered feature recipe, checks a workflow
and imports the plate from STEP to measure its volume and recheck its clearance.
Only then does it install the matching kit. It reads the skill, guides and all
operation examples, checks one fastener, a two-bolt fixture and an obstructed
machining operation using only the installed kit inputs.
It needs package access or a warm uv cache and leaves no release artifacts.

The Linux 3.11 flight also rebuilds the [seven archived submissions](../benchmarks/agent_exam/README.md).
For local replay use a fresh output path and check both the nominal bodies and
the associated defective controls. The geometry grader uses a separate OCCT
implementation of the checks and shares the underlying kernel. Replaying archived
solutions measures reproducibility. A fresh blind trial must issue only the requested
brief and stock to each author.

```sh
uv run --no-sync python -I -B benchmarks/agent_exam/replay.py --out out/exam-flight
uv run --no-sync python -I -B examples/double_gauss/baffle.py --out out/baffle-flight
```

The [traced baffle](../examples/double_gauss/README.md) should clear 33 rays at
7 mm radius and clip six at 6 mm. The smallest radius on the 0.01 mm grid for a
0.25 mm radial margin should be 6.85 mm. Inspect the STEP replay separately.

## Replay the machine flight locally

```sh
uv sync --frozen --python 3.14
uv run --no-sync python -I -B benchmarks/machines/flight.py --kit-source --out out/machines
```

Use a new output directory. To limit the run, add `--case carriage --case interlock`.
Read `report.json` and each case's evidence. A passing flight can include a
correctly detected design failure or an explicitly unresolved physical question.
The [case guide](../benchmarks/machines/README.md) identifies these controls.

## Replay the optomechanical flight locally

From a checkout with the frozen development environment, select a fresh output directory.

```sh
uv run --no-sync python -I -B benchmarks/optomech/flight.py --kit-source --out out/optomech
```

The default run works offline using frozen optical records. Add `--case zoom`
to isolate a particular case. Add `--optics` in an environment with the paired
optical packages to retrace from the original launch conditions and feed the
actual export packets to the assembly checker. The
[flight guide](../benchmarks/optomech/README.md) lists the inputs, independent
checks and limits. Review the JSON and STEP artifacts before interpreting a pass.

## Check the result independently

Have a reviewer derive the expected values from the [plate](../examples/plate.json) and
[shaft requirements](../examples/shaft.json) before reading the engine output. Keep the
shaft and its 0.5 mm minimum fixed. For these coaxial cylinders the radial gap equals
the bore radius minus the 10.5 mm shaft radius, clamped to zero. For overlap, use
the area of the interfering annulus times the 6 mm plate thickness.

| Bore radius | Gap | Interference | Expected status and exit |
| --- | --- | --- | --- |
| 11 mm | 0.5 mm | 0 mm³ | `pass`, 0 |
| 10.8 mm | 0.3 mm | 0 mm³ | `fail`, 1 |
| 10 mm | 0 mm | 61.5π mm³ | `fail`, 1 |

Run the [sleeve](../examples/sleeve.json) against the same shaft. Its narrowest
radius is 11 mm, so expect a 0.5 mm gap. Verify the stepped profile separately
by summing three annular volumes. If upgrading the kernel or format, replay a
known earlier design, with its original requirements, on both revisions. Compare
solids, measurements, names and check outcomes. Keep old evidence intact.

If exchange matters, export the nominal design to a new filename with `--step plate.step`.
Reopen it in another STEP reader. Check one solid and compare its volume in mm³ against
`6 × (64 × 40 − π × (11² + 4 × 1.7²))`. A file header alone cannot establish geometry.
For a change in another operation, add a small independent case for that operation.

Record the SHA, run URL, platform outcomes, independent measurements, tolerances and any
remaining uncertainty. Include the smallest reproducer for a discrepancy and assign
follow-up to the affected owner. Preserve failed and inconclusive results with the run.
If a fix changes the SHA, identify the new revision when reporting the recheck.

## Replay and challenge prior assumptions

Run `uv run --no-sync python benchmarks/replay.py` to compare the frozen original
inputs to analytical values and their original content IDs. Keep new baselines
separate. The [eccentric bracket](../examples/bracket.json) exercises a different
failure mode. Changing its bolt radius from 2 to 3 mm while increasing thickness
from 6 to 8 mm must retain all three mounting datums. The removed material in the
original 6 mm layer is 30π mm³. Translating the bracket and its own selectors
cannot move the [independent mount](../examples/mount.json). A groove that splits
the seat should withhold the selection, even if one piece is much larger.

## Verify motion coverage

Use [the barrel](../examples/barrel.json) and [its insertion paths](../examples/insertion.json).
At half travel from the lip, the intersection spans radii 8 through 9 and height
2 mm. Expect 34π mm³ of overlap even though both endpoints are clear. The reverse-side
approach must return bounds for every interval. A quarter-step grid on the long
[slider stroke](../examples/stroke.json) misses a collision between samples. Check
that this path stays unknown until a refined sample exposes it. On the gripper,
reopen the exported STEP and check that two named jaws share one product definition
at distinct world locations. Use the original assembly input to repeat the motion.

## Recover a design and cross-check a batch

Use the [housing example](rules.md) to trigger a failed 4 mm shell, retry at
3 mm and measure interference at the old lid. Confirm the volume of the circular
segment independently. Move a probe into empty space and check it cannot satisfy
the specified interval count.

The [candidate batch](batch.md) includes a failed cut. Compare the following
part with an independent cold build. For a performance change, run the
[incremental benchmark](incremental-benchmark.md) separately and record
its platform, sample counts and observed percentiles. Speeds are advisory.

Run the [detached client](mesh-client.md) with no site packages. The bore hit
should reproject onto the 11 mm cylinder. A different parameter set must reject
the original packet. The [segment adapter](beam-adapter.md) checks a separate
case where the radial difference exceeds 0.5 mm but the closest Euclidean
distance falls short.
