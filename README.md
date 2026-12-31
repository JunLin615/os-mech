# OS Mech

**Headless mechanical CAD for AI agents.** Start from dimensions or a STEP file.
Build parts, check assemblies in motion, find a small repair and replay the
decision against an independent set of requirements.

[中文技术方案](docs/plan.zh-CN.md) · [Agent protocol](docs/protocol.md) · [Contributing](CONTRIBUTING.md) · [Flight checks](docs/flight.md)

OS Mech runs locally with Python and Open CASCADE. It has no graphical session, browser,
model service, renderer or OS Optics dependency. Programs can generate their own feature
sequences using the Python API or send JSON to the CLI.

## Install

Use CPython 3.11–3.14 on a platform with a matching
[Open CASCADE wheel](https://pypi.org/project/cadquery-ocp-novtk/8.0.1.2.0/#files).

One install includes the CAD engine, [hardware and manufacturing kit](kit/README.md),
catalog, agent skill and offline guides. Run in a fresh directory.

~~~sh
python -m pip install os-mech
os-mech capabilities
os-mech kit guide skill
os-mech kit example fastener_group --out fixture.json
os-mech kit run fixture.json
~~~

Use `os-mech==0.1.0` to pin this release. The `os-mech-kit` command is also
included as an alias for `os-mech kit`. In Python, use `from os_mech import kit`
or the existing `import os_mech_kit`. The kit loads on demand.

## Give an agent a starting point

Read `os-mech capabilities` for operations, examples and offline guides.
Its `kit` field points to ready-to-run commands for hardware and machining.
See [Windows x64 portable builds](docs/portable.md) for a self-contained runtime.

| Question | First call or example |
| --- | --- |
| Which inputs does a feature need? | `os-mech describe cylinder` gives a buildable document. `os-mech guide tasks` explains [JSON workflows](docs/tasks.md). |
| What does a supplied part contain? | [Import STEP or BREP](docs/exchange.md), recognize mating features, capture a [reference](docs/references.md) and recheck it after editing. |
| What drives this hole or placement? | [Projects](docs/project.md) share [expressions](docs/parameters.md), [solved profiles](docs/sketch.md) and named frames across parts. Use `explain` to inspect dependencies. |
| Can I build a nonstandard component? | Use [multi-body outputs and patterns](docs/solids.md), [rational surfaces, threads, draft, offsets and bent sheet](docs/advanced.md). |
| Which checks did I miss? | An [audit](docs/audit.md) reports coverage, static pairs, sampling, residual risk and counterexamples. Specify keep-outs, tools and allowed approaches. |
| How does the assembly move? | Solve [closed linkages](docs/linkage.md) and check [continuous interval bounds](docs/motion.md) on prescribed joint paths. |
| Will this cover seat, and can I remove it? | [Move a rigid group](docs/group-motion.md) in either direction. Name the fixed and removed bodies, and supply support stations for intended endpoint contact. |
| Is the bearing pad actually seated? | [Require contact](docs/contacts.md) on specified interior samples. Read the [geometric evidence](docs/contact-proof.md) for apparent tangency. |
| How much continuous material does the screw reach? | Measure [directed intervals](docs/intervals.md) or check the actual [tapped stack](kit/docs/tapped.md). |
| Which fastener blocks servicing? | Replay a [service plan](docs/service.md). Evaluate long translations and local support with [straight motion](docs/guided-motion.md). |
| Does the mechanism work with the changed spring or worst fit? | Bind geometry and active checks per [station](docs/stations.md). Cross operating coordinates with [tolerances](docs/operating-envelope.md). |
| What obstructs a ray? | [Trace finite centerlines through a pose](docs/probes.md) and inspect the instance ID, segment index, entry and exit. Run `os-mech example check_paths` to start. |
| Does a beam envelope fit through a slit? | [Check temporary solid gauges](docs/gauges.md) against selected products or the entire assembly. |
| Can I trust this center thickness? | [Cross-check the local axis](docs/axial-profile.md) against independent sphere and plane fits and held-out chords. |
| Can a driver reach this installed screw? | Use [internal hex and driver access](kit/docs/drivers.md) to check the socket, engagement and straight approach with the holder in place. |
| Which candidate survives variation? | [Tolerance stacks and rebuilt cases](docs/tolerances.md) cover explicit deviations and thermal expansion. [Diagnosis and repair](docs/repair.md) rank feasible changes against fixed criteria. |
| Can two agents edit independently? | [Workspaces](docs/workspace.md) replay proposals, compare material and motion, then recheck a merged candidate or roll back. |
| Can I reuse earlier work? | [Design sessions](docs/session.md) cache unchanged geometry. [Seven design challenges](benchmarks/agent_exam/README.md) check designs and deliberately defective controls. |

With the core already installed, the following commands work in an empty directory.
They find the least material removal among six trials while keeping a shaft fixed.
The winning bore radius is 11 mm, up from 10.7 mm. The measured gap increases
from 0.2 to 0.5 mm.

```sh
os-mech example repair --out trial.json
os-mech task trial.json
```

The [six optomechanical flights](benchmarks/optomech/README.md) reproduce actual
assemblies, including a zoom that passes the coarse ray set even with undersized
cells. The [ten machine flights](benchmarks/machines/README.md) include a
shallow tooth penetration, a failed interlock assumption and a service path
blocked by a single screw. Both suites run on demand.
Python callers can supply [NumPy numeric scalars](docs/numbers.md)
without adding a runtime dependency.

## Try a design change

From this checkout, install [uv](https://docs.astral.sh/uv/) and use a CPython version
with a [matching native wheel](https://pypi.org/project/cadquery-ocp-novtk/8.0.1.2.0/#files).
The commands below use Python 3.14.

```sh
uv sync --frozen --python 3.14
uv run --no-sync os-mech capabilities
uv run --no-sync os-mech describe cylinder
uv run --no-sync os-mech task examples/agent-workflow.json
uv run --no-sync os-mech run examples/plate.json --requirements examples/shaft.json --step plate.step
```

The [workflow](examples/agent-workflow.json) revises a sleeve while protecting a
mandrel. It checks the accepted revision and measures a 1.5 mm wall and 0.2 mm gap.
The [plate](examples/plate.json) has four mounting holes and a central bore. The
[shaft](examples/shaft.json) has a radius of 10.5 mm and needs another 0.5 mm of radial
clearance. The example checks this one requirement. The CLI writes one JSON object to
stdout. Choose a new STEP filename for each export.

Vary the **radius** of the bore, leaving the shaft and the acceptance threshold unchanged.

```sh
uv run --no-sync os-mech run examples/plate.json --requirements examples/shaft.json --set bore=10.8
```

| Bore radius | Gap | Interference | Decision | Exit |
| ---: | ---: | ---: | --- | ---: |
| 10 mm | 0 mm | 193.208 mm³ | `fail` · interference | 1 |
| 10.8 mm | 0.3 mm | 0 mm³ | `fail` · insufficient gap | 1 |
| 11 mm (default) | 0.5 mm | 0 mm³ | `pass` | 0 |

The reduced-bore command intentionally exits with status 1. Checking interference alone would
miss the shortfall. Try a [stepped sleeve](examples/sleeve.json) built by revolving a
profile around the same axis.

```sh
uv run --no-sync os-mech run examples/sleeve.json --requirements examples/shaft.json
```

## Run a search in Python

```python
from pathlib import Path

from os_mech import build, loads

design = loads(Path("examples/plate.json").read_text(encoding="utf-8"))
requirements = loads(Path("examples/shaft.json").read_text(encoding="utf-8"))

for radius in (10, 10.8, 11):
    part = build(design, overrides={"bore": radius})
    report = part.report(requirements)
    check = report["checks"][0]
    print(radius, report["status"], check.get("reason", check.get("error")))
```

Each report identifies the resolved design and requirements separately. Keep the original
requirements under the evaluator's control. A passing gap check alone cannot establish
that a mounting interface stayed in place or a part is ready to manufacture.

## Preserve a mounting interface

The [eccentric bracket](examples/bracket.json) must keep its bearing seat, pilot bore
and locating pin when the other bolt hole grows. Inspect the real faces and compare two
revisions with the same [mounting requirements](examples/mount.json).

```sh
uv run --no-sync os-mech inspect examples/bracket.json
uv run --no-sync os-mech diff examples/bracket.json --set bolt_radius=3 --set thickness=8 --requirements examples/mount.json
```

The changed design passes. Replace the two overrides with `--set shift=50` to reproduce
a failed interface check. A split face returns all matching candidates for inspection.
See [work planes](docs/frames.md), [named interfaces](docs/interfaces.md) and
[recoverable edits](docs/revisions.md).

## Can the part get there?

The [retaining ring](examples/barrel.json) fits inside the barrel. The lip blocks
insertion from above. Run the two [insertion paths](examples/insertion.json) together
to locate the obstruction and check the alternative. The combined command exits 1
because one path fails. The exported STEP contains the specified static pose.

```sh
uv run --no-sync os-mech assembly examples/barrel.json --requirements examples/insertion.json --step out-barrel.step
```

| Example | What to inspect |
| --- | --- |
| [Slider](examples/slider.json) and [stroke](examples/stroke.json) | Five clear samples leave an unresolved interval. Refinement finds a collision at 37.5% travel. |
| [Gripper](examples/gripper.json) and [grasp](examples/grasp.json) | Two independently driven occurrences of one jaw design. Only the right jaw hits the stop. |
| [Barrel](examples/barrel.json) and [insertion](examples/insertion.json) | A 1 mm installed gap, a blocked approach at the lip and a clear approach from the other end. |

Read about [kinematics](docs/kinematics.md), [path coverage](docs/motion.md)
and [assembly STEP](docs/assembly-step.md). Named checks let a caller inspect
particular pairs. Use an [audit](docs/audit.md) to include the other occurrences
and inspect unresolved intervals explicitly.

## Does the lid still fit after thickening the wall?

The clipped [housing](examples/housing.json) has a 2 mm floor and walls.
The [prototype](examples/rules/prototype.json) rule pack accepts this thickness.
The [production example](examples/rules/production.json) requires 2.5 mm at
the same locations. Both packs are illustrative. Neither can find a thin
spot between probes.

```sh
uv run --no-sync os-mech section examples/housing.json --z 8
uv run --no-sync os-mech probe examples/housing.json --start -5 12 8 --end 45 12 8
uv run --no-sync os-mech run examples/housing.json --set wall=3 --requirements examples/rules/production.json
uv run --no-sync python examples/enclosure.py
```

At 3 mm, both wall probes pass but the [lid](examples/lid.json) now interferes.
The script recovers from a failed 4 mm shell, tests the fit and reduces the
register radius to restore the insertion path. See [rules and recovery](docs/rules.md),
[sections](docs/sections.md), [shells and edge finishing](docs/finishing.md)
and [curved profiles, lofts and sweeps](docs/profiles.md).

## Evaluate a batch

One [batch](examples/bores.json) varies the bore of the plate above. The CLI
starts a separate worker, reuses unchanged geometry and measures each candidate
against the same shaft. The example contains deliberate failures and exits 1.

```sh
uv run --no-sync os-mech batch examples/plate.json examples/bores.json --requirements examples/shaft.json --out results.json
```

The summary lists three passing rows, two failures and one invalid solid with
an unknown outcome. The full evidence is in `results.json`. Use `--cold` with
a fresh output path for an independent rebuild. See [batch inputs](docs/batch.md),
[cache semantics](docs/cache.md), [worker recovery](docs/isolation.md) and
the [49-hole plate benchmark](docs/incremental-benchmark.md).

## Work with other programs

| Need | Entry point |
| --- | --- |
| Give an external client geometry without a CAD dependency | Export a [world-space mesh](docs/observation.md) with per-triangle face mapping and the pose ID. |
| Recheck a selected point on the solid | Use the [standalone client](docs/mesh-client.md) with `python -I -S`, then send its triangle and weights to `os-mech pick`. |
| Reserve a volume inside a stepped barrel | The [straight-segment adapter](docs/beam-adapter.md) consumes synthetic input, checks an envelope and exports the posed barrel. |
| Check a rear baffle against traced rays | [Double-Gauss example](examples/double_gauss/README.md) replays 33 finite ray segments with a passing bore and a narrower control. |

The clients live in `examples/`. Core calculations can run without either client.

## Scope

A successful build without requirements reports `not_run` for verification.
`pass` applies only to the checks performed. Read `coverage`, sampled evidence
and unresolved cases before accepting a revision. Local constraint solving can miss
other branches. Repeated wall probes cannot prove a global minimum, and sampled
variation cannot certify production yield. A geometric match alone cannot establish
feature ancestry. Recheck the interface and its function.

Run trusted local inputs. An isolated worker recovers from process failures and runs
with the caller's permissions. See the [design and validation scope](docs/plan.zh-CN.md).

## License

[MIT](LICENSE) for OS Mech. Native dependencies retain their own licenses.
