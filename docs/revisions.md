# Comparing and revising a part

Use `compare` to inspect any two built parts in the same world coordinates. Pass one
set of requirements to evaluate both. Use `revision` when a failed experiment should
leave a working part available for the next edit.

```python
from pathlib import Path

from os_mech import build, compare, loads, revision

plate = loads(Path("examples/plate.json").read_text(encoding="utf-8"))
shaft = loads(Path("examples/shaft.json").read_text(encoding="utf-8"))
before = build(plate, overrides={"bore": 10})
after = build(plate)
change = compare(before, after, shaft)
assert change["checks"]["shaft"]["before"]["reason"] == "interference"
assert change["status"] == "pass"
print(change["volume_mm3"]["removed"])  # About 395.841 mm³
print(change["affected_features"])      # The bore tool and all five downstream cuts

base = revision(plate, shaft)
trial = base.edit(overrides={"bore": 10.8})
assert not trial.accepted and trial.part is base.part
assert trial.candidate_report["checks"][0]["reason"] == "insufficient_gap"
fixed = trial.edit(overrides={"bore": 12})
assert fixed.accepted and fixed.diff["before_id"] == base.report["design_id"]
```

## Reading a comparison

`compare(before, after, requirements=None)` returns a JSON-compatible `os-mech/diff/1`
object. The two design IDs refer to evaluated designs. Source expressions that produce
the same resolved values cannot be recovered from a comparison. Keep the original
program and inputs for later edits.

| Field | Meaning |
| --- | --- |
| `before_id`, `after_id`, `requirements_id`, `versions` | Content identities and the engine versions used for this comparison |
| `before_status`, `status` | Verification of the earlier and later parts, respectively. Both are `not_run` without requirements. |
| `result` | Output feature ID before and after |
| `parameters`, `frames` | Changed names mapped to `before` and `after` values |
| `features` | Lists of `added` and `removed` IDs. The `changed` map gives field changes for retained IDs, including operand references. `order` records a change in relative order of retained IDs. |
| `affected_features` | Changed features and their downstream dependants via `left`, `right` or `source` in either graph. Removed IDs appear last. An affected feature can still produce unchanged geometry. |
| `datums`, `checks` | Changed records keyed by datum name or check ID, including measurements, status and diagnostics. A missing side is `null`. |
| `volume_mm3` | `before`, `after`, signed `delta` (after minus before), and positive or zero `added` and `removed` totals |
| `material` | Lists of individual added and removed solids, each with `volume_mm3` and world-axis `bounds_mm` containing `min` and `max` XYZ triples |

Moving two mounting holes can leave the net volume unchanged while adding material in
two locations and removing it in two others. The kernel cuts the old solid from the new
one and vice versa. Either cut can yield an empty list or several solids. Each box locates
a region and can contain empty space. No automatic alignment is applied.

The kernel also computes the intersection. Each cut plus the intersection must account
for the corresponding input volume. The signed totals must agree with the volume change
within `1e-8` times the larger input volume. Failed operations, invalid pieces and
inconsistent volumes raise `KernelError`. This numerical consistency check cannot resolve
changes below kernel tolerances or certify manufacturing accuracy.

## Trying an edit

`revision(design, requirements=None, *, overrides=None)` takes a private copy of the
editable design and fixed requirements. Invalid requirements raise `ModelError`.
`rev.edit(design=None, *, overrides=None)` returns a new `Revision`. Supply a complete
replacement design or edit parameters on the last accepted source. Successful overrides
become defaults for later edits. Parameter references stay editable.

- `accepted` requires a valid build, a successful comparison when a baseline exists,
  unique resolution of every declared datum and a pass on all supplied checks.
  With no requirements, an accepted edit still has verification status `not_run`.
- `part` and `report` describe the last accepted candidate. Both are `None` until the
  first success. `design` returns an editable copy of the accepted source or the original
  input if no attempt has succeeded.
- `candidate_report` records this attempt if measurement reached a report. `diff`
  compares it to the previous accepted part when available, including failed checks.
  `error` records a rejection and is `None` on success. Returned dictionaries are copies.

A declared datum that disappears, splits into ambiguous candidates or cannot be measured
blocks acceptance. Deleting an optional declaration from the source is a distinct edit,
visible in `diff["datums"]`. To require an interface even if the candidate removes or
changes its selector, specify it in the independent [requirements](interfaces.md).
Keep each attempt you need for history. Revisions live in memory and perform full rebuilds.

## Replaying M0

From a checkout with the package installed, run the following command.

```sh
uv run --no-sync python benchmarks/replay.py
```

The [script](../benchmarks/replay.py) reads [frozen inputs](../benchmarks/m0) from
commit `45522d55c5b7e1c643cfc90a11126feb671f26fc`. It compares four design IDs,
one requirements ID, the named results, analytic volumes, shaft gaps, interference
volumes and decisions. Extra cylindrical probes check all four mounting holes on each
plate and two stepped bores in the sleeve. Measurement comparisons use relative
tolerance `1e-9` and absolute tolerance `1e-7` in mm or mm³.

The script writes one JSON object. Exit 0 means every outcome matched, including
the expected failures at bore radii 10 and 10.8 mm. Exit 1 reports drift or a failed
rebuild. Keep the output with the tested commit and platform when recording a replay.
