# Candidate batches

Vary a part's declared parameters against a single set of independently
held requirements. Each candidate starts from the original design. Input
order is preserved, including errors, and the engine does not choose a winner.

## Run and cross-check a search

```sh
os-mech batch examples/plate.json examples/bores.json --requirements examples/shaft.json --out results.json
os-mech batch examples/plate.json examples/bores.json --requirements examples/shaft.json --cold --out cold.json
```

Both commands intentionally exit 1. Use new output paths. The six rows in
[the candidate file](../examples/bores.json) include three passing designs,
two known failures and a cut that removes the entire plate.

| Candidate | Radius (mm) | Observation | Reused / built in the default run |
| --- | ---: | --- | ---: |
| `reference` | 11 | 0.5 mm gap, pass | 0 / 11 |
| `tight` | 10.8 | 0.3 mm gap, fail | 5 / 6 |
| `interference` | 10 | 61.5π mm³ overlap, fail | 5 / 6 |
| `empty` | 100 | Feature `bored` leaves no solid, unknown | no completed build |
| `recovered` | 11 | Same report as `reference`, pass | 11 / 0 |
| `wider` | 11.5 | 1 mm gap, pass | 5 / 6 |

The initial cut feeds all four mounting-hole cuts. Only the blank and four
drill tools can be reused when the centre radius changes. Move the variable
feature later to reduce dependencies where the design allows it. The
[49-hole benchmark](incremental-benchmark.md) demonstrates that ordering.

## Python API

```python
from pathlib import Path
from os_mech import evaluate_batch, loads

def read(name):
    return loads(Path(f"examples/{name}.json").read_text(encoding="utf-8"))

plate, bores, shaft = read("plate"), read("bores"), read("shaft")
warm = evaluate_batch(plate, bores, requirements=shaft)
cold = evaluate_batch(plate, bores, requirements=shaft, max_features=0)
for a, b in zip(warm["results"], cold["results"], strict=True):
    assert (a["id"], a["status"]) == (b["id"], b["status"])
    if "report" in a:
        assert a["report"] == b["report"]
    else:
        assert a["error"] == b["error"]
    if a["status"] == "pass":
        print(a["id"], a["report"]["checks"][0]["gap_mm"])
```

This equality check is for these inputs on one installation. For other CAD
cases, compare the relevant numerical tolerances and witness properties.
Several different closest point pairs can describe the same clearance.

## Request and result

Supply an `os-mech/design/1` source, a separate batch and optional
[part requirements](protocol.md) or [rule pack](rules.md). A batch has
schema `os-mech/batch/1`, units `mm` and a nonempty `candidates` array.

```json
{
  "schema": "os-mech/batch/1",
  "units": "mm",
  "candidates": [
    {"id": "reference", "overrides": {}},
    {"id": "tight", "overrides": {"bore": 10.8}}
  ]
}
```

Each row requires a unique printable `id` and an `overrides` object.
Unspecified parameters retain their **original** values. A row cannot
supply a new design or acceptance rule. Validate the source and the
allowed parameter list before handing them to a search policy. Use
[IsolatedWorker](isolation.md) or [FeatureCache](cache.md) directly for
a stream of complete design replacements.

Malformed shared data, duplicate candidate IDs and unsupported fields reject
the batch before any native work. Invalid parameter values are local to a row.
The full response, `os-mech/batch-report/1`, records the base design ID,
fixed requirements ID, versions, execution settings, counts and ordered
`results`. Every result includes `id` and `status`. A completed evaluation
adds `report` and `cache`. A row without a usable report has `error` with
the available code, feature or path. Preserve raw inputs along with the results.

With `--out NEW_FILE` the CLI writes the full report exclusively to that path
and prints `os-mech/batch-summary/1`. Its completed rows contain the design ID
and lists of failed and unknown check IDs. Rows with a top-level error keep
their diagnostic. Without `--out` the entire report goes to stdout.

| Highest priority status present | Exit | Interpretation |
| --- | ---: | --- |
| `error` | 2 | Invalid input in at least one candidate |
| `fail` | 1 | A confirmed violation exists |
| `unknown` | 3 | A build, worker or measurement was inconclusive |
| `pass` | 0 | All candidates passed the requested checks |
| `not_run` | 0 | Every part built and no requirements were supplied |

The aggregate describes the whole batch. Filter **individual** passing rows
when searching. Neither `unknown` nor `not_run` establishes acceptance.

## Lifetime and budgets

By default one [worker](isolation.md) lives for this batch. Each call has a
30 s deadline and an 8,388,608 byte reply budget. Success can publish up to
256 feature entries to the worker's private [cache](cache.md). Failed or
unresolved work leaves the last committed cache intact. Transport faults
drop the worker and its cache. The next row starts cold. Completed reports
are retained in the parent.

| CLI | Python keyword | Effect |
| --- | --- | --- |
| `--max-features N` | `max_features=N` | Bound retained features, excluding temporary copies |
| `--cold` | `max_features=0` | Rebuild via the ordinary part API without feature caching |
| `--timeout-s T` | `timeout_s=T` | Per-candidate worker deadline |
| `--max-output-bytes N` | `max_output_bytes=N` | Per-candidate worker response limit |
| `--in-process` | `isolated=False` | Evaluate locally without process recovery or worker limits |

Each worker returns a single complete result or an error per candidate.
A killed process cannot supply unfinished checks. These controls do not
bound peak memory, input size or total parent report size. For very large
searches, divide work into groups or consume one worker reply at a time.
Run trusted local jobs only.
