# Repeating an assembly or project study

A `DesignSession` shares the bounded [feature cache](cache.md) across all part
definitions of a design, assembly or parametric project. Every invocation recomputes
world transforms, pair candidates, material measurements and all requested checks.
Geometry is reused only under the same resolved feature, named input hashes, kernel
precision settings and versions. The default capacity is 1,024 features. Zero means
build from scratch. Cache capacity counts entries, not process memory.

```python
from pathlib import Path
from os_mech import DesignSession, evaluate, evaluate_series, loads

barrel = loads(Path("examples/barrel.json").read_text(encoding="utf8"))
rules = {"schema":"os-mech/audit/1","units":"mm","minimum_mm":0.25}
session = DesignSession(32)
ok, first = session.evaluate(barrel, rules)
bad, second = session.evaluate(barrel, rules, positions={"ring":17})
assert ok["status"] == "pass" and bad["status"] == "fail"
assert second["reused"] == 2 and second["built"] == 0
assert first["published"] and not second["published"]
assert bad == evaluate(barrel, rules, positions={"ring":17})

rows = [{"id":"installed"}, {"id":"blocked", "positions":{"ring":17}}]
run = evaluate_series(barrel, rows, rules)
assert run["counts"] == {"pass":1,"fail":1}
```

`evaluate` returns a fresh report and per-definition reuse evidence. It stages
the complete candidate, including eviction order. A failure, unknown measurement,
unresolved datum or exception withholds the entire transaction. A model with no
checks may populate the cache if its published datums resolve. This does not imply
acceptance. Use `clear()` to release retained geometry. A lock serializes callers
of a session. Separate processes do not share the cache.

`evaluate_series(document, candidates, requirements, max_features=...)` uses one
session for a list of unique `id` records, each with optional `overrides` and/or
`positions`. Every row starts from the same source and policy. The task API accepts
the same arguments. For per-row crash containment on single-part studies use
[isolated batches](batch.md). In an isolated task the worker boundary encloses
the whole series.

## Reproducible scaling checks

```text
python benchmarks/assemblies.py --size 5000 --nested 24 --repeats 3
```

The script compares each report to a full rebuild and raises on a discrepancy.
In a local Windows x64 run with CPython 3.14.8 and the locked OCCT binding:

| Fixture | Candidate pairs per pose or trajectory | Exact work on each trajectory |
| --- | ---: | --- |
| 5,000 separated blocks, short stroke | 12,497,500 | All culled |
| Same lattice, deliberately colliding stroke | 12,497,500 | 3 moving pairs |
| 24 barrels with nested retainers | 1,128 | 23 stationary pairs, 1 moving pair |

The two lattice checks took about 1.1 to 1.4 s each including scene construction,
the static check and the trajectory. Caching a single primitive produced no
consistent speedup. The nested checks took about 0.7 to 1.1 s. For a separate
twelve-plate family with one bore edited between runs, 126 of 132 feature
evaluations were reused. The medians were 0.461 s cold and 0.127 s with the
session over three edits. Comparisons include an independent static audit
with exploratory wall probing disabled for this last fixture. These are
workload-dependent observations. A dense scene can still require quadratic
pair work, and many concurrent motion coordinates can weaken interval bounds.
Exhausting the pair budget leaves the result unresolved.
