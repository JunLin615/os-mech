# Rebuilding candidates with a feature cache

`FeatureCache` keeps single-part geometry in memory for repeated edits. From
the repository root, try the [motor bracket](../examples/bracket.json) against
the same [mount requirements](../examples/mount.json) on every call.

```python
from pathlib import Path

from os_mech import loads
from os_mech.cache import FeatureCache

design = loads(Path("examples/bracket.json").read_text(encoding="utf-8"))
mount = loads(Path("examples/mount.json").read_text(encoding="utf-8"))
cache = FeatureCache(max_features=32)
for change in ({}, {"bolt_radius": 2.5}, {"shift": 3}, {}):
    report, stats = cache.evaluate(design, overrides=change, requirements=mount)
    print(report["status"], stats["built"], stats["entries"])
cache.clear()
```

| Candidate | Status | Built feature IDs | Retained entries |
| --- | --- | --- | ---: |
| Original bracket | `pass` | All eight | 8 |
| Larger bolt radius | `pass` | `drill`, `plate`, `mounted` | 11 |
| Original radius, shifted by 3 mm | `fail` | `mounted` | 11 |
| Original bracket again | `pass` | None | 11 |

Each call takes a complete design and optional overrides and requirements.
It returns the regular [part report](protocol.md) and separate statistics.
`built` and `reused` list candidate feature IDs in design order. They describe
work during that call, including work on a rejected candidate. `entries`
counts retained feature results after the decision. The same feature ID can
have several cached revisions. Reference designs used by checks are outside
these counts.

## What a hit means

Every call resolves the whole design and visits every declared feature, even
when the selected result does not depend on it. A key covers the resolved
feature including its ID, operation, dimensions, profiles, landmarks and
placement. It also includes the keys of earlier operands by role (`source`,
`left`, `right`). A changed operand therefore invalidates its downstream
features while unrelated branches can still hit.

Keys include the design schema, units, package and binding versions, native
precision settings and datum matching thresholds. An unused parameter can
change the design ID while all geometry remains reusable. The engine measures
the current result and reruns datum queries and requirements on every call.
Save the report's design and requirements IDs with each decision.

## Publication and limits

Each candidate reads the last committed snapshot. New geometry and updates
to recency stay local until the report succeeds. As with
[revisions](revisions.md), every declared datum must resolve uniquely and
the report status must be `pass` or `not_run`. A `fail`, `unknown`, unresolved
datum or exception preserves all previous entries and their eviction order.
An exception propagates to the caller. Native operations receive independent
copies of operand topology and geometry. Reports also use a detached copy.

`max_features` is a nonnegative integer and defaults to 256. On successful
publication the least recently used entries are evicted first. The capacity
limits the number of retained results. A large candidate can still need
additional memory for active shapes and copies. `clear()` releases the
retained results. A capacity of zero calls the independent full build path
on every evaluation, useful for checking incremental results.

One cache serializes evaluations and clears within the owning process.
Use a separate cache in each worker. Copying geometry has a cost, especially
on the first build. The cache has no disk format or cross-process sharing.
