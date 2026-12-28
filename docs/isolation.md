# Evaluating candidates in a separate process

Use `IsolatedWorker` for a series of local part designs that should share a feature
cache while the calling program stays alive across native process failures.

```python
from pathlib import Path

from os_mech import loads
from os_mech.isolation import IsolatedWorker, WorkerError

plate = loads(Path("examples/plate.json").read_text(encoding="utf-8"))
shaft = loads(Path("examples/shaft.json").read_text(encoding="utf-8"))
with IsolatedWorker(timeout_s=30, max_features=256) as worker:
    for bore in (11, 10.8, 11):
        try:
            report, stats = worker.evaluate(
                plate, overrides={"bore": bore}, requirements=shaft
            )
        except WorkerError as exc:
            print(bore, "unknown", exc.code)
            continue
        print(bore, report["status"], stats["reused"])
```

The first candidate starts a fresh interpreter using the current installation.
Each call sends one JSON request and reads one numbered response. The worker returns
the same part report and statistics as [FeatureCache](cache.md). In this example, the
last candidate can reuse the geometry of the first despite the failed clearance check
in between. The requirements remain independent and are evaluated each time.

The parent checks sequence numbers, versions, resolved input IDs, the feature
partition, check IDs and verdicts. It reapplies the original limits to the
reported measurements, including point witnesses and material intervals.
Contradictory replies trigger `worker_protocol` and a fresh worker on the next
request. This checks internal consistency. It cannot authenticate a worker or
independently reconstruct its geometry. Use [cold rebuilds](batch.md) and
separate reference calculations for that purpose.

Supply in-memory design, override and requirements objects. The transport accepts
ordinary JSON data with finite numbers and string keys. Python tuples become arrays.
The worker does not open paths supplied as designs or execute embedded programs.

## Failures and recovery

A failed or inconclusive engineering check is a normal report. Invalid inputs raise
`ModelError` with a path. A failed geometry operation raises `KernelError` with the
responsible feature when available. These errors leave the worker available for the
next candidate.

A `WorkerError` means the caller has no usable verification result for that attempt.

| Code | Meaning |
| --- | --- |
| `worker_start` | The operating system could not launch the interpreter. |
| `worker_timeout` | The deadline elapsed before a complete response arrived. |
| `worker_crash` | The worker exited or the pipe broke before a response arrived. |
| `worker_output_limit` | The response exceeded the configured number of bytes. |
| `worker_protocol` | The response was truncated, malformed or inconsistent with the request. |
| `worker_closed` | The context has exited or the caller has closed the evaluator. |

After a transport failure the parent terminates and reaps the child, closes both
pipes and discards that cache. The next call starts fresh. The failed candidate is
never retried automatically. Calls on one evaluator run serially. Use the context
manager or call `close()` to finish a session. Closing is permanent and idempotent.

## Limits

- `timeout_s` defaults to 30 seconds. The deadline covers process startup, sending
  the request and waiting for the complete response. The watchdog can interrupt a
  blocked pipe in either direction. Operating system process creation itself may
  block before a child handle exists. Lock acquisition, caller-side JSON processing
  and process cleanup can add time to a call.
- `max_features` defaults to 256 entries in one worker. Set it to zero to rebuild
  every candidate from scratch.
- `max_output_bytes` defaults to 8,388,608 bytes per response, including the JSON
  envelope and excluding the final line feed. The parent limits its read before
  decoding. Child diagnostics on stderr are discarded.

Use trusted local documents. The worker runs with the caller's permissions.
Process separation provides crash recovery. These settings do not sandbox native
code or cap input size, total memory, CPU consumption or the size of a single solid.
