# Independent edits, merge and rollback

Hand every agent a detached copy of a verified snapshot. Keep the original in the
acceptance process. The workspace consists of data only and has no global current document,
server or checkout. Revision identifiers detect changed content. They provide neither a
signature nor an authorization mechanism. Keep the base under your own control and review
untrusted inputs in a suitably isolated process.

```python
from pathlib import Path
from os_mech import loads, workspace, propose, merge_designs, rollback

def example(name):
    return loads(Path(f"examples/{name}.json").read_text(encoding="utf8"))

policy = {"schema":"os-mech/audit/1", "units":"mm", "requirements":example("mount")}
base = workspace(example("bracket"), policy,
                 locks=[["features", {"id":"drill"}, "origin"]])
def try_value(key, value):
    choice = propose(base, edits=[{"op":"replace","path":["parameters",key],"value":value}])
    assert choice["accepted"]
    return choice["snapshot"]

a = try_value("bolt_radius", 2.2)
b = try_value("thickness", 7)
decision = merge_designs(base, [a,b])
assert decision["candidate_report"]["status"] == "pass"
assert decision["conflicts"][0]["kind"] == "coupled_geometry"
assert decision["snapshot"] == base
restored = rollback(a, base)
assert restored["accepted"] and restored["snapshot"]["source"] == base["source"]
```

Making the plate thicker adds an extra millimetre around the drill. Enlarging the
through hole removes stock from that same added layer. This affects about 2.64 mm³ of
material that neither agent evaluated alone. The extra interaction needs an explicit
combined proposal, even when all three fixed mounting datums still pass.

## Transactions

1. `workspace(document, policy, positions=..., locks=...)` opens a passing design,
   assembly or project. `policy` is a separate [audit](audit.md). Omitting it requests
   only the default checks. Name important interfaces, forbidden space, stock, required
   motions and mating stations explicitly. `locks` freeze selected source values.
   The contract also preserves part definitions, published datum names and existing
   occurrence bindings (part, parent and joint type).
2. `propose(base, document)` replaces a source, or `propose(base, edits=...)` applies an
   ordered, atomic list. `path` is a nonempty array of object keys, zero-based indices
   or unique `{"id":"..."}` selectors. Use `test` for a precondition, `replace` for
   an existing field, `add` for a new object member, `append` to extend an array or
   `remove` to delete an existing value. Every operation except `remove` needs `value`.
3. `merge_designs(base, branches)` takes at least two distinct descendant snapshots.
   Keep only the latest accepted tip per branch. Use the most recent common base.
   A pair sharing a newer revision must be reconciled there first so that an
   explicit reversal cannot disappear against a stale ancestor. Each source is rebuilt against the
   caller's contract. Divergent changes to a scalar, anonymous vector, competing
   definitions or delete-and-edit are conflicts. Arrays of named entries are
   merged by ID and ordered by their combined precedence constraints. The result
   is rebuilt and audited from scratch, including undeclared collision pairs.
4. The merge checks changes to each shared solid by measuring removed and added stock
   against the base. Overlap, lost stock and non-additive deltas are reported with
   numeric tolerances. Incompatible world transforms, separate reshaping and placement
   of the same occurrence also require explicit review. This conservative test can
   detect a new instance shifted by a concurrent parent edit, or built from a new
   version of a shared part that its proposer never saw. It can
   decline intentional coupling. Propose that combined design explicitly after review.
5. Inspect `accepted` before advancing. A rejected, invalid or unresolved proposal
   returns the original `snapshot` alongside its diagnostics. `rollback(current, ancestor)`
   replays an ancestor under the same contract and records a new descendant. No
   previously supplied object is mutated. A malformed or failing trusted base raises
   `ModelError` or `KernelError`.

`change_impact(before, after, positions=...)` works separately. It lists affected
features and occurrence IDs, part-local volume deltas and bounds, and before/after
world frames of affected instances. A change in a joint or an ancestor can produce
`motion_changed` even at an identical pose. The motion identity covers the complete
chain of local frames, parent IDs, axes, pivots, limits and rest coordinates.
Combinations absent from the input proposals require review even at zero travel.
Physical checks cover the installed pose and
specified trajectories. Material accounting compares solid volumes in the part
definition's coordinates and uses the same native tolerance limitations as
[part revisions](revisions.md). Unspecified design intent remains outside the contract.
