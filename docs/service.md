# Check a service procedure

`check_service(subject, plan, positions=...)` accepts a native assembly, a
project that compiles to one, or a built `Assembly`. The method
`Assembly.check_service` and the `check_service` task use the same plan.

```python
from os_mech import check_service, example

args = example("check_service")["args"]
result = check_service(**args)
assert result["status"] == "pass"
lift, replace = result["steps"]
assert lift["removed_after"] == ["clamp", "grip", "lid"]
assert replace["removed_after"] == ["clamp"]

# Leave the clamp installed and ask to follow the same path.
args["plan"]["removed"] = []
blocked = check_service(**args)
assert blocked["first_problem"]["obstruction"]["fixed"] == "clamp"
assert blocked["steps"][1]["status"] == "not_run"
```

## Inventory rules

The plan has `schema` equal to `os-mech/service/1`, `units` equal to `mm`
and a nonempty list of `steps`. Initially all members are installed except
those listed in `removed`. Optional `target_removed` names the complete
desired final set. Lists contain occurrence IDs, including individual copies
of identical hardware.

- Each step needs a unique `id`, `moving` members, a `direction` of `removal`
  or `assembly` and a world-space `approach`. Use [group motion](group-motion.md)
  for the path convention, endpoint `seats` and optional motion controls.
- List all members or set `descendants` to true to move an entire subtree.
  This expands **every** descendant. If one has been detached separately,
  enumerate the remaining members explicitly.
- Optional `requires` lists `present`, `removed` and `completed` conditions.
  The last list refers to earlier step IDs. For instance, demand
  `"requires":{"removed":["cap1","cap2"],"completed":["unplug"]}`.
  Removals require installed members. Assembly requires absent members.
  The checker derives every fixed obstacle from the current inventory.
- Only a passed move updates the inventory. A failed condition, an obstruction
  or an unresolved path stops execution. The rest of the steps stay `not_run`.
  An empty external pair set is unresolved. The plan has limits of 256 steps
  and 100,000 moving–fixed pairs across all attempted moves.

`first_problem` gives the stopped step and an obstruction bracket when witnessed.
The time of a detected hit can be later than the first violation. The nested
motion record retains endpoints, evidence and coverage. A final inventory
mismatch after all moves succeeds geometrically but fails the plan.

## Scope

The installed pose is frozen. A removal ends at its staged transform. Transfer
from staging to external storage, and back before assembly, is assumed.
Keep any part that can obstruct a later operation in the assembly at its actual
position. To check a repositioned cable, model the unplugged position in the
starting assembly and declare the unplugging assumption. The procedure checks
the listed paths against stationary installed obstacles. Separately check
internal fit, tool access, storage, detachment, flexibility and applied loads.
An initial absent list is an input assumption. Run an earlier removal step
instead if that path also needs evidence.
