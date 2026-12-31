---
name: os-mech-kit
description: Build hardware and hole features, check nominal fits and tool access, estimate material effects, and bind drawing annotations in headless OS Mech.
---

# Use OS Mech Kit

One `os-mech` installation provides both `os-mech kit` and its alias `os-mech-kit`.
In Python, use `from os_mech import kit`.

1. Run `os-mech kit capabilities` and `os-mech kit catalog`. Fetch a runnable request
   with `os-mech kit example OPERATION`. Try `os-mech kit guide usage` for frames
   and limits or `os-mech kit guide sources` for provenance. Save the kit version,
   catalog ID, operation inputs, independent requirements and source URLs with the result.
2. Work in mm. For a hole the frame origin is the entry point, +Z points outward and
   positive depth runs down −Z. Place a screw at its under-head plane. Keep complete
   `os-mech/design/1` or `os-mech/assembly/1` documents for later edits.
3. Send a single request to `os-mech kit run -` via UTF-8 stdin. For example, compare
   lens and camera registers with the following request.

```json
{"schema":"os-mech-kit/request/1","units":"mm","op":"thread_pair",
 "args":{"left":"C","right":"CS","spacer_mm":5}}
```

4. For new hardware supply measured dimensions and an attributable `source`. Distinguish
   installation envelopes, tapping pilots and illustrative helical grooves. Use a genuine
   homogeneous solid for `mass`. Check the temperature interval before using expansion.
5. To compare candidates retain the same limits, frame and obstructions. Run
   `fastener_joint` for a through-bolt and `machining_access` for a straight plunge.
   For a shared plate, send `fastener_group` one blank `stock`, all `joints` and common
   `obstacles`. Supply an `id`, `thickness_mm` and entry frame per row. Inspect
   `operations.fastener_group.joint_fields` for other options. Read the group status,
   cutter pairs and final `audit.checks` even if each local check passes. Check the
   seats on the finished plate and each tool against its neighbors. Record untested
   nut sockets and the assumption that all hardware is already installed.
   For an installed screw in a blind or through tapped envelope, read
   `os-mech kit guide tapped`. Run `os-mech kit example tapped_joint --out stack.json`
   and `os-mech kit run stack.json`. Name the screw, each clamped layer in order and
   the receiver. Supply one bearing radius per interface and explicit thread limits.
   Compare `engagement.effective_mm` with the minimum and inspect
   `bottom.clearance_mm` or through projection. Keep `stack_status`, `driver.status`
   and `reference.status` separate. A drilling pilot alone cannot verify the joint.
   For actual hex insertion, use `os-mech kit guide drivers`. Supply `socket_depth_mm`
   to `hardware` for a cap screw. Use `hex_driver` for the tool and `driver_access`
   for the posed assembly. Keep the target installed. Set `maximum_af_gap_mm`
   and `minimum_engagement_mm` explicitly. Check `match`, `profile`, `engagement`,
   `endpoint` and all `access.pairs`. Report torque and preload as unchecked.
   For repeated cuts keep each `operation_id` with its result. Check the whole passage
   or protected floor in `footprint` and inspect holder access. For a milled pocket
   inspect both `section_entry` and `floor_entry` at the requested probe position.
6. Use the core command `os-mech describe OPERATION` for assembly verification.
   `check_contacts` requests support on particular bearing lands.
   `analyze_intervals` measures gaps and uninterrupted spans in a stack.
   Use `check_service` for a staged move with inventory changes. For a long straight
   insertion, set `proof` to `straight` on the step. Use `run_stations` for a
   prescribed belt, ribbon or spring at each drive. Use `operating_envelope` to
   measure operation under combined deviations. Inspect unresolved intervals and
   coverage before reporting clearance, play or successful release.
7. Store complete records from `os_mech.catalog(part)` for `annotate`. Preserve the
   drawing revision and nominal limits across edits. Inspect all candidates after an
   ambiguous or split binding.
8. Exit 0 includes data-only calls. Exit 1 means a criterion failed, 2 means invalid
   input, and 3 means unresolved evidence. Report untested conditions alongside results.
   Keep the candidate design separate from acceptance evidence. Only run trusted local
   inputs with the native kernel.
