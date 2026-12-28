# Internal hex drivers

Use `driver_access` to check whether a hex bit fits an installed cap screw and
whether the entire tool can reach it. The [M3 example](../examples/driver_access.json)
includes an independently modeled screw and an adjacent guard. All screw, tool
and acceptance dimensions in the example are illustrative.

```sh
os-mech-kit example driver_access --out access.json
os-mech-kit run access.json
```

The 2.42 mm bit enters 1.3 mm into a 2.50 mm socket. Expect a 0.040 mm gap
at the target, 0.20 mm of space above the floor and two fully covered paths
over the last 4 mm of travel. A 2.65 mm bit overlaps the screw by about
0.870 mm³. Shorten only the reach to 6.4 mm and the holder overlaps the
guard by 3.6 mm³ while the gap at the screw remains 0.040 mm.

```python
from os_mech import build, check_tool
from os_mech_kit import driver_access, example, hardware, hex_driver

args = example("driver_access")["args"]
cap = hardware(args["item"], socket_depth_mm=args["socket_depth_mm"])
tool = hex_driver(**args["driver"])
assert build(cap["design"]).volume_mm3 > 0
assert build(tool["design"]).volume_mm3 > 0

result = driver_access(**args)
assert result["status"] == "pass"
replay = check_tool(args["assembly"], result["request"], positions=result["positions"])
assert replay["status"] == result["access"]["status"]
args["driver"]["reach_mm"] = 6.4
blocked = driver_access(**args)
assert blocked["status"] == "fail"
hit = next(p for p in blocked["access"]["pairs"] if p["instance"] == "guard")
print(hit["witness"]["interference_mm3"])
```

## Build and place the solids

- `hardware(item)` keeps the solid head. On a [cap screw](usage.md#custom-hardware),
  `socket_depth_mm` cuts a blind, flat-bottomed regular hex with the item's
  `socket_af_mm` across flats. Supply a depth strictly between zero and
  `head_height_mm`. The screw origin is the under-head plane, the head faces +Z,
  and the first socket vertex lies on +X before rotation by `socket_phase_deg`
  about +Z. The cut precedes the optional placement `frame`.
- [`hex_driver`](../examples/hex_driver.json) puts its flat tip at the origin
  with the first vertex on +X. The hex section has width `bit_af_mm` across flats.
  The cylindrical holder starts at +`reach_mm` and has diameter `holder_mm` and
  length `holder_height_mm`. It must exceed both the bit's corner diameter and
  any extension diameter. Supply both `tip_length_mm` and `extension_mm` to insert
  a round extension of that diameter between the hex tip and the holder. Otherwise
  the hex extends to the holder. The standalone tool accepts a placement `frame`.
- Pass `driver_access` the tool dimensions in `driver`, without a frame.
  `assembly` is an OS Mech assembly document or a Python `Assembly`. Choose
  `target` by instance ID. The target part must use the screw coordinates above.
  Place it with the instance frame, including any parent transforms and
  optional joint `positions`. Keep all surrounding bodies installed for the check.
- `insertion_mm` measures from the head top toward −Z. The tool starts
  `travel_mm` above its final position. Travel must exceed insertion.
  `angle_deg` is the bit rotation relative to the socket. Both phases default to
  zero. For a misalignment trial, `offset_mm` translates the tip by [x, y] in
  screw coordinates. Any nonzero offset fails the coaxial requirement. The
  tool still follows that offset for the collision checks.

## Read the evidence

| Record | Question answered |
| --- | --- |
| `match` | Does the installed part match the specified screw? OS Mech checks both solid differences using `inside` and `keep_material`. It then probes all six walls at mid-depth and verifies their orientation, centroid, area and axial extent against six planar flats. The report includes the numerical comparison limit in `flats.precision_mm`. Unsupported wall geometry leaves the match unresolved even when both solid differences vanish. |
| `profile` | Is the bit coaxial, within the caller's width limit and able to enter at this phase? `maximum_af_gap_mm` limits socket width minus bit width. A centered bit whose opposite vertices fit between the socket flats can turn freely and fails even with a generous limit. |
| `engagement` | How far do the hex sections overlap axially? A short hex tip can fail `minimum_engagement_mm` even at full insertion. Reaching or crossing the floor fails. The probes locate the installed floor in part coordinates and the bit tip in world coordinates. A discrepancy above 10⁻⁸ mm from the specified planes gives `unknown`. |
| `endpoint` | What is the measured gap or overlap between the whole driver and the actual target at the end? Closest points use the target's local coordinates. |
| `access.pairs` | Does every installed body, **including the target**, clear the whole tool over the continuous straight approach? A pass requires a bound over every interval. Failures retain witnesses and unresolved intervals remain visible. |

If the bit spans the flats by at most 2 × 10⁻⁸ mm across corners, the two wall
measurements cannot establish that it will catch. The profile reports
`unknown` for that margin and fails when the corners fit inside the socket.

`minimum_mm` sets the required solid clearance throughout entry and at the endpoint.
It defaults to zero. Unresolved contact can still yield `unknown`. Route lower bounds
can be smaller than the measured endpoint gap. If the evidence is incomplete,
inspect `unresolved` and adjust `refine` (default 10, range 0–24). Setting it to zero
in the example leaves a clear endpoint and an unverified approach.

Keep the assembly, input criteria, `setup_id`, `pose_id` and tool request together.
Changing the assembly or pose requires a new check. The [normal exit codes](usage.md#protocol)
apply. A failed criterion takes precedence over an unknown. This model covers only
nominal straight insertion at fixed phase. Access before the start, angled tools,
turning, tolerances, thread fit, torque and preload require separate analysis.
