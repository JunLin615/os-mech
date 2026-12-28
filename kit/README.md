# OS Mech Kit

Give a headless agent mechanical design tools while keeping the CAD engine independent.
The `os-mech-kit` distribution imports `os_mech`. The engine can build the emitted designs
and assemblies without this extension. All examples run locally.

## Try a joint

Use the matching OS Mech checkout and CPython 3.11–3.14. In a development environment with
the engine and its dependencies already installed, run these commands from the repository root.

```sh
python -m pip install --no-deps ./kit
os-mech-kit capabilities
os-mech-kit catalog
os-mech-kit guide skill
os-mech-kit example fastener_group --out fixture.json
os-mech-kit run fixture.json
```

Every operation has an offline example in the installed wheel. Use a new output
name or omit `--out` to print the request. The same examples also live in the checkout.

```sh
os-mech-kit run kit/examples/joint.json
os-mech-kit run kit/examples/group.json
os-mech-kit run kit/examples/tapped_joint.json
os-mech-kit run kit/examples/driver_access.json
os-mech-kit run kit/examples/blocked.json
```

The [joint](examples/joint.json) seats an M6 cap screw, washer and nut in a 12 mm plate.
Expect 1.2 mm of protrusion and separate upper-driver and lower-socket checks. The
[two-bolt fixture](examples/group.json) checks both bolts and a shared guard with all
hardware installed. Its 20 mm spacing passes. At 13 mm the hardware clears but the
nut sockets hit the neighboring nuts. At 10 mm the washers alone overlap by about
14.405 mm³. See [the spacing experiment](docs/usage.md#multiple-bolts-on-one-plate)
to reproduce these checks. Inspect `audit.checks` for per-instance evidence.
The [tapped stack](docs/tapped.md) measures an existing screw, washer, cover and
blind receiver. The shank enters by 7.8 mm at full diameter and its tip clears
the floor by 1 mm. Run `os-mech-kit guide tapped` and
`os-mech-kit example tapped_joint --out stack.json`, then `os-mech-kit run stack.json`.
The [M3 driver](docs/drivers.md) enters a 1.5 mm deep socket with a 0.040 mm
gap at the screw. A shorter reach puts the holder into the guard. The
[blocked plunge](examples/blocked.json) deliberately exits 1. The milling cutter clears a
clamp but its holder hits the clamp midway through travel. The clamp clears both end poses.

For development without installing the kit, set `PYTHONPATH` to the absolute `kit/src`
directory in the engine environment. Use `python -m os_mech_kit` in place of the console
script. From the repository root run `python -I -B -m pytest -q kit/tests`, `ruff check kit`
and `ruff format --check kit`. Work from a trusted checkout with matching core features,
including `audit`, `catalog`, `resolve_reference`, `helix` and `thread`.

## Work directly with OS Mech

```python
from os_mech import build
from os_mech_kit import cut_hole, mass, thread_pair

assert thread_pair("C", "CS", spacer_mm=5)["status"] == "pass"
plate = {
    "schema": "os-mech/design/1",
    "units": "mm",
    "result": "blank",
    "features": [{"id": "blank", "op": "box", "origin": [-24, -17, -12], "size": [48, 34, 12]}],
}
result = cut_hole(plate, "seat", {"kind": "counterbore", "designation": "M6", "depth_mm": 12})
assert result["status"] == "pass"
part = build(result["design"])
print(result["removed_mm3"], mass(part, "6061")["mass_g"])
```

The seat removes about 805.881 mm³. The [four-hole plate](examples/plate.py) adds a plain
clearance hole, a blind tapping pilot with a conical tip and a countersink. It checks the
volume against 17,657.757129 mm³, estimates mass and binds drawing data to the solid.
The [camera example](examples/camera.py) checks nominal register and rear barrel clearance
separately. All process thresholds and dimensions chosen for these examples are fixtures.

## Find an operation

| Task | Calls |
| --- | --- |
| Compare metric, inch and optical interfaces | `thread`, `thread_pair`, `thread_solid` |
| Place example or custom screws, nuts, washers, bearings and springs | `hardware` |
| Cut a cap screw socket, build a hex driver and check installed access | [`hardware`, `hex_driver`, `driver_access`](docs/drivers.md) |
| Generate a hole tool or measure a cut | `hole_tool`, `cut_hole` |
| Seat a through-bolt or check a group with neighbors installed | `fastener_joint`, `fastener_group` |
| Verify installed layers, nominal engagement and blind or through clearance | [`tapped_joint`](docs/tapped.md) |
| Estimate material effects | `material`, `mass`, `expansion`, `thermal_gap` |
| Screen a process or test a plunge and fixture | `process_check`, `machining_access` |
| Rebind dimensions, datums, tolerances and manufacturing notes | `annotate` |

Read the [request and geometry guide](docs/usage.md), [process checks](docs/processes.md),
[data sources](docs/sources.md) and [agent skill](src/os_mech_kit/skills/os-mech-kit/SKILL.md).
Use `guide("skill")` or `os-mech-kit guide skill` for the installed agent skill.
Other topics include `usage`, `drivers`, `tapped`, `processes` and `sources`. Get an example with
`example("thermal_gap")` and send the returned object to `run`. The catalog carries
independent revisions for threads, hardware, materials and process rules.

Checks concern nominal geometry and the stated inputs. A passing result cannot establish
a thread fit class, a safe load, thermal stability under constraint or production readiness.
Review each result's `scope`, `unchecked`, `omitted` and sources as applicable.

[MIT license](LICENSE) · [Data notice](NOTICE.md)
