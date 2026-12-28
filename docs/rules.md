# Independent rule packs

A process can impose different stock requirements on the same geometry.
Keep the rule files with the evaluator, outside the editable design. The
[prototype](../examples/rules/prototype.json) and
[production](../examples/rules/production.json) packs are illustrative.
A production decision also needs actual process capability, tolerances
and a review of the relevant regions.

## Try the clipped housing

```sh
os-mech run examples/housing.json --requirements examples/rules/prototype.json
os-mech run examples/housing.json --requirements examples/rules/production.json
os-mech run examples/housing.json --set wall=3 --requirements examples/rules/production.json
python examples/enclosure.py
```

| Nominal wall | Body volume (mm³) | Prototype | Production | Lid with R7.2 register |
| ---: | ---: | --- | --- | --- |
| 2 | 5509.6308 | pass | fail | 0.25 mm installed gap |
| 3 | 7780.8639 | pass | pass | 0.78865 mm³ interference |
| 4 | No valid body | unknown | unknown | no fit evaluation |

The middle command with the original 2 mm housing returns exit code 1.
Only the rule pack changes. Compare `design_id` and `requirements_id` in
both reports. Increasing `wall` to 3 changes the body ID while preserving
the production requirements ID.

The [housing](../examples/housing.json) has three R4 corners and an 8 × 8 mm
clip at the fourth corner. The [lid](../examples/lid.json) uses explicit
circular arcs so its `gauge` can vary without moving edge selectors. Its
underside is at Z = 16.25 mm. A cylindrical register extends 1.75 mm into
the cavity. At 3 mm wall thickness, the nearest inner wall is 7 mm from the
register axis. The R7.2 cylinder overlaps by a circular segment of height
0.2 mm. The [example](../examples/enclosure.py) reduces the radius to
6.5 mm and checks the full axial approach from 6 mm above the installed
position. The 0.2 mm minimum clearance is held fixed throughout.

At a wall of 4 mm the inward offset consumes the corner radius. The engine
returns `shell_thickness` at `cavity`. An edit can continue from the previous
accepted state.

```python
from pathlib import Path
from os_mech import loads, revision

design = loads(Path("examples/housing.json").read_text(encoding="utf-8"))
rules = loads(Path("examples/rules/prototype.json").read_text(encoding="utf-8"))
base = revision(design, rules)
bad = base.edit(overrides={"wall": 4})
assert bad.error["feature"] == "cavity" and bad.part is base.part
recovered = bad.edit(overrides={"wall": 3})
assert recovered.accepted and recovered.diff["affected_features"] == ["cavity"]
```

## Contract

Pass `os-mech/rules/1` to `part.report`, `revision`, `compare` or the CLI
`--requirements` argument. The fields are `schema`, `units` (`mm`), an `id`,
a `revision` string, a nonempty `assumptions` list of printable strings
and a nonempty `checks` list. Keep the same identity across revisions of a
process and bump the revision when its assumptions or thresholds change.
The report echoes this metadata under `rules`. The entire resolved pack,
including assumptions, contributes to `requirements_id`.

The supported checks are [clearance](protocol.md), [interface](interfaces.md)
and `wall`. They can also appear in ordinary `os-mech/requirements/1`
documents. Each has a unique `id`. All distances are finite literal mm
values supplied independently of the candidate.

```json
{
  "id": "side-walls", "kind": "wall",
  "start": [-5, 12, 8], "end": [45, 12, 8],
  "interval_count": 2, "minimum_mm": 1.8, "maximum_mm": 3.5
}
```

A wall check applies the [material probe](sections.md) to the final solid.
Use two distinct points outside material. Specify a positive integer number
of material intervals and a nonnegative minimum. The optional maximum must
be at least the minimum. Each observed interval must meet both limits.

- A missing or additional crossing interval fails with `material_count_mismatch`.
  An empty segment cannot pass.
- Excess or insufficient material fails with `wall_too_thick` or `wall_too_thin`.
  Comparison slack is the smaller of 10⁻⁹ mm and 10⁻¹¹ times the limit.
- Ambiguous or incomplete crossings return `unknown`. When the coordinate
  scale consumes the comparison margin, `probe_precision` reports a numerical
  allowance of 16 floating-point spacings at the largest endpoint coordinate
  magnitude or segment length. Use shorter, nearby probes.
- Read `measurement.intervals` for entry and exit locations and their lengths.
  Oblique segments measure a longer path through a slab than its normal thickness.

A passing probe covers only its specified line. A recess near Y = 19 mm can
leave the Y = 12 mm line completely unchanged. Add witnesses through the
recess, or use a separate inspection strategy for the entire region.
