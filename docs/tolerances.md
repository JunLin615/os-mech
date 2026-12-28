# Manufacturing variation

Use `tolerance_report` for limits on dimensions, diametral fits and linear chains.
Use `robustness` when the acceptance test needs rebuilt geometry. Both accept
plain data, use millimetres and return a report with an `evidence_id`. Save the
input documents and overrides for replay. Read JSON files with `os_mech.loads`
to reject duplicate keys. Invalid study fields raise `ModelError`.

## A fit that passes while its assembly fails

Run this from the repository root with the package installed.

```python
from pathlib import Path
from os_mech import loads
from os_mech.tolerances import tolerance_report

spec = loads(Path("examples/tolerances.json").read_text(encoding="utf-8"))
result = tolerance_report(spec)
assert result["fits"][0]["status"] == "pass"
radial = result["stacks"][0]
print(radial["lower_mm"], radial["lower_case"], result["status"])
```

The [example](../examples/tolerances.json) assigns one common size error to
both diameters. At 20 °C it cancels exactly. The two materials expand at
different rates. At −20 °C the smallest diametral clearance is 0.0255636 mm.
With 0.005 mm of radial offset, the remaining gap is 0.0077818 mm. The required
0.008 mm is missed even though all 128 seeded samples pass. The analytic
sensitivity ranking puts temperature first, followed by offset. Reducing
`dimensions.offset.plus_mm` from 0.002 to 0.0015 raises the lower gap to
0.0082818 mm. The material data and acceptance limits here are illustrative.

### Input and analytic scope

A study has `schema: "os-mech/tolerances/1"`, `units: "mm"` and a nonempty
`dimensions` object keyed by name. Each dimension requires `nominal_mm` and
two nonnegative magnitudes, `minus_mm` and `plus_mm`. A zero on either side
gives a unilateral tolerance. Two zeroes specify a fixed reference size.

* Each varying dimension uses a source named after it by default. Set
  `source` to share a normalized setting `q` from 0 to 1 across dimensions.
  The size at reference temperature is `nominal - minus + (minus + plus) * q`.
  Use `reverse: true` on a dimension to replace `q` by `1 - q`. A common source
  asserts a physical dependency. Distinct parts normally need distinct sources.
  With asymmetric tolerances, the nominal settings of shared quantities may
  occur at different fractions. The nominal design remains a separate baseline.
* A dimension's optional `material` names a member of `materials`, each with
  a constant `alpha_ppm_per_k`. Supply `temperature` with `reference_c`,
  `minimum_c` and `maximum_c`. Use equal bounds for a fixed operating point.
  All assigned dimensions use the same operating temperature. Multiply the
  manufactured size by `1 + alpha_ppm_per_k * 1e-6 * (T - reference_c)`.
  Dimensions without material stay at reference size for that deviation.
  The model assumes free expansion of the named drives. It excludes thermal
  gradients, constraint forces, deformation and unlisted dimensions.
* Each entry of `fits` needs an `id`, a `hole` and a `shaft`. Supply positive
  **diameters**. Signed fit values equal hole minus shaft. Negative means
  interference. `radial_limits_mm` divides the two extrema by two. The
  `fit` classification is `clearance` for nonnegative limits, `interference`
  for nonpositive limits, `line_to_line` when both are zero, or `transition`
  when the sign changes.
* Each entry of `stacks` needs an `id` and nonempty `terms`. Each term
  multiplies a named `dimension` by a signed `coefficient`. The sum adds
  optional `offset_mm`, default zero. References to the same dimension and
  contributions from the same source combine before choosing extrema.
* Fit and stack IDs must be unique across both lists. Optional `minimum_mm`
  and `maximum_mm` are inclusive operating limits. Without a limit the row
  is descriptive (`ok`). A violation returns `fail` for the study. All checked
  rows passing returns `pass`. A wholly descriptive report returns `ok`.

The `os-mech/tolerance-report/1` result gives reference `nominal_mm`,
operating `lower_mm` and `upper_mm` and, for each chain, the settings that
attain each bound. At fixed temperature the sum is affine in each source.
At fixed source settings it is affine in temperature. Its extrema over
these closed intervals occur at endpoints. The algorithm solves two
temperature slices, aggregating each source in each slice. `max_swing_mm`
is the largest absolute change from varying just one source end to end
with the others held fixed at a maximizing configuration. Limits use
fraction arithmetic on round-trip decimal input values and return JSON
numbers. This result covers the stated linear chains only.

### Optional Monte Carlo

Set `samples` and a nonnegative integer `seed` (both default to zero).
Source names are sorted before drawing from a local pseudorandom generator.
Each source is uniform unless specified in `distributions`. Entries use
normalized fractions and support these forms.

| Source distribution | Parameters |
| --- | --- |
| `{"kind":"uniform"}` | From 0 to 1 |
| `{"kind":"triangular","mode":0.3}` | Mode in [0,1], default 0.5 |
| `{"kind":"truncated_normal","mean":0.5,"sigma":0.1}` | Underlying mean in [0,1], positive sigma, truncated to [0,1]. Defaults 0.5 and 1/6 |

Use source `temperature_c` for a variable operating temperature. Optional
`correlations` entries give distinct `left` and `right` source names and
`rho` strictly between −1 and 1. These are correlations of latent normal
variables in a Gaussian copula. The transformed dimensions can have other
Pearson correlations. Unlisted entries are zero. The matrix must be
positive definite. Exact shared or opposing motion uses one source with
an optional reversal. Partial correlations affect sampling and retain the
full interval support for the analytic calculation.

Per-row `sample` gives observed extrema, mean and population standard
deviation. `sample_summary.pass_fraction` counts simultaneous passes across
all checked chains divided by the number of draws. It is null without
limits. It estimates performance only for the specified model and seed.
Limits are 128 dimensions and 100,000 draws. For the standalone simulation,
draws times the number of dimensions plus distinct terms per chain, with
an additional source-count squared per draw for a correlation matrix,
must fit a budget of 2,000,000 operations.

## Rebuild against fixed criteria

```python
from pathlib import Path
from os_mech import loads
from os_mech.variation import robustness

def read(name):
    return loads(Path("examples", name + ".json").read_text(encoding="utf-8"))

study = {
    "schema": "os-mech/variation/1", "units": "mm",
    "dimensions": {"bore": {"minus_mm": 0.05, "plus_mm": 0.05}},
    "samples": 4, "seed": 7,
}
report = robustness(read("plate"), read("shaft"), study, overrides={"bore": 11})
assert report["nominal"]["status"] == "pass"
assert report["cases"][0]["status"] == "fail"
print(report["observed"], report["sensitivity"])
```

The dimensions here are **independent length parameters** of a design or a
[project](project.md). Omit `nominal_mm`. The design parameters after
`overrides` supply the baseline. Vary the inputs of derived quantities.
For assemblies, expose variable dimensions as project drives and supply
fixed joint coordinates through `positions`. The diameter convention for
`fits` still applies. A radius parameter can instead use a stack term with
coefficient 2.

The study accepts the same optional materials, temperature, distributions,
correlations, fits and stacks. The default `corners: true` rebuilds all
combinations of source endpoints, including temperature endpoints. For
many drives, set `corners: false` and choose a positive `samples` count.
At most 4,096 cases in addition to nominal are accepted. The request
fails if it exceeds that count. Every case calls [project evaluation](project.md)
with the original requirements or [audit policy](audit.md). An audit that
requires an unverified topic stays unresolved.

The `os-mech/robustness-report/1` result includes the raw `nominal` report,
`nominal_controls`, combined `nominal_status` and a `cases` list with full
reports and replayable overrides. `counts` includes nominal. The
`sample_summary` counts only sampled geometry and its datum controls.
Unknown and error rows stay in its denominator. Optional analytic fits
and stacks are checked separately in `tolerances` and can fail the study.
The overall priority is `error`, `fail`, `unknown`, `pass`. Builds without
any acceptance check give `unknown`. The top-level document, study and
requirements IDs hash original inputs. Nested IDs identify resolved inputs.

`observed` gives measured extrema and case IDs. `sensitivity` ranks sources
separately for each available metric. `max_abs_change` compares paired corners
that differ only in one setting. `pair` records the witness cases.
`pearson_r` describes the sample association with normalized source settings
when at least three nonconstant pairs are available. Correlations can
confound these associations. A finite survey can miss an interior failure.
Even a complete corner enumeration gives no continuous guarantee for CAD.

### Inspect measured datums

Use `controls` in a variation study. A study with `dimensions: {}` and
controls checks a single pose. With the following controls the part must
declare a cylindrical `bore`, a cylindrical `pilot` and a planar `seat`
as [datums](interfaces.md).

```json
[
  {"id":"align","kind":"coaxial","feature":{"datum":"bore"},
   "reference":{"datum":"pilot"},"stations_mm":[[0,0,0],[0,0,6]],"tolerance_mm":0.08},
  {"id":"locate","kind":"position","feature":{"datum":"bore"},
   "target":{"point":[0,0,0],"axis":[0,0,1]},
   "stations_mm":[[0,0,0],[0,0,6]],"tolerance_mm":0.1},
  {"id":"square","kind":"perpendicular","feature":{"datum":"bore"},
   "reference":{"datum":"seat"},"tolerance_deg":0.1}
]
```

For assemblies include the occurrence ID on each endpoint, for example
`{"instance":"cover","datum":"bore"}`. Each control uses actual uniquely
bound final faces in world coordinates. Missing, ambiguous or indistinguishable
bindings on one occurrence give `unknown`. Coaxial and position controls intersect the feature axis
with two planes through the supplied world points, normal to the reference
axis. The reference is the measured cylinder axis or the literal target
line. Twice the larger radial offset gives `diameter_mm`. This covers the
ideal axis between those planes because its transverse offset is affine.
Perpendicularity checks the angular error between two axes, two planes,
or an axis and a plane. These support measurements exclude trim coverage,
surface form, material-condition modifiers, inspection uncertainty and
standards certification.

## Choose a bore with measured margin

Run `python examples/variation_beam.py` to replay the [beam envelope](beam-adapter.md)
with fixed criteria and common random draws. The two available bore radii
are 8.625 and 8.68 mm. Each has a ±0.05 mm radius tolerance. The nominal
gaps are 0.500 and 0.544 mm. At the lower radius limits the gaps are
0.460 and 0.504 mm. Only the larger option passes every evaluated case.
The evidence covers mechanical clearance to the listed segment envelope.
