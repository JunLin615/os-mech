# Evaluator notes

Keep these notes, the stock generator, the grader, examples and tests outside the
solver's environment. The brief and the custodian's original stock define acceptance.
Use this page to audit the evidence after freezing the output.

## Measurement policy

[geometry.py](geometry.py) uses OCCT primitives, extrema, analytic supports and
regularized Booleans. It reads every STEP root from bytes, requires millimetres,
walks located compounds and validates positive-volume solids with closed shells.
Names and face indices have no authority. [report.py](report.py) records both
directions of material difference. An equal volume can hide a misplaced cut.
Inconsistent Boolean mass balance leaves the comparison unresolved. A contact
requires a coincident trimmed area and a separate overlap-volume check.

Nominal numerical comparisons use 10⁻⁶ mm, 10⁻⁵ mm² and 10⁻⁵ mm³. Selected reported
scalars have a separate absolute rounding allowance of 0.001 in their stated units.
These are numerical checks for synthetic geometry. They allocate no manufacturing
tolerance. For unusual STEP encodings, inspect unresolved cylinder or planar support
recognition and repeat a section before drawing conclusions.

[rebuild.py](rebuild.py) checks the editable source separately, exporting fresh STEP
in memory and matching placed solids to the submitted export by their extents and
bidirectional material differences. It replays declared joints for the cell and jaws.
[evidence.py](evidence.py) maps selected numerical claims to the independent
measurements. The grader also checks reported input identities and supported output
hash fields. A human reviewer must still inspect feature-selection logic, the actual
run record, and explanations of continuous coverage. For example, an embedded body
can establish geometric agreement with the donor, but cannot establish who opened
the original file.

## Why the checks cover the specified motion

| Task | Acceptance argument | Negative control |
| --- | --- | --- |
| [Offset barrel](optics.py) | A constant perforated section moving in Z sweeps exactly its product with the full occupied height interval. Its two opposed drill centres come from the export. The reverse approach needs one positive-volume witness without glass. | Grow only the retainer to radius 10.35. Its 0.15 mm radial clearance fails even with no interference. |
| [Fixture bridge](stock.py) | Subtract the adapter from a full blank. Match each of the five voids to a prescribed profile and depth. Clip the real projections independently, and measure all ten cut pairs and both bearing areas. | Shift the far key pocket by 0.20 mm along +X. Its opposing gaps become 0.05 and 0.45 mm while both lands and volume persist. |
| [Tilt cell](optics.py) | Compare the fork and untilted cell to the prescribed geometry. Recover any visible pin bases. Repose the actual cell at three angles, and bound the whole interval as below. | Reduce just the deck opening to radius 9.5. The neutral beam clears. Both tilted endpoints penetrate. |
| [Gasket case](enclosure.py) | Compare the complete rectangular loops and full volumes beneath the inner land and groove. Check all three trimmed contacts, both rigid hole patterns and clearance to the isolated groove walls. | Cut a transverse slot at X in [12,13] under the seal. The installed volume and squeeze persist while the inner land and groove floor break. |
| [Parallel grip](grip.py) | Transform a moving jaw against a fixed post into a fixed jaw against the exact reverse sweep of the post. The swept post is a capsule extruded over its height. This works with an arbitrary connected relief. | Restore unrelieved stock on both jaws. The right jaw clears at both extremes and interferes with the post at halfway. |
| [Duct bracket](enclosure.py) | Check the two finite cylindrical runs and quarter torus as solids. Subtract the part from the prescribed drilled blank and re-extrude the one remaining removal's entrance profile through the full flange. | Raise just the horizontal port by 0.50 mm. The cable run has a 0.50 mm gap where 0.75 is required. |
| [STEP rework](stock.py) | Start from the exact issued solid, subtract only three authorized cutters, and compare the entire result. Check top and bottom material at the same XY coordinate, plus the complete boss and open corner. | Recess from underneath. Bounds and mass agree while the seat and the two material probes reverse. |

For each control the grader reloads a new copy, mutates only the indicated geometry
in memory and calls the original geometric evaluator. It checks that every named
target changes from pass to fail and that the named invariants still pass.
An unrelated dimension failure, a parser error or an already failing target cannot
count as a successful rejection.

### Tilt proof

Write `t = |angle|`, `s = sin(t)`, `c = cos(t)` in the local frame. The annulus
stays within `|Y| ≤ 12` and each cheek starts at `|Y| = 13`. The rotating body's
largest downward excursion is `12s + 3c`, increasing through 15°. Its gap above the
deck is at least `8 − 12s − 3c`. The pins are concentric with the cheek bores and
maintain a 0.30 mm radial gap. The pin radius also leaves at least 6 mm above the
deck. The moving aperture stays concentric with the beam.

At deck coordinates `(x,y,z)`, with opening radius `R`, the normal distance to the
infinite beam axis is at least `c sqrt(x²+y²) − |zs| ≥ Rc − 12s`. Subtract 6.5 mm.
The adverse terms attain their joint minimum at 15° on the lower leaning rim, with
axial projection magnitude `Rs + 12c < 22`. The same bound therefore applies to the
finite beam. The cheeks clear it by at least `13 − 6.5` along Y.

### Grip proof

Every translated tongue remains in `11 ≤ |X| ≤ 27` and has 0.5 mm clearance to
the slot floor and flanks. The larger unrelieved body sweep clears the guide top by
1 mm. The measured closed seats and mandatory upper material establish that the
coupon gap is exactly `g/2 − 10` on each side. It is positive for `g > 20`. The
jaw separation is at least `g`. Full closure at 20 touches each 60 mm² face.

### Bend proof

The bend centre has `Y = 16 + d` and `Z = 4 + h`, with
`d = 12(1 − cos φ)`, `h = 12 sin φ`, `0 ≤ φ ≤ 90°`. Its squared distance to
possible base stock is at least `h² + max(5 − d, 0)²`. For `d ≤ 5` this is
`25 + 14d`. For `d ≥ 5` it is at least 95. Subtract the tube radius after taking
the square root. The bend therefore has a minimum clearance of 1 mm, attained at
the inlet. The flange remains at least 18 mm from the centreline in Y. This gives
an analytic cross-check of the quarter-torus measurement.
