# Required contacts

Use `check_contacts(assembly, contacts, positions=...)`, the corresponding
`Assembly` method or `os-mech example check_contacts`. Every row in this
operation is an obligation at the resolved pose. In [audit](audit.md), a row is
a permission unless it includes `"required": true`. An audit with
`"required": ["contacts"]` also detects the absence of any such obligation.

```python
from os_mech import check_contacts, example

args = example("check_contacts")["args"]
seat = {
    "left": "base", "right": "lid", "reason": "Three bearing pads",
    "maximum_gap_mm": 0.01,
    "patches": [{
        "relative_to": "base", "normal": [0, 0, 1],
        "stations_mm": [[1, 1, 2], [7, 1, 2], [1, 7, 2]],
        "depth_mm": 0.25, "location_tolerance_mm": 0.001
    }]
}
result = check_contacts(args["assembly"], [seat], positions={"lid": 2.05})
assert result["status"] == "fail"
station = result["pairs"][0]["patches"][0]["stations"][0]
assert station["signed_gap_mm"] > 0.049
```

Each distinct unordered pair needs a reason. Local measurements follow the
declared left and right order. The underlying pair `measurement` has its own
sorted order for nearest points. A pair with no patches tests the
smallest surface gap anywhere between the solids. The allowed opening defaults
to zero. Even a large opening allowance cannot authorize penetration. The
pair report separates the underlying measurement and the proximity verdict.
The proximity check also requires a pair of witness points within the opening
limit. A zero gap reported by the kernel or two touching projections alone
cannot establish required contact.
A missing pair in a broad-phase candidate set still needs a measurement.

When placement uncertainty could change a passing decision, the engine
locates a point near the contact on each original shell. It moves the two
solids into local coordinates around these points before applying their
relative travel. This keeps a small movement visible even when the assembly
or the parts themselves have large coordinates. The reference orientation
is selected by geometry and placement, independently of the instance names.
[Static contact permissions](contact-proof.md) and stationary pairs on a
trajectory check support at their own poses.

A pair can have valid support and still exceed its opening limit.
`measurement.relative_check` records the optional support check.
`placement_error_mm` covers the conversion of the relative pose.
`anchor_drift_mm` measures how far the two original anchor points fall
from their respective shells after placement. A large cylinder or sphere
can lose a small shift when its centre is moved, even with an exactly
representable pose. Both terms count against the available margin. At a
positive opening limit, `anchor_distance_mm` also checks the separation of
the original shell points before kernel placement.

For a pair of aligned boxes, balls or straight round bars, `native_gap_mm`
checks the opening again using the original dimensions and the declared
pose. This retains a small diagonal displacement at a corner even when
its effect on the centre distance is below one floating-point step.
For other shapes the recheck retains the actual vertex, edge or face
on each original shell. `envelope_gap_mm` can expose separation of
their enclosing volumes even with a distant protrusion on the same part.
`witness_gap_mm` checks round rims, cylinders and spheres at those
features. For parallel circular supports, the recheck accounts for
separation outside the rim and clearance inside the bore. It combines
the radial gap with the axial gap before rounding the distance. This
also applies at a vertex on a circular seam. For example, radial and
axial openings of 0.125 and 0.09375 mm give a distance of 0.15625 mm.

A point near an endpoint can be a poor choice of witness. The engine
can also check a full circle against the interior of an adjacent line
segment or a ball against the interior of a trimmed plane. A projection
outside the segment or into a hole provides no evidence. If the opening
cannot be confirmed, it stays unresolved. Overlapping envelopes alone
cannot establish contact or interference.

`proximity.relative_check` also accounts for the required opening when it
is close to its limit. A conflicting or unresolved recheck keeps the pair
from passing, including when the request has no patches. Use the pair or
report status to decide whether the full requirement was met.

Add patches when a different part of the same pair could be touching, such as
a side stop under a lifted clamp. The unit normal points from left to right.
Each point names an expected material exit on the left, in world coordinates
or in the named occurrence's current frame. The location tolerance (default
zero) locates that exit along the normal. The opening limit applies separately
between the measured exit and the next material on the right. The check
compares both ray distances and boundary points projected onto the normal.
It rechecks the measured crossings on the line defined by the original
station and normal, keeping station differences unrounded until the limits
are tested. Parent frames, pivot rotations and slides use the same
[placement calculation](intervals.md#precision-on-a-long-line) as interval
queries. This also applies when a short probe has to extend through a
distant part of the stock. A grazing intersection that cannot be matched
to the measured trim stays unresolved. Probe depth on
**each** side must exceed the sum of those limits plus four contact guards.
Use interior stations away from trims. Every station must pass, including
stations on disconnected lands. A missing exit, reversed order or excessive
gap identifies a fault. An ambiguous measurement or a disagreement below the
resolution guard can remain `unknown`. Numerical noise cannot raise a
positive gap or location limit. At nominal zero the representation
allowance is capped at 10⁻¹² mm. Near a decision boundary a probe or
placement with large uncertainty stays unresolved. Move the working frame
closer or use a shorter probe while retaining both surfaces.

The record retains positions, assembly and query identities, measured boundary
points, signed gaps, margins, first problematic station and worst measured gap
per patch. Interpret margins only with their status. A failed station can lack
a numeric gap. `complete` is false if any sample is unresolved, even in a
failed row. The total budget is 4,096 obligations and 8,192 stations per query.

The result covers the specified pose, pairs and samples. It establishes no
continuous patch coverage, seal, preload or force. Use an audit to check all
other pairs and a motion check for a path.
