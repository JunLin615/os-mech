# Instrument enclosure with a continuous face gasket

Run `python -I -B solve.py --out NEW_DIRECTORY` using the OS Mech environment.
Keep `brief.json` alongside the script. The destination must be new. All lengths
are in mm. The dimensional inputs are grouped in `Dimensions` in the script.

## Deliverables

Each run writes the following files in the output directory.

| File | Purpose |
| --- | --- |
| `design.json` | Editable assembly with feature histories for the base, lid and installed gasket |
| `result.step` | Closed three-solid assembly at its hard stops |
| `gasket_free.json` and `gasket_free.step` | Free gasket in isolation, bottom at Z = 0 |
| `evidence.json` | Measured dimensions, bore axes, checks and STEP round trip |
| `sections.json` | Ordered section curves for the two gasket states and grooved base |
| `audit.json` | Static contact allowances and all three measured pairs |

## Fit and continuity

Both gasket states share a 74 × 48 midline. For midline dimensions m and n and
full width w, subtracting the inner rectangle from the outer gives
(m + w)(n + w) − (m − w)(n − w) = 2(m + n)w. This identity includes all four
sharp corners.

| State | Outer | Inner | Width | Height | Plan area (mm²) | Volume (mm³) |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| Free | 77 × 51 | 71 × 45 | 3 | 2 | 732 | 1,464 |
| Installed | 77.75 × 51.75 | 70.25 × 44.25 | 3.75 | 1.6 | 915 | 1,464 |
| Groove | 78 × 52 | 70 × 44 | 4 | 1.6 | 976 | 1,561.6 |

Closing against the rigid lands gives a squeeze fraction of 1 − 1.6/2 = **0.20**.
Volume conservation gives w = 1,464/(244 × 1.6) = **3.75**. Groove fill is
1,464/1,561.6 = **0.9375**. All four straight sides have **0.125** clearance to
each groove wall, 0.025 above the specified minimum.

Each gasket is one rectangular prism with a strictly nested through-cut. The
cross section therefore stays constant throughout its height. The sections at
Z = 1 and 23.2 each recover one material region with one outer loop and one hole.
The script checks that each loop closes along four axis-parallel lines through
all four expected corners. The same construction makes the groove continuous.
At Z = 23.2 the base separates into inner and outer lands around that groove.

## Stops, holes and material separation

The 66 × 40 cavity leaves a 3 thick floor. The groove floor lies at Z = 22.4.
The inner land is 2 wide and continuous. The outer land is 7 wide before
drilling. Both seat against the lid at Z = 24. The lid ends at Z = 27.
Inspection of the replay found 440 mm² of inner and 1,979.68319 mm² of outer
stop faces. The groove floor is 976 mm² and each gasket contact covers 915 mm².

All four Ø3.4 bores through each rigid part have matching vertical axes at
(±42, ±29). Their measured center offsets across the joint are zero. The
minimum outer edge web is 4 − 1.7 = **2.3**. The closest groove point to each
axis is its respective corner (±39, ±26), so the minimum groove web is
√(3² + 3²) − 1.7 = **2.54264**. Each hole lies entirely outside the groove.

The installed ring lies strictly inside the groove in plan and spans exactly
Z = 22.4 through 24. Thus only its bottom and top touch the rigid parts.
The lid and base share only the hard-stop plane. The pair audit measured
zero gap and zero intersection volume for each of these three contacts.
OS Mech reimported the assembly STEP in mm and found its material and
occurrences unchanged. A separate replay check also found unchanged material
for the free gasket STEP.

This is a static geometric model with an ideal volume-preserving rectangular
section. Leakage, material response, corner stresses, tolerances and fabrication
are outside its scope. It establishes no weatherproofing or ingress rating.
