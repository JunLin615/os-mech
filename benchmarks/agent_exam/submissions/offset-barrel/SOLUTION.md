# Offset optical barrel

Use the installed OS Mech Python interpreter to run `python -I -B solve.py --out NEW_DIRECTORY`.
The output directory must be new. The script builds the assembly from the saved
`design.json`, exports the installed `result.step` and reads the STEP back without
repair. Each run produces
`evidence.json` for the results, `checks.json` for dimensions, contact-free
clearances and STEP comparison, and `paths.json` for both approaches and the sweep.
All distances are in mm and volumes in mm³.

## Installation

The shoulder is at Z = 3. Lower the window from +Z first. Its radius 10 fits the
radius 10.5 socket with 0.50 radial clearance all the way down. Before seating,
the lower face stays above the shoulder. At the seat the window and shoulder
touch over radii 8 through 10, with no shared interior volume. This contact is
intentional. The ring joint then moves from 21 to 7.15, the world height of its
lower face. The 2 mm ring sits 0.15 above the window with 0.25 radial clearance.

The stock axis is world Z. All radii below use the parallel axis through
(1, −1), except the radius 17 outside stock. The socket reaches its maximum X
of 11.50 at Y = −1. The flat at X = 14.50 spans that point, giving the measured
3.00 normal wall over the full height of the socket. Spanner holes lie along
±Y to leave the +X radial section uninterrupted. Each has 0.55 inner and 0.50
outer ligament, measured along the line of centers where the circular rims
are closest. The drilled ring volume is 2π(10.25² − 8.20² − 2 × 0.50²),
or 234.504184 mm³. The radius 7.75 beam has 0.25 clearance at the throat,
2.75 at the socket and 0.45 at the ring. The SDK checks the entire beam from
Z = −1 through 21 against the two opaque components.

## Continuous path checks

**From +Z, pass.** Let P denote the ring's perforated planar section. At lower
face height h its material is P × [h, h + 2]. The union as h travels from 21
down to 7.15 is exactly P × [7.15, 23]. The SDK checks this solid against
the installed barrel and window. It measures minimum gaps of 0.25 and 0.15,
respectively. The ring stays above the shoulder throughout. Its outer rim and
the socket share a Z range at the installed position, and the ring and window
overlap in projection. Thus both minima are attained. Independently, the SDK
path report partitions the full stroke into 213 bounded intervals against the
barrel and 18 against the window. The conservative lower bounds exceed 0.2190
and 0.1190, respectively, above the required 0.20 and 0.10.

**From −Z, blocked.** This assembly omits the window. The shoulder occupies
the whole radial extent of the ring in Z = [0, 3]. Its throat ends at radius 8,
inside the ring bore. The ring fits within the D-shaped stock because 10.25 + √2
is less than 17 and 1 + 10.25 is less than 14.50. Thus every height −2 < h < 3
gives positive overlap. At one third of the prescribed stroke, h = 0.383333,
the entire ring is inside the shoulder. The measured interference is 234.504184
mm³. This sampled witness establishes blockage without imposing a false
requirement that the reverse approach succeed.

All findings apply to nominal rigid geometry and the stated axial motions.
Bonding, tooling, production tolerances and optical performance are outside
this assessment. The installed export contains only the three physical parts.
Both STEP imports gave unchanged material and placements, with no transfer
warnings. The export timestamp and corresponding digest differ across runs.
