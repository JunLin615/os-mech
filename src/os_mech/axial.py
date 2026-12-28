"""Check a local Z probe against independent chords on spherical or planar faces."""

import math

from . import model, sections
from .engine import CONTACT_GUARD_MM, Part
from .errors import KernelError

_LIMIT = 2 * CONTACT_GUARD_MM
_RINGS = (0.09, 0.22, 0.39, 0.57)


def _ends(probe):
    if probe["status"] == "ok" and len(probe["intervals"]) == 1:
        span = probe["intervals"][0]
        return [span["entry_mm"][2], span["exit_mm"][2]]
    return None


def _sag(radius, r):
    if radius is None:
        return 0.0
    # Rationalized sag preserves small displacements on shallow spheres.
    root = math.sqrt((abs(radius) - r) * (abs(radius) + r))
    return r * r / (radius + math.copysign(root, radius))


def _side(first, last, index):
    r1, r2 = first["radius_mm"], last["radius_mm"]
    z1, z2 = first["ends_mm"][index], last["ends_mm"][index]
    dz = z2 - z1
    radius = None
    if abs(dz) > _LIMIT:
        offset = (r2 * r2 - r1 * r1 + dz * dz) / (2 * dz)
        radius = math.copysign(math.hypot(offset, r1), dz)
    return {
        "type": "plane" if radius is None else "sphere",
        "vertex_local_z_mm": z1 - _sag(radius, r1),
        "signed_radius_mm": radius,
    }


def _supported(side, event, anchor):
    # Check the actual hit supports. Counting spherical faces anywhere on
    # the part could certify a cylindrical chord or an unrelated small cap.
    if event["surface"] != side["type"] or anchor["surface"] != side["type"]:
        return False
    if side["type"] == "plane":
        return math.hypot(*event["plane_axis"][:2]) <= 1e-9
    center = event["sphere_center_mm"]
    return (
        math.hypot(*center[:2]) <= _LIMIT
        and math.dist(center, anchor["sphere_center_mm"]) <= _LIMIT
        and abs(event["sphere_radius_mm"] - anchor["sphere_radius_mm"]) <= _LIMIT
        and (center[2] - event["point_mm"][2]) * side["signed_radius_mm"] > 0
    )


def _unknown(reason, **data):
    return {"status": "unknown", "reason": reason, **data}


def _fit(chords, supports):
    if any(row["status"] != "ok" for row in chords):
        return _unknown("incomplete_station")
    first, last = (row for row in chords if row["role"] == "fit")
    try:
        sides = [_side(first, last, index) for index in range(2)]
        for row in chords:
            row["residual_mm"] = [
                abs(
                    side["vertex_local_z_mm"] + _sag(side["signed_radius_mm"], row["radius_mm"]) - z
                )
                for side, z in zip(sides, row["ends_mm"], strict=True)
            ]
    except (ValueError, ArithmeticError):
        return _unknown("not_spherical")
    for i, side in enumerate(sides):
        side["max_residual_mm"] = max(row["residual_mm"][i] for row in chords)
    residual = max(side["max_residual_mm"] for side in sides)
    if residual > _LIMIT:
        return _unknown("holdout_residual", max_residual_mm=residual)
    if not all(
        _supported(side, pair[i], supports[0][i])
        for pair in supports
        for i, side in enumerate(sides)
    ):
        return _unknown("unsupported_surface", max_residual_mm=residual)
    # Tiny sag differences at large local Z can round to a convincing
    # but ill-conditioned fit. Keep the independent estimate and compare
    # its curvature with the actual faces only after checking the holdouts.
    for i, side in enumerate(sides):
        if side["type"] == "sphere":
            radius = abs(side["signed_radius_mm"])
            side["support_radius_mm"] = supports[0][i]["sphere_radius_mm"]
            side["max_radius_error_mm"] = max(
                abs(radius - pair[i]["sphere_radius_mm"]) for pair in supports
            )
    if any(side.get("max_radius_error_mm", 0) > _LIMIT for side in sides):
        return _unknown("radius_mismatch", sides=sides, max_residual_mm=residual)
    width = sides[1]["vertex_local_z_mm"] - sides[0]["vertex_local_z_mm"]
    if width <= _LIMIT:
        return _unknown("unresolved_thickness", max_residual_mm=residual)
    return {
        "status": "ok",
        "sides": sides,
        "max_residual_mm": residual,
        "center_thickness_mm": width,
    }


def axial_profile(part: Part, *, radius_mm: float | None = None) -> dict:
    """Compare the part's Z-axis probe with a two-chord fit and 14 holdouts.

    Radius sets the scale for four ring fractions. The default uses the
    smallest distance to an XY side of the part's local bounding box.
    """
    from ._surfaces import bounds

    if radius_mm is not None:
        radius_mm = model._number(radius_mm, "radius_mm", {}, positive=True)
    report = {
        "schema": "os-mech/axial-profile/1",
        "design_id": part.design_id,
        "radius_mm": radius_mm,
        "limit_mm": _LIMIT,
        "center": None,
        "center_difference_mm": None,
        "chords": [],
    }

    def unavailable(reason):
        return _unknown(reason, **report, fit=_unknown(reason))

    try:
        box = bounds(part._shape)
    except KernelError as exc:
        return unavailable(exc.code)
    low, high = box["min"], box["max"]
    z0, z1 = low[2] - 1, high[2] + 1
    if not math.isfinite(z1 - z0) or z0 >= z1:
        return unavailable("insufficient_precision")

    def probe(x, y):
        return sections.material_intervals(part, [x, y, z0], [x, y, z1])

    center = report["center"] = probe(0.0, 0.0)
    if radius_mm is None:
        radius_mm = min(-low[0], -low[1], high[0], high[1])
        if radius_mm <= 0:
            return unavailable("unusable_local_axis")
        report["radius_mm"] = radius_mm
    if radius_mm * _RINGS[0] <= _LIMIT or math.ulp(radius_mm) > CONTACT_GUARD_MM:
        return unavailable("unusable_radius")

    supports = []
    for fraction in _RINGS:
        r = radius_mm * fraction
        for quadrant in range(4):
            # Avoid sampling exactly along the typical meridian seam.
            angle = 0.337 + quadrant * math.pi / 2
            xy = [math.cos(angle) * r, math.sin(angle) * r]
            result = probe(*xy)
            ends = _ends(result)
            construction = quadrant == 0 and fraction in (_RINGS[0], _RINGS[-1])
            row = {
                "role": "fit" if construction else "holdout",
                "xy_mm": xy,
                "radius_mm": r,
                "status": "ok" if ends is not None else "unknown",
                "ends_mm": ends,
                "surfaces": [event["surface"] for event in result["events"]],
            }
            if ends is None:
                row["reason"] = result.get("reason", "expected_one_interval")
            report["chords"].append(row)
            supports.append(result["events"])

    # Keep the fit independent. Neither its construction nor its residuals
    # use the direct central measurement.
    fit = report["fit"] = _fit(report["chords"], supports)
    if fit["status"] != "ok":
        return _unknown(fit["reason"], **report)
    ends = _ends(center)
    if ends is None:
        return _unknown("unresolved_center", **report)
    difference = report["center_difference_mm"] = max(
        abs(z - side["vertex_local_z_mm"]) for z, side in zip(ends, fit["sides"], strict=True)
    )
    if difference > _LIMIT:
        return _unknown("disagrees_with_center", **report)
    if not all(
        _supported(side, center["events"][i], supports[0][i])
        and (
            side["type"] == "plane"
            or abs(abs(side["signed_radius_mm"]) - center["events"][i]["sphere_radius_mm"])
            <= _LIMIT
        )
        for i, side in enumerate(fit["sides"])
    ):
        return _unknown("center_surface_mismatch", **report)
    return {"status": "ok", **report}
