"""Density and constant linear expansion examples, with stock form and temperature scope."""

from __future__ import annotations

from copy import deepcopy
from fractions import Fraction

from os_mech import Part, build
from os_mech.model import normalize_numbers

from ._base import digest, fields, invalid, name, number, packet, positive, status
from ._data import MATERIALS, REVISIONS


def material(material_id):
    """Resolve example stock properties or an independently versioned caller record."""
    if type(material_id) is str:
        if material_id not in MATERIALS:
            invalid("material_id", "No such stock in the catalog", "unknown_material")
        data = {
            "name": material_id,
            "revision": REVISIONS["materials"],
            **deepcopy(MATERIALS[material_id]),
        }
    else:
        data = normalize_numbers(
            fields(
                material_id,
                "material_id",
                (
                    "name",
                    "revision",
                    "source",
                    "stock",
                    "density_kg_m3",
                    "cte_um_m_k",
                    "interval_c",
                ),
            ),
            "material_id",
        )
        for key in ("name", "revision", "source", "stock"):
            name(data[key], "material_id." + key)
        positive(data["density_kg_m3"], "material_id.density_kg_m3")
        number(data["cte_um_m_k"], "material_id.cte_um_m_k")
        interval = data["interval_c"]
        if interval is not None:
            if type(interval) not in (list, tuple) or len(interval) != 2:
                invalid("material_id.interval_c", "Supply a temperature interval or null")
            lo, hi = (number(n, "material_id.interval_c") for n in interval)
            if lo >= hi:
                invalid("material_id.interval_c", "Supply an increasing temperature interval")
    return packet(
        "material",
        **data,
        material_id=digest(data),
        origin="catalog" if type(material_id) is str else "caller",
    )


def mass(design, material_id):
    """A homogeneous, fully dense solid. Installation envelopes cannot establish mass."""
    spec = material(material_id)
    if type(design) is dict and design.get("schema") == "os-mech-kit/hardware/1":
        invalid(
            "design", "Installation envelopes include omitted or empty regions", "envelope_mass"
        )
    part = design if isinstance(design, Part) else build(design)
    grams = part.volume_mm3 * spec["density_kg_m3"] * 1e-6
    return packet(
        "mass",
        design_id=part.design_id,
        material=spec,
        volume_mm3=part.volume_mm3,
        mass_g=grams,
        basis="homogeneous solid at reported density",
    )


def expansion(material_id, length_mm, start_c, end_c):
    """Apply the published mean linear CTE as a constant, with a separate range check."""
    spec = material(material_id)
    length = positive(length_mm, "length_mm")
    start, end = number(start_c, "start_c"), number(end_c, "end_c")
    interval = spec["interval_c"]
    if interval is None:
        reason = "unspecified_temperature_range"
    elif min(start, end) < interval[0] or max(start, end) > interval[1]:
        reason = "outside_temperature_range"
    else:
        reason = "within_source_range"
    delta = length * spec["cte_um_m_k"] * 1e-6 * (end - start)
    if length + delta <= 0:
        invalid("end_c", "Constant expansion model would give a nonpositive final length")
    return packet(
        "expansion",
        material=spec,
        start_c=start,
        end_c=end,
        length_mm=length,
        delta_mm=delta,
        final_mm=length + delta,
        reason=reason,
        status="pass" if reason == "within_source_range" else "unknown",
        scope="temperature coverage for a constant mean CTE and free expansion",
    )


def thermal_gap(
    bore_mm, shaft_mm, bore_material, shaft_material, start_c, end_c, *, minimum_radial_mm=0
):
    """Check the minimum radial clearance at both ends of a linear temperature sweep."""
    bore = expansion(bore_material, bore_mm, start_c, end_c)
    shaft = expansion(shaft_material, shaft_mm, start_c, end_c)
    minimum = number(minimum_radial_mm, "minimum_radial_mm", nonnegative=True)

    # Use the round-trip decimal representations of the validated inputs.
    # Large, nearly equal diameters can otherwise lose more than one gap
    # ULP on subtraction. A fixed epsilon could hide a real interference.
    def radial_terms(record):
        radius = Fraction(str(record["length_mm"])) / 2
        cte = Fraction(str(record["material"]["cte_um_m_k"])) / 1_000_000
        return radius, radius * cte

    outer, outer_rate = radial_terms(bore)
    inner, inner_rate = radial_terms(shaft)
    temperature = Fraction(str(bore["end_c"])) - Fraction(str(bore["start_c"]))
    start = outer - inner
    change = (outer_rate - inner_rate) * temperature
    end = start + change
    coverage = status([bore, shaft])
    limit = Fraction(str(minimum))
    # The initial dimensions are direct inputs. Their comparison does not
    # depend on extrapolating either material's expansion coefficient.
    initial = "pass" if start >= limit else "fail"
    final = "pass" if end >= limit else "fail"
    start, end, change = float(start), float(end), float(change)
    checks = [
        {"kind": "initial_gap", "radial_mm": start, "status": initial},
        {
            "kind": "final_gap",
            "radial_mm": end,
            "coefficient_coverage": coverage,
            "status": final if coverage == "pass" else "unknown",
        },
    ]
    return packet(
        "thermal-gap",
        bore=bore,
        shaft=shaft,
        initial_radial_mm=start,
        final_radial_mm=end,
        change_radial_mm=change,
        minimum_radial_mm=minimum,
        checks=checks,
        status=status(checks),
        scope="concentric, unrestrained dimensions under uniform temperature",
    )
