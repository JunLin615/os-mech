"""Check selected reported scalars without giving submissions control of criteria.

The original briefs allowed arbitrary evidence layouts. The right column is
an adapter for the seven archived formats. A new run can report the same
scalars in evidence.json under "claims" using the left column verbatim.
"""

from .geometry import VOL, common, translate, volume

CLAIMS = {
    "offset-barrel": {
        "flat_wall_mm.observed": "measurements.flat_side_wall_mm",
        "window_slip_mm.observed": "measurements.window_radial_fit_mm",
        "ring_slip_mm.observed": "measurements.ring_radial_fit_mm",
        "axial_play_mm.observed": "measurements.axial_play_mm",
        "ring_volume_mm3.observed": "measurements.ring_volume_mm3",
        "beam_barrel.gap_mm": "measurements.beam_barrel_gap_mm",
        "beam_ring.gap_mm": "measurements.beam_ring_gap_mm",
        "front_barrel.gap_mm": "insertion.from_positive_z.minimum_barrel_gap_mm",
        "front_window.gap_mm": "insertion.from_positive_z.minimum_window_gap_mm",
    },
    "fixture-bridge": {
        "volume_mm3.observed": "adapter.volume_mm3",
        "minimum_web_mm.observed": "stock.minimum_between_cuts_mm",
        "near_land.area_mm2": "assembly.land_pairs.near.contact_area_mm2",
        "far_land.area_mm2": "assembly.land_pairs.far.contact_area_mm2",
        **{
            f"{key}_sides.minimum_gap_mm": f"individual_clearances.{item}.pin_vs_plate.gap_mm"
            for key, item in zip(
                ("near_a", "near_b", "far_key", "far_pin"),
                ("near-1", "near-2", "far-1", "far-2"),
                strict=True,
            )
        },
        **{
            f"{key}_tip_mm.observed": f"individual_clearances.{item}.tip_clearance_mm"
            for key, item in zip(
                ("near_a", "near_b", "far_key", "far_pin"),
                ("near-1", "near-2", "far-1", "far-2"),
                strict=True,
            )
        },
    },
    "tilt-cell": {
        f"{pair}_{angle}.gap_mm": f"poses.{i}.clearances.{pair}.gap_mm"
        for pair in ("beam_fork", "cell_fork", "beam_cell")
        for i, angle in enumerate((-15, 0, 15))
    },
    "step-rework": {
        "removed_mm3.observed": "checks.only_three_removals.comparison.volume_mm3.removed",
        "recess_floor_mm2.observed": "checks.counterbore.floor_area_mm2",
        "recess_floor_mm2.z_mm": "checks.counterbore.floor_z_mm",
        "only_authorized_removals.volume_mm3": "checks.only_three_removals.comparison.volume_mm3.after",
    },
    "gasket-case": {
        "squeeze.observed": "checks.volume_and_squeeze.squeeze_fraction",
        "fill.observed": "checks.volume_and_squeeze.groove_fill_fraction",
        "free_volume_mm3.observed": "checks.volume_and_squeeze.free_volume_mm3",
        "side_gaps.gap_mm": "checks.side_gaps.minimum_mm",
        "groove_to_drill_mm.observed": "checks.fastener_webs.minimum_groove_to_hole_mm",
        "base_edge_mm.observed": "checks.fastener_webs.minimum_edge_to_hole_mm",
    },
    "parallel-grip": {
        **{
            f"{side}_sensor_stroke.gap_mm": f"minimum_gaps_mm.{side}.sensor"
            for side in ("left", "right")
        },
        **{
            f"{side}_guide_stroke.gap_mm": f"minimum_gaps_mm.{side}.guide_without_sensor"
            for side in ("left", "right")
        },
        **{
            f"{side}_clamp.area_mm2": f"seats.contact_area_mm2.{side}" for side in ("left", "right")
        },
        **{
            f"jaw_gap_{g}.observed": f"poses.{pose}.g_mm"
            for g, pose in ((44, "open"), (32, "halfway"), (20, "closed"))
        },
    },
    "duct-bracket": {
        "volume_mm3.observed": "volume_mm3",
        "lightening_area_mm2.observed": "lightening_area_mm2",
        "centreline_mm.observed": "lengths_mm.cable",
        "bend.centreline_mm": "lengths_mm.bend",
        **{
            f"{key}.gap_mm": f"clearances_to_bracket.{key}.gap_mm"
            for key in ("air", "rise", "bend", "run")
        },
    },
}


def field(obj, path):
    for key in path.split("."):
        if isinstance(obj, dict):
            obj = obj.get(key)
        elif isinstance(obj, list) and key.isdigit() and int(key) < len(obj):
            obj = obj[int(key)]
        else:
            return None
    return obj


def review(r, case, parts, evidence, issued, step_hash):
    claims = evidence.get("claims", {})
    if not isinstance(claims, dict):
        r.record("reported_values", None, reason="Expected an object of named measurements")
        return
    missing = []
    discrepancies = {}
    verified = {}
    for key, path in CLAIMS[case].items():
        measured = field(r.checks, key)
        reported = field(evidence, path)
        if reported is None:
            reported = claims.get(key)
        if type(reported) not in (float, int) or measured is None:
            missing.append(key)
        elif abs(measured - reported) > 0.001:
            discrepancies[key] = {"reported": reported, "measured": measured}
        else:
            verified[key] = reported
    r.record(
        "reported_values",
        False if discrepancies else (None if missing else True),
        missing=missing,
        discrepancies=discrepancies,
        verified=verified,
    )

    for name, digest in issued.items():
        path = "source.sha256" if name == "donor" else f"fixtures.{name}.source.sha256"
        reported = field(evidence, path) or field(evidence, f"source_sha256.{name}")
        if reported is not None or name == "donor":
            r.record(
                name + "_identity",
                None if reported is None else reported == digest,
                reported=reported,
                issued=digest,
            )
    for path in ("result.sha256", "step.source.sha256", "step.sha256", "adapter.step.sha256"):
        reported = field(evidence, path)
        if reported is not None:
            r.record(
                "export_identity_" + path,
                reported == step_hash,
                reported=reported,
                actual=step_hash,
            )
    if case == "offset-barrel":
        # The solver can choose any witness inside the stroke. Reconstruct it.
        z = field(evidence, "insertion.from_negative_z.witness_lower_face_z_mm")
        z = claims.get("rear_witness_z_mm") if z is None else z
        if type(z) not in (int, float):
            r.record("reported_rear_collision", None, reason="No witness height")
        elif not -3 <= z <= 7.15:
            r.record("reported_rear_collision", False, height_mm=z)
        else:
            overlap = volume(common(parts[0], translate(parts[2], z=z - 7.15)))
            r.record(
                "reported_rear_collision", overlap > VOL, height_mm=z, intersection_mm3=overlap
            )
