"""Axial flat-ended cutter, holder and fixture checks over a complete straight feed."""

from __future__ import annotations

from os_mech import audit, build

from ._base import (
    clearance,
    digest,
    frame_of,
    invalid,
    name,
    number,
    packet,
    positive,
    status,
    tube,
)
from .holes import cut_hole, recipe_id


def machining_access(
    stock,
    cutter_mm,
    depth_mm,
    flute_mm,
    holder_mm,
    holder_height_mm,
    travel_mm,
    *,
    frame=None,
    fixtures=None,
    minimum_mm=0,
    end="blind",
    minimum_floor_mm=0,
    allowed_removal=None,
    operation_id=None,
):
    """Plunge from +Z toward -Z. The tool tip ends at -depth_mm in the supplied frame."""
    tool_r = positive(cutter_mm, "cutter_mm") / 2
    holder_r = positive(holder_mm, "holder_mm") / 2
    depth = positive(depth_mm, "depth_mm")
    flute = positive(flute_mm, "flute_mm")
    height = positive(holder_height_mm, "holder_height_mm")
    travel = positive(travel_mm, "travel_mm")
    minimum = number(minimum_mm, "minimum_mm", nonnegative=True)
    pose = frame_of(frame)
    if travel <= depth:
        invalid("travel_mm", "Start the tip above stock")
    if fixtures is not None and type(fixtures) is not dict:
        invalid("fixtures", "Supply named fixture designs in world coordinates")
    cut = cut_hole(
        stock,
        recipe_id(stock, "plunge", operation_id),
        {"kind": "drill", "depth_mm": depth, "diameter_mm": cutter_mm, "frame": pose.to_dict()},
        end=end,
        minimum_floor_mm=minimum_floor_mm,
    )
    base = flute - depth
    # The union of every position of an axially translated cylinder is a
    # longer cylinder. Preserve the two radii separately for side access.
    cutter = tube(0, tool_r, -depth, base + travel, frame=pose, tag="flute")
    holder = tube(0, holder_r, base, base + height + travel, frame=pose, tag="holder")
    free = tube(0, tool_r, 0, base + travel, frame=pose, tag="approach")
    # Permit the intended face contact only. Positive overlap with a roof
    # above the entry plane still fails, even with an unobstructed axis.
    entry = audit(
        {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"stock": stock, "free": free},
            "instances": [{"id": key, "part": key} for key in ("stock", "free")],
        },
        {
            "schema": "os-mech/audit/1",
            "units": "mm",
            # The original stock may have a cavity opened by this plunge.
            # Here the question concerns the unobstructed external approach.
            "screen": {"sealed": "allow"},
            "contacts": [{"left": "stock", "right": "free", "reason": "entry plane"}],
            "required": ["static_pairs"],
        },
    )
    checks = [
        {"kind": "removal", "status": cut["status"], "measurements": cut["checks"]},
        {"kind": "flute_reach", "margin_mm": base, "status": "pass" if base >= 0 else "fail"},
        {"kind": "approach_stock", "status": entry["status"], "audit": entry},
        clearance(build(stock), "holder_stock", holder, minimum),
    ]
    if allowed_removal is not None:
        check = audit(
            cut["tool"]["design"],
            {
                "schema": "os-mech/audit/1",
                "units": "mm",
                "required": ["extent"],
                "regions": [{"id": "permitted", "kind": "inside", "region": allowed_removal}],
            },
        )
        checks.append({"kind": "allowed_cut", "status": check["status"], "audit": check})
    for key, fixture in (fixtures or {}).items():
        name(key, "fixtures")
        obstacle = build(fixture)
        for label, sweep in (("flute", cutter), ("holder", holder)):
            checks.append({"fixture": key, **clearance(obstacle, f"{label}:{key}", sweep, minimum)})
    setup = {
        "cutter_mm": cutter_mm,
        "depth_mm": depth,
        "flute_mm": flute,
        "holder_mm": holder_mm,
        "holder_height_mm": height,
        "travel_mm": travel,
        "frame": pose.to_dict(),
        "minimum_mm": minimum,
        "end": end,
        "minimum_floor_mm": minimum_floor_mm,
    }
    return packet(
        "machining-access",
        status=status(checks),
        stock_id=cut["input_id"],
        operation_id=cut["id"],
        setup=setup,
        setup_id=digest([setup, fixtures, allowed_removal]),
        design=cut["design"],
        design_id=cut["design_id"],
        removed_mm3=cut["removed_mm3"],
        cutting_volume=cut["tool"]["design"],
        flute_sweep=cutter,
        holder_sweep=holder,
        checks=checks,
        scope="one axial flat-ended plunge with a cylindrical holder",
        unchecked=["fixture clamping", "runout", "feeds and forces", "machine travel"],
    )
