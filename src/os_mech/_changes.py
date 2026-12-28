"""Measure local changes between two valid solids in the same coordinate frame."""

import math

from OCP.TopoDS import TopoDS_Shape

from . import _kernel
from ._surfaces import bounds
from .errors import KernelError


def _pieces(left: TopoDS_Shape, right: TopoDS_Shape) -> list[dict]:
    # A cut here can leave any number of solids, including none.
    pieces = [
        {"volume_mm3": _kernel.volume(solid), "bounds_mm": bounds(solid)}
        for solid in _kernel._solids(_kernel._boolean("cut", left, right))
    ]
    return sorted(
        pieces,
        key=lambda p: (p["bounds_mm"]["min"], p["bounds_mm"]["max"], p["volume_mm3"]),
    )


def difference(
    before: TopoDS_Shape, after: TopoDS_Shape, old_volume: float, new_volume: float
) -> tuple[dict, dict]:
    """Return volume accounting and individual regions. Propagate failed measurements."""
    with _kernel._occt_errors("difference_failed"):
        material = {"added": _pieces(after, before), "removed": _pieces(before, after)}
        added = math.fsum(p["volume_mm3"] for p in material["added"])
        removed = math.fsum(p["volume_mm3"] for p in material["removed"])
        delta = new_volume - old_volume
        # A lost pair of equally sized regions can leave the net change correct.
        # Validate each partition against the intersection and its original solid.
        common = math.fsum(
            _kernel.volume(s) for s in _kernel._solids(_kernel._boolean("common", before, after))
        )
        tolerance = 1e-8 * max(old_volume, new_volume)
        if (
            abs(added + common - new_volume) > tolerance
            or abs(removed + common - old_volume) > tolerance
            or abs(added - removed - delta) > tolerance
        ):
            raise KernelError("inconsistent_difference", "Material changes disagree with volumes")
        volumes = {
            "before": old_volume,
            "after": new_volume,
            "delta": delta,
            "added": added,
            "removed": removed,
        }
        return volumes, material
