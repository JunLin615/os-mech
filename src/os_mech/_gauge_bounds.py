"""Conservative broad-phase boxes on placed BReps, including their native tolerances."""

import math

from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

from ._kernel import _occt_errors
from .engine import CONTACT_GUARD_MM


def padded_box(shape, noise):
    """Return outward-rounded XYZ limits, or no usable separation certificate."""
    with _occt_errors("bounds_failed"):
        box = Bnd_Box()
        BRepBndLib.Add_s(shape, box, useTriangulation=False)
        if box.IsVoid() or box.IsOpen():
            return None
        low, high = box.CornerMin().Coord(), box.CornerMax().Coord()
    extent = max(1.0, *map(abs, low), *map(abs, high))
    pad = noise + 2 * CONTACT_GUARD_MM + 64 * math.ulp(extent)
    limits = []
    for a, b in zip(low, high, strict=True):
        lo = math.nextafter(a - pad, -math.inf)
        hi = math.nextafter(b + pad, math.inf)
        if a > b or not (math.isfinite(lo) and math.isfinite(hi)):
            return None
        limits.append((lo, hi))
    return limits
