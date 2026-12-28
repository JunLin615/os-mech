"""Open CASCADE operations for straight translations of trimmed boundary faces."""

import math
from fractions import Fraction

from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepGProp import BRepGProp
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.ElSLib import ElSLib
from OCP.gp import gp_Pnt, gp_Vec
from OCP.GProp import GProp_GProps

from . import _kernel
from ._surfaces import Catalog, bounds
from .errors import KernelError
from .frames import _cross, _dot


def interior(face, inverse, stations):
    from ._references import _inside

    with _kernel._occt_errors("seat_trim_failed"):
        plane = BRepAdaptor_Surface(face.native).Plane()
        return [
            _inside(face.native, *ElSLib.Parameters_s(plane, gp_Pnt(*inverse.point(p))))
            for p in stations
        ]


def advances(support, offset):
    """Can this patch add occupied points on translating by offset?

    Use exact signs of the represented directions. In particular a cylinder
    with even a small transverse displacement cannot use the tangent shortcut.
    """
    kind = support["type"]
    if kind == "plane":
        return _dot(tuple(map(Fraction, support["normal"])), tuple(map(Fraction, offset))) > 0
    if kind == "cylinder":
        return any(_cross(tuple(map(Fraction, support["axis"])), tuple(map(Fraction, offset))))
    return True


def fronts(shape, offset, available):
    """Propose a cylindrical axis only when its full drift fits the gap budget.

    A scaled rotated direction can lose exact parallelism to its parent axis.
    For displacement d' parallel to the axis every x+s*d is within |d-d'|
    of x+s*d'. Reserve ulps for both rounding the projected vector used by
    the prism builder and measuring this drift. Use the unscaled axis to
    select the leading faces of the exactly parallel translation.
    """
    faces = Catalog(shape)._faces
    heading, sweep, drift = offset, offset, 0.0
    for face in faces:
        if face.support["type"] != "cylinder":
            continue
        if not advances(face.support, offset):
            heading, sweep, drift = offset, offset, 0.0
            break
        axis = face.support["axis"]
        multiple = _dot(axis, offset)
        projected = [v * multiple for v in axis]
        error = math.dist(offset, projected) + 8 * math.ulp(math.hypot(*offset))
        if multiple and error < available:
            heading = axis if multiple > 0 else [-v for v in axis]
            sweep = projected
            drift = available = error
    return (
        [
            (index, face, bounds(face.native))
            for index, face in enumerate(faces)
            if advances(face.support, heading)
        ],
        sweep,
        drift,
    )


def _candidate_points(prism, obstacle, measure):
    if not measure["interference_mm3"]:
        return [measure["nearest_mm"][0]]
    # The projected centre of each connected common lies inside its axial
    # extent. Its cross-section can suggest a good *sample* of the real pair.
    points = []
    for solid in _kernel._solids(_kernel._boolean("common", prism, obstacle)):
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(solid, props, Eps=1e-9, OnlyClosed=True)
        points.append(props.CentreOfMass().Coord())
    return points


def measure_prism(face, offset, obstacle, minimum):
    """Sweep one planar trim, holes included. Return candidate offsets for replay."""
    with _kernel._occt_errors("sweep_failed"):
        normal = face.support["normal"]
        height = _dot(normal, offset)
        if height <= 0 or not math.isfinite(height):
            raise KernelError("sweep_precision", "Could not resolve the normal displacement")
        builder = BRepPrimAPI_MakePrism(face.native, gp_Vec(*offset), True)
        if not builder.IsDone():
            raise KernelError("sweep_failed", "Could not sweep the trimmed face")
        (prism,) = _kernel._solids(builder.Shape())
        expected = face.info["area_mm2"] * height
        if not math.isclose(_kernel.volume(prism), expected, rel_tol=1e-8):
            raise KernelError("sweep_failed", "Prism did not preserve the trimmed area")
        measure = _kernel.measure(prism, obstacle)
        offsets = []
        if measure["interference_mm3"] or measure["gap_mm"] < minimum:
            for point in _candidate_points(prism, obstacle, measure):
                delta = [p - q for p, q in zip(point, face.support["point"], strict=True)]
                fraction = _dot(normal, delta) / height
                if 0 < fraction < 1:
                    offsets.append(fraction)
        return measure, offsets
