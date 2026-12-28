"""Additional distance witnesses for analytic spherical faces."""

import math
from itertools import chain

from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepTools import BRepTools
from OCP.ElSLib import ElSLib
from OCP.GeomAbs import GeomAbs_Sphere
from OCP.gp import gp_Pnt2d, gp_Vec
from OCP.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_ON, TopAbs_OUT
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from .errors import KernelError


def _faces(shape):
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    while faces.More():
        yield TopoDS.Face(faces.Current())
        faces.Next()


def _spheres(shape):
    for face in _faces(shape):
        surface = BRepAdaptor_Surface(face, False)
        if surface.GetType() == GeomAbs_Sphere:
            yield face, surface.Sphere()


def _on_face(face, sphere, point):
    # Classifying a 3-D point projects it onto the trimmed patch, possibly
    # accepting a rim or the opposite hemisphere for a point cut away.
    # Classify the direction on the sphere itself, in this face's U period.
    u, v = ElSLib.Parameters_s(sphere, point)
    u0, u1, _, _ = BRepTools.UVBounds_s(face)
    mid = (u0 + u1) / 2
    u = mid + math.remainder(u - mid, math.tau)
    state = BRepClass_FaceClassifier(face, gp_Pnt2d(u, v), 1e-12).State()
    if state not in (TopAbs_IN, TopAbs_ON, TopAbs_OUT):
        raise KernelError("measurement_failed", "Unresolved spherical face trim")
    return state != TopAbs_OUT


def _radial(face, sphere, other, upper):
    # OCCT's face/face extrema can stop at a polar vertex. For an opposing
    # solid exterior to radius R, dist(center, solid) - R is a lower bound
    # for this face. It is attained only if the radial witness is on the
    # retained patch. The other witness comes from the actual finite solid.
    center, radius = sphere.Location(), sphere.Radius()
    if not math.isfinite(radius) or radius <= 0:
        raise KernelError("measurement_failed", "Invalid spherical support")
    vertex = BRepBuilderAPI_MakeVertex(center).Vertex()
    # A feature on the removed side of a hemisphere can be closest to the
    # center yet much farther from the retained material. When the global
    # lower bound is not tight, also project onto individual finite faces.
    for shape in chain((other,), _faces(other)):
        query = BRepExtrema_DistShapeShape(vertex, shape, 1e-12)
        if not query.IsDone() or not query.NbSolution():
            raise KernelError("measurement_failed", "Could not measure from sphere center")
        if query.InnerSolution():
            continue
        lower = math.inf
        for i in range(1, query.NbSolution() + 1):
            target = query.PointOnShape2(i)
            length = math.dist(center.Coord(), target.Coord())
            if not math.isfinite(length):
                raise KernelError("measurement_failed", "Invalid sphere center distance")
            lower = min(lower, length - radius)
            # Contact may round length - radius a few ulps below zero.
            gap = abs(length - radius)
            if length == 0 or gap >= upper:
                continue
            p = center.Translated(gp_Vec(center, target).Multiplied(radius / length))
            if not all(map(math.isfinite, p.Coord())):
                raise KernelError("measurement_failed", "Invalid spherical witness")
            if _on_face(face, sphere, p):
                upper = gap
                yield gap, [list(p.Coord()), list(target.Coord())]
        if shape is other and lower >= upper:
            return


def refine_distance(left, right, gap, points):
    """Only tighten the native distance with a closer pair of material points."""
    for source, other, reverse in ((left, right, False), (right, left, True)):
        for face, sphere in _spheres(source):
            for candidate, pair in _radial(face, sphere, other, gap):
                gap, points = candidate, pair[::-1] if reverse else pair
    return gap, points
