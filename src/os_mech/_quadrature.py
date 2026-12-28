"""Geometric measures independent of the speed of a spline parametrization.

The default BRepGProp rules can return convincing error estimates even on
a 10 mm straight edge whose NURBS weights concentrate its derivative near
one end. Use span-aware Gauss-Kronrod for volume and a bounded embedded
7/15 rule for spline lengths and trimmed surface moments.
"""

from __future__ import annotations

import math
from itertools import pairwise

from OCP.BRepAdaptor import BRepAdaptor_Curve2d, BRepAdaptor_Surface
from OCP.BRepGProp import BRepGProp
from OCP.GCPnts import GCPnts_AbscissaPoint
from OCP.GeomAbs import (
    GeomAbs_BezierCurve,
    GeomAbs_BezierSurface,
    GeomAbs_BSplineCurve,
    GeomAbs_BSplineSurface,
    GeomAbs_Line,
    GeomAbs_OffsetSurface,
    GeomAbs_Plane,
    GeomAbs_SurfaceOfExtrusion,
    GeomAbs_SurfaceOfRevolution,
)
from OCP.gp import gp_Pnt, gp_Pnt2d, gp_Vec, gp_Vec2d
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_FORWARD, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from .errors import KernelError

# Positive abscissae, Kronrod weights and embedded Gauss weights on [-1, 1].
_RULE = (
    (0.9914553711208126, 0.02293532201052922, 0.0),
    (0.9491079123427585, 0.06309209262997855, 0.1294849661688697),
    (0.8648644233597691, 0.1047900103222502, 0.0),
    (0.7415311855993945, 0.1406532597155259, 0.2797053914892766),
    (0.5860872354676911, 0.1690047266392679, 0.0),
    (0.4058451513773972, 0.1903505780647854, 0.3818300505051189),
    (0.2077849550078985, 0.2044329400752989, 0.0),
)
_SPLINE = (GeomAbs_BSplineCurve, GeomAbs_BezierCurve)


def _unresolved():
    return KernelError("integration_failed", "Could not resolve geometric measure within tolerance")


def _sum(rows):
    return tuple(math.fsum(column) for column in zip(*rows, strict=True))


class _Integral:
    """Share one evaluation budget across both coordinates and all trim edges."""

    def __init__(self):
        self.left = 500_000

    def span(self, fn, a, b, depth=0):
        self.left -= 15
        if self.left < 0:
            raise _unresolved()
        mid = (a + b) * 0.5
        half = (b - a) * 0.5
        centre = fn(mid)
        high = [0.2094821410847278 * x for x in centre]
        low = [0.4179591836734694 * x for x in centre]
        norm = list(map(abs, high))
        for node, wk, wg in _RULE:
            delta = node * half
            for sample in (fn(mid - delta), fn(mid + delta)):
                for i, x in enumerate(sample):
                    high[i] += wk * x
                    low[i] += wg * x
                    norm[i] += wk * abs(x)
        if all(
            math.isfinite(v) and abs((v - g) * half) <= 2e-11 + 2e-10 * abs(half) * scale
            for v, g, scale in zip(high, low, norm, strict=True)
        ):
            return tuple(v * half for v in high)
        if depth >= 40 or mid in (a, b):
            raise _unresolved()
        return _sum([self.span(fn, a, mid, depth + 1), self.span(fn, mid, b, depth + 1)])

    def integrate(self, fn, a, b, knots=()):
        inside = sorted(set(t for t in knots if min(a, b) < t < max(a, b)), reverse=b < a)
        return _sum(self.span(fn, x, y) for x, y in pairwise([a, *inside, b]))


def _knots(curve):
    if curve.GetType() != GeomAbs_BSplineCurve:
        return ()
    spline = curve.BSpline()
    return tuple(spline.Knot(i) for i in range(1, spline.NbKnots() + 1))


def length(curve) -> float:
    if curve.GetType() not in _SPLINE:
        return GCPnts_AbscissaPoint.Length_s(curve, 1e-9)

    def speed(t):
        vector = gp_Vec()
        curve.D1(t, gp_Pnt(), vector)
        return (vector.Magnitude(),)

    a, b = curve.FirstParameter(), curve.LastParameter()
    (value,) = _Integral().integrate(speed, a, b, _knots(curve))
    if value + 1e-8 < curve.Value(a).Distance(curve.Value(b)):
        raise _unresolved()
    return value


def _base(surface):
    while surface.GetType() == GeomAbs_OffsetSurface:
        surface = surface.BasisSurface()
    return surface


def _axes(surface):
    support = _base(surface)
    kind = support.GetType()
    if kind == GeomAbs_BSplineSurface:
        spline = support.BSpline()
        return (
            tuple(spline.UKnot(i) for i in range(1, spline.NbUKnots() + 1)),
            tuple(spline.VKnot(i) for i in range(1, spline.NbVKnots() + 1)),
        )
    if kind == GeomAbs_SurfaceOfExtrusion:
        return _knots(support.BasisCurve()), ()
    if kind == GeomAbs_SurfaceOfRevolution:
        return (), _knots(support.BasisCurve())
    return (), ()


def _edges(face):
    it = TopExp_Explorer(face, TopAbs_EDGE)
    while it.More():
        edge = TopoDS.Edge(it.Current())
        if edge.Orientation() in (TopAbs_FORWARD, TopAbs_REVERSED):
            yield (
                BRepAdaptor_Curve2d(edge, face),
                -1 if edge.Orientation() == TopAbs_REVERSED else 1,
            )
        it.Next()


def _adaptive(face):
    support = _base(BRepAdaptor_Surface(face))
    kind = support.GetType()
    if kind in (GeomAbs_BSplineSurface, GeomAbs_BezierSurface):
        return True
    if kind in (GeomAbs_SurfaceOfExtrusion, GeomAbs_SurfaceOfRevolution):
        if support.BasisCurve().GetType() in _SPLINE:
            return True
    return any(c.GetType() in _SPLINE for c, _ in _edges(face))


def _faces(shape):
    it = TopExp_Explorer(shape, TopAbs_FACE)
    while it.More():
        yield TopoDS.Face(it.Current().Oriented(TopAbs_FORWARD))
        it.Next()


def signed_volume(shape) -> float:
    props = GProp_GProps()
    if any(_adaptive(face) for face in _faces(shape)):
        err = BRepGProp.VolumePropertiesGK_s(
            shape, props, Eps=1e-9, OnlyClosed=True, IsUseSpan=True
        )
        if not 0 <= err <= 1e-6:
            raise _unresolved()
    else:
        BRepGProp.VolumeProperties_s(shape, props, Eps=1e-9, OnlyClosed=True)
    return props.Mass()


def _trim_moments(face):
    """Green's theorem on the oriented UV boundary, including holes and seams.

    Integrate dV/dt times the U primitive of (1, x, y, z) |Su x Sv|.
    Work about a local origin to avoid cancellation of large world offsets.
    On a plane this inner primitive is linear or quadratic and integrates
    exactly by the midpoint rule in the orthonormal surface basis.
    """
    surface = BRepAdaptor_Surface(face)
    plane = surface.GetType() == GeomAbs_Plane
    u0 = surface.FirstUParameter()
    v0 = surface.FirstVParameter()
    origin = surface.Value(
        (u0 + surface.LastUParameter()) * 0.5, (v0 + surface.LastVParameter()) * 0.5
    )
    xs, ys = _axes(surface)
    quadrature = _Integral()

    def moment(point, weight):
        x, y, z = gp_Vec(origin, point).Coord()
        return weight, weight * x, weight * y, weight * z

    def contribution(curve, sign):
        def sample(t):
            uv, velocity = gp_Pnt2d(), gp_Vec2d()
            curve.D1(t, uv, velocity)
            u, v = uv.Coord()
            dv = sign * velocity.Y()
            if not dv or u == u0:
                return (0.0,) * 4
            if plane:
                return moment(surface.Value((u + u0) * 0.5, v), (u - u0) * dv)

            def strip(x):
                point, du, dy = gp_Pnt(), gp_Vec(), gp_Vec()
                surface.D1(x, v, point, du, dy)
                return moment(point, du.Crossed(dy).Magnitude() * dv)

            return quadrature.integrate(strip, u0, u, xs)

        a, b = curve.FirstParameter(), curve.LastParameter()
        knots = _knots(curve)
        if ys:
            # For an isoparametric side, map the support's V breaks to t.
            p, q = curve.Value(a), curve.Value(b)
            if p.X() == q.X() and p.Y() != q.Y() and curve.GetType() == GeomAbs_Line:
                knots = [a + (y - p.Y()) * (b - a) / (q.Y() - p.Y()) for y in ys]
        return quadrature.integrate(sample, a, b, knots)

    area, *first = _sum(contribution(curve, sign) for curve, sign in _edges(face))
    if not math.isfinite(area) or area <= 0:
        raise _unresolved()
    centroid = origin.Translated(gp_Vec(*(v / area for v in first)))
    return area, centroid


def face_properties(face, *, strict=False):
    forward = TopoDS.Face(face.Oriented(TopAbs_FORWARD))
    if _adaptive(forward):
        return _trim_moments(forward)
    props = GProp_GProps()
    error = BRepGProp.SurfaceProperties_s(face, props, Eps=1e-9)
    if strict and not 0 <= error <= 1e-7:
        raise KernelError("area_unresolved", "Section area integration did not converge")
    return props.Mass(), props.CentreOfMass()


def area(shape):
    return math.fsum(face_properties(face)[0] for face in _faces(shape))
