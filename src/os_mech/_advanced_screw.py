"""Sweep a normal circular disk or an axial thread profile by one screw motion."""

import cmath
import math

from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace
from OCP.BRepGProp import BRepGProp
from OCP.GC import GC_MakeArcOfCircle
from OCP.GeomConvert import GeomConvert
from OCP.gp import gp_Pnt
from OCP.GProp import GProp_GProps

from . import _advanced as cad
from . import _forming, _surfaces
from .errors import KernelError

_DEGREE = 13
_SPANS_PER_PATCH = 8


def _motion(angle, rise, radius):
    # Endpoint Hermite interpolation of exp(i theta) through derivative 6 at
    # each end. Each coordinate error is bounded by R*(|h|/2)^14 / 14!.
    # The axial component is exactly linear in the same parameter.
    bound = 2 * (1e-9 * math.factorial(_DEGREE + 1) / radius) ** (1 / (_DEGREE + 1))
    count = math.ceil(abs(angle) / min(math.pi / 2, bound))
    if not 1 <= count <= 2048:
        raise KernelError("invalid_helix", "The sweep cannot meet its interpolation tolerance")
    h = angle / count
    controls = []
    for span in range(count):
        for j in range(_DEGREE + 1):
            if span and j == 0:
                continue
            # The last seven Bernstein coefficients are the initial ones in
            # reverse parameterization. Both halves use endpoint derivatives.
            if j <= _DEGREE // 2:
                a, delta, k = h * span, h, j
            else:
                a, delta, k = h * (span + 1), -h, _DEGREE - j
            w = cmath.exp(1j * a) * sum(
                (1j * delta) ** m / math.factorial(m) * math.comb(k, m) / math.comb(_DEGREE, m)
                for m in range(k + 1)
            )
            controls.append((w, rise * (span + j / _DEGREE) / count))
    return controls, count


def _spring(f, hand):
    r, wire = f["radius"], f["wire_radius"]
    slope = f["pitch"] / (math.tau * r)
    c = 1 / math.hypot(1, slope)

    def point(u, v):
        # x and (0,-hand*sin(lambda),cos(lambda)) span the normal plane.
        return r + wire * u, -hand * wire * slope * c * v, wire * c * v

    directions = [(1, 0), (0, 1), (-1, 0), (0, -1), (1, 0)]
    pieces = []
    for i in range(4):
        x, y = directions[i]
        a, b = directions[i + 1]
        pieces.append(
            ([point(x, y), point(x + a, y + b), point(a, b)], [1.0, math.sqrt(0.5), 1.0], 2, None)
        )
    length = math.hypot(math.tau * r, f["pitch"]) * f["turns"]
    return pieces, math.pi * wire**2 * length, r + wire


def _thread(f):
    boundary, section = _forming._section(f["profile"], revolve=True)
    box = _surfaces.bounds(boundary)
    if box["min"][0] <= cad.TOL or box["max"][2] - box["min"][2] + cad.TOL >= f["pitch"]:
        raise KernelError(
            "invalid_thread", "Need positive radius and an axial span below the pitch"
        )
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(section, props, Eps=1e-10)
    # In (radius, theta, z) the Jacobian of this screw is radius. Axial
    # advance does not add to the volume of a rotating meridional section.
    expected = props.Mass() * props.CentreOfMass().X() * math.tau * f["turns"]
    pieces = []
    for segment in _forming._segments(f["profile"], close=True):
        points = [(r, 0.0, z) for r, z in segment]
        if len(points) == 2:
            pieces.append((points, [1.0, 1.0], 1, None))
            continue
        arc = GC_MakeArcOfCircle(*(gp_Pnt(*pt) for pt in points)).Value()
        curve = GeomConvert.CurveToBSplineCurve_s(arc)
        poles = [curve.Pole(i).Coord() for i in range(1, curve.NbPoles() + 1)]
        weights = [curve.Weight(i) for i in range(1, curve.NbPoles() + 1)]
        knots = [
            curve.Knot(i)
            for i in range(1, curve.NbKnots() + 1)
            for _ in range(curve.Multiplicity(i))
        ]
        pieces.append((poles, weights, curve.Degree(), knots))
    return pieces, expected, box["max"][0]


def screw(f):
    hand = 1 if f["hand"] == "right" else -1
    if f["op"] == "helix":
        pieces, expected, radius = _spring(f, hand)
    else:
        pieces, expected, radius = _thread(f)
    motion, count = _motion(hand * math.tau * f["turns"], f["pitch"] * f["turns"], radius)
    caps = [[], []]
    faces = []
    for poles, weights, degree, u_knots in pieces:
        # Short native surfaces keep OCCT's intersection search local even
        # for long coils. Merely trimming one long surface does not do this.
        for start in range(0, count, _SPANS_PER_PATCH):
            end = min(count, start + _SPANS_PER_PATCH)
            spans = end - start
            controls = motion[start * _DEGREE : end * _DEGREE + 1]
            grid = []
            for x, y, z in poles:
                row = []
                for w, dz in controls:
                    xy = complex(x, y) * w
                    row.append((xy.real, xy.imag, z + dz))
                grid.append(row)
            net = [[w] * len(controls) for w in weights]
            knots = (
                [0.0]
                + [float(i) for i in range(spans + 1) for _ in range(_DEGREE)]
                + [float(spans)]
            )
            s = cad.surface(grid, net, degree, _DEGREE, u_knots, knots)
            # The Hermite pieces already agree through derivative six.
            # Express that continuity in the knot vector within 1 nm / 1000.
            for index in range(2, spans + 1):
                if not s.RemoveVKnot(index, _DEGREE - 6, 1e-9):
                    raise KernelError(
                        "screw_failed", "Could not retain C6 continuity at the requested tolerance"
                    )
            faces.append(cad.face(BRepBuilderAPI_MakeFace(s, cad.TOL)))
            if start == 0:
                caps[0].append(BRepBuilderAPI_MakeEdge(s.VIso(0.0)).Edge())
            if end == count:
                caps[1].append(BRepBuilderAPI_MakeEdge(s.VIso(float(spans))).Edge())
    for cap in caps:
        faces.append(cad.face(BRepBuilderAPI_MakeFace(cad.wire(cap), True)))
    return cad.check_volume(cad.sew(faces), expected, "screw_failed")
