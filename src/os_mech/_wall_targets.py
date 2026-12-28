"""Propose short transverse probes on nearby, opposing trimmed faces."""

import math
from heapq import nsmallest
from itertools import islice
from operator import itemgetter

from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.ElSLib import ElSLib
from OCP.gp import gp_Pnt, gp_Pnt2d
from OCP.TopAbs import TopAbs_IN, TopAbs_ON

from ._references import difference, offset
from ._section import _seam
from .engine import CONTACT_GUARD_MM as _GUARD
from .frames import _cross, _dot, _unit


def _neighbors(faces, minimum):
    """Sweep along the main spread of the bores. Charge even rejected pairs."""
    bores = [f for f in faces if f.support.get("side") == "inner"]
    if not bores:
        return

    def spread(i):
        coords = [f.info["centroid_mm"][i] for f in bores]
        return max(coords) - min(coords)

    axis = max(range(3), key=spread)
    events = []
    for i, face in enumerate(faces):
        if face.support["type"] not in ("plane", "cylinder"):
            continue
        box = face.info["bounds_mm"]
        reach = 0.0
        if face.support.get("side") == "inner":
            reach = max(minimum, face.support["radius"]) + _GUARD
        events.append((box["min"][axis] - reach, False, i))
        events.append((box["max"][axis] + reach, True, i))

    # Separate active sets avoid scanning unrelated plane/plane pairs. End
    # events expire a face without rescanning a potentially dense active set.
    active = {True: {}, False: {}}
    for _, end, i in sorted(events):
        face = faces[i]
        inner = face.support.get("side") == "inner"
        if end:
            del active[inner][i]
            continue
        for bore in active[True].values():
            yield bore, face
        if inner:
            for other in active[False].values():
                yield face, other
        active[inner][i] = face


def _on_face(face, point):
    # Classify the specified angle. A 3-D closest-point projection can select
    # the far side of a cylinder when its near side has been machined away.
    p = gp_Pnt(*point)
    surface = BRepAdaptor_Surface(face.native)
    if face.support["type"] == "cylinder":
        u, v = ElSLib.Parameters_s(surface.Cylinder(), p)
        mid = (surface.FirstUParameter() + surface.LastUParameter()) / 2
        u = mid + math.remainder(u - mid, math.tau)
    else:
        u, v = ElSLib.Parameters_s(surface.Plane(), p)
    state = BRepClass_FaceClassifier(face.native, gp_Pnt2d(u, v), _GUARD).State()
    return state == TopAbs_IN or (state == TopAbs_ON and _seam(face.native, p))


def _axial_span(face, origin, axis):
    """Cylinder V is distance along its native axis, possibly reversed."""
    surface = BRepAdaptor_Surface(face.native)
    support = face.support
    start = _dot(difference(support["point"], origin), axis)
    sign = _dot(support["axis"], axis)
    return sorted(start + sign * v for v in (surface.FirstVParameter(), surface.LastVParameter()))


def _target(bore, other, minimum):
    a, b = bore.support, other.support
    radius = min(a["radius"], b.get("radius", a["radius"]))
    reach = max(radius, minimum) + _GUARD
    first, second = bore.info["bounds_mm"], other.info["bounds_mm"]
    for i in range(3):
        if first["max"][i] + reach < second["min"][i] or second["max"][i] + reach < first["min"][i]:
            return None

    origin, axis = a["point"], a["axis"]
    delta = difference(b["point"], origin)
    if b["type"] == "plane":
        direction = b["normal"]
        if abs(_dot(axis, direction)) > 1e-10:
            return None
        gap = _dot(delta, direction) - a["radius"]
    else:
        if math.hypot(*_cross(axis, b["axis"])) > 1e-10:
            return None
        transverse = offset(delta, axis, -_dot(delta, axis))
        distance = math.hypot(*transverse)
        if distance <= _GUARD:  # Concentric walls already have diameter samples.
            return None
        if b["side"] == "inner":
            direction = _unit(transverse)
            gap = distance - a["radius"] - b["radius"]
        else:  # Eccentric bore inside a cylindrical exterior.
            direction = _unit([-x for x in transverse])
            gap = b["radius"] - distance - a["radius"]
    if not 0 < gap <= reach:
        return None

    entry = offset(origin, direction, a["radius"])
    exit_ = offset(entry, direction, gap)
    low, high = _axial_span(bore, origin, axis)
    if b["type"] == "cylinder":
        lo, hi = _axial_span(other, origin, axis)
        low, high = max(low, lo), min(high, hi)
    else:
        # Clip the generator on the planar support to its finite world box.
        for i, d in enumerate(axis):
            if abs(d) > 1e-10:
                lo, hi = sorted((second[key][i] - exit_[i]) / d for key in ("min", "max"))
                low, high = max(low, lo), min(high, hi)
    if high <= low:
        return None
    # Bounds alone do not prove that the facing portions survived trimming.
    for fraction in (0.5, 0.25, 0.75):
        t = low + fraction * (high - low)
        p, q = offset(entry, axis, t), offset(exit_, axis, t)
        if _on_face(bore, p) and _on_face(other, q):
            # Stay just inside the voids. Extending across the entire part can
            # clip unrelated fillets or touch a third bore tangentially.
            pad = min(radius / 2, 32 * _GUARD)
            return gap, (offset(p, direction, -pad), offset(q, direction, pad), (p, q))
    return None


def web_probes(faces, minimum, budget):
    """Bound even the dense-case broad phase. Only a real probe can measure a wall."""
    pairs = _neighbors(faces, minimum)
    candidates = (
        candidate
        for a, b in islice(pairs, 32 * budget)
        if (candidate := _target(a, b, minimum)) is not None
    )
    nearest = nsmallest(budget + 1, candidates, key=itemgetter(0))
    truncated = len(nearest) > budget or next(pairs, None) is not None
    return [segment for _, segment in nearest[:budget]], truncated
