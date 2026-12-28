"""Boundary topology and straight stock intervals. Never infer global thickness from samples."""

import math
from itertools import chain, product

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepClass3d import BRepClass3d
from OCP.collections import IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher
from OCP.gp import gp_Trsf, gp_Vec
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SHELL
from OCP.TopExp import TopExp
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

from ._kernel import _occt_errors
from ._quadrature import length as curve_length
from ._section import _check_resolution, probe
from ._surfaces import _Face, bounds
from ._wall_targets import web_probes
from .engine import CONTACT_GUARD_MM as _GUARD
from .errors import KernelError


def _unique(shape, kind):
    indices = IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher()
    TopExp.MapShapes_s(shape, kind, indices)
    for i in range(1, indices.Extent() + 1):
        yield indices.FindKey(i)


def _shortfall(value, minimum):
    # Use the same capped round-off allowance as clearance checks. A translated
    # 0.2 mm line can be stored as the difference between 10.2 and 10.0.
    return minimum - value > min(1e-9, 1e-12 * minimum)


def topology(part, minimum):
    with _occt_errors("topology_failed"):
        outer = BRepClass3d.OuterShell_s(TopoDS.Solid(part._shape))
        if outer.IsNull():
            raise KernelError("no_outer_shell", "Cannot identify the exterior shell")
        voids = [
            bounds(shell) for shell in _unique(part._shape, TopAbs_SHELL) if not shell.IsSame(outer)
        ]
        shortest = None
        short = []
        for shape in _unique(part._shape, TopAbs_EDGE):
            edge = TopoDS.Edge(shape)
            if BRep_Tool.Degenerated_s(edge):
                continue
            length = curve_length(BRepAdaptor_Curve(edge))
            if not math.isfinite(length) or length <= 0:
                raise KernelError("invalid_edge", "Unexpected edge length")
            violates = _shortfall(length, minimum)
            if shortest is None or length < shortest["length_mm"] or violates:
                item = {"length_mm": length, "bounds_mm": bounds(edge)}
                if shortest is None or length < shortest["length_mm"]:
                    shortest = item
                if violates:
                    short.append(item)
        return {"cavities": voids, "shortest_edge": shortest, "short_edges": short}


def _directions(faces, box, grid):
    # A blind pocket's planar bottom leads directly to a useful witness even when
    # a uniform grid misses its footprint. Cylinder diameters probe narrow webs.
    for item in faces:
        face = item.info
        if face["type"] == "plane":
            yield face["centroid_mm"], face["normal"]
        if face["type"] == "cylinder":
            from .frames import _cross, _unit

            axis = face["axis"]
            basis = [0.0, 0.0, 0.0]
            basis[min(range(3), key=lambda i: abs(axis[i]))] = 1.0
            u = _unit(_cross(axis, basis))
            v = _unit(_cross(axis, u))
            dot = sum(
                (x - y) * z
                for x, y, z in zip(face["centroid_mm"], face["point"], axis, strict=True)
            )
            center = [c + dot * d for c, d in zip(face["point"], axis, strict=True)]
            for a, b in ((1, 0), (0, 1), (1, 1), (1, -1)):
                yield center, _unit(tuple(a * x + b * y for x, y in zip(u, v, strict=True)))
    low, high = box["min"], box["max"]
    for i in range(3):
        j, k = (i + 1) % 3, (i + 2) % 3
        vector = [0.0, 0.0, 0.0]
        vector[i] = 1.0
        for a, b in product(range(grid), repeat=2):
            point = [(x + y) * 0.5 for x, y in zip(low, high, strict=True)]
            point[j] = low[j] + (high[j] - low[j]) * (a + 0.5) / grid
            point[k] = low[k] + (high[k] - low[k]) * (b + 0.5) / grid
            yield point, vector


def _full_probes(faces, box, grid):
    length = math.dist(box["min"], box["max"]) + 1.0
    for point, direction in _directions(faces, box, grid):
        a, b = (
            [p + d * length * sign for p, d in zip(point, direction, strict=True)]
            for sign in (-1, 1)
        )
        yield a, b, None


def _web_interval(shape, a, b, length, expected):
    # Near a limit, a remote world origin can cost more digits than the
    # comparison allowance. Translate a view of the solid, preserving the
    # original endpoint resolution check and returning world coordinates.
    _check_resolution(*a, *b, length)
    with _occt_errors("probe_failed"):
        move = gp_Trsf()
        move.SetTranslation(gp_Vec(*(-x for x in a)))
        local = shape.Moved(TopLoc_Location(move))
    end = [y - x for x, y in zip(a, b, strict=True)]
    intervals = probe(local, [0.0, 0.0, 0.0], end, length)
    if len(intervals) != 1:
        raise KernelError("ambiguous_web", "No single material interval joins the faces")
    span = intervals[0]
    for key, point in zip(("entry_mm", "exit_mm"), expected, strict=True):
        span[key] = [x + y for x, y in zip(a, span[key], strict=True)]
        if math.dist(span[key], point) > _GUARD:
            raise KernelError("ambiguous_web", "Material interval misses a target face")
    return intervals


def walls(part, minimum, grid, budget):
    box = bounds(part._shape)
    with _occt_errors("surface_failed"):
        faces = [_Face(TopoDS.Face(s)) for s in _unique(part._shape, TopAbs_FACE)]
        targets, exhausted = web_probes(faces, minimum, budget)
    errors = {}
    violations = []
    best = None
    seen = set()
    count = 0
    for a, b, expected in chain(targets, _full_probes(faces, box, grid)):
        key = tuple(sorted((tuple(a), tuple(b))))
        if key in seen:
            continue
        if len(seen) >= budget:
            exhausted = True
            break
        seen.add(key)
        span_length = math.dist(a, b)
        if not math.isfinite(span_length) or span_length <= 0:
            raise KernelError("unbounded_probe", "Screening line cannot be represented")
        try:
            if expected is None:
                intervals = probe(part._shape, a, b, span_length)
            else:
                intervals = _web_interval(part._shape, a, b, span_length, expected)
        except KernelError as exc:
            reason = exc.code
            errors[reason] = errors.get(reason, 0) + 1
            continue
        for span in intervals:
            count += 1
            if best is None or span["thickness_mm"] < best["thickness_mm"]:
                best = span
            if _shortfall(span["thickness_mm"], minimum):
                violations.append(span)
    status = "fail" if violations else ("unknown" if exhausted or not count or errors else "pass")
    return {
        "scope": "sampled_chords",
        "status": status,
        "minimum_mm": minimum,
        "lines": len(seen),
        "interval_count": count,
        "unresolved": errors,
        "truncated": exhausted,
        "thinnest": best,
        "violations": violations,
    }
