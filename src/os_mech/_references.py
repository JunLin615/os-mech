"""Private analytic geometry and adjacency shared by references and recognition."""

import hashlib
import math
from io import BytesIO

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepTools import BRepTools
from OCP.collections import IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher as ShapeMap
from OCP.GCPnts import GCPnts_AbscissaPoint
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Line
from OCP.gp import gp_Dir, gp_Lin, gp_Pnt
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.IntCurveSurface import IntCurveSurface_Tangent
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_OUT
from OCP.TopoDS import TopoDS
from OCP.TopTools import TopTools_FormatVersion_VERSION_3

from . import _surfaces
from ._finishing import _unique
from ._kernel import _occt_errors
from .errors import KernelError
from .frames import Frame, _cross, _dot, _unit

EPS = 1e-6
ANGLE = 1e-8


def difference(a, b):
    return [x - y for x, y in zip(a, b, strict=True)]


def offset(a, d, t):
    return [x + t * v for x, v in zip(a, d, strict=True)]


def _canonical(direction):
    # The STEP seam and the underlying parameter orientation are arbitrary.
    sign = next(1 if x > 0 else -1 for x in direction if abs(x) > ANGLE)
    return [sign * v or 0.0 for v in direction]


def frame(origin, axis):
    seed = (1, 0, 0) if abs(axis[0]) < 0.99 else (0, 1, 0)
    return Frame(origin, _unit(_cross(_cross(axis, seed), axis)), axis).to_dict()


def coaxial(a, b) -> bool:
    return (
        math.hypot(*_cross(a["axis"], b["axis"])) <= ANGLE
        and math.hypot(*_cross(a["axis"], difference(b["start_mm"], a["start_mm"]))) <= EPS
    )


def _fingerprint(shape) -> str:
    # Unsupported analytic types may be followed only by exact trimmed geometry.
    stream = BytesIO()
    BRepTools.Write_s(shape, stream, False, False, TopTools_FormatVersion_VERSION_3)
    return hashlib.sha256(stream.getvalue()).hexdigest()


def _plane_witnesses(face, surface, centroid):
    # A centroid can lie inside a bore. Retain an actual material witness when found.
    def interior(point):
        return BRepClass_FaceClassifier(face, gp_Pnt(*point), EPS).State() == TopAbs_IN

    points = [centroid] if interior(centroid) else []
    u0, u1 = surface.FirstUParameter(), surface.LastUParameter()
    v0, v1 = surface.FirstVParameter(), surface.LastVParameter()
    for u in (0.125, 0.5, 0.875):
        for v in (0.125, 0.5, 0.875):
            point = list(surface.Value(u0 + u * (u1 - u0), v0 + v * (v1 - v0)).Coord())
            if point not in points and interior(point):
                points.append(point)
    return points


def _span(start, end, axis):
    return {
        "start_mm": list(start),
        "end_mm": list(end),
        "length_mm": math.dist(start, end),
        "axis": list(axis),
        "frame": frame(start, axis),
    }


def _radial(point, origin, axis):
    delta = difference(point, origin)
    return list(_unit(offset(delta, axis, -_dot(delta, axis))))


def _face(face):
    info = _surfaces._Face(face).info
    surface = BRepAdaptor_Surface(face)
    kind = info["type"]
    if kind == "plane":
        info.pop("point")
        points = _plane_witnesses(face, surface, info["centroid_mm"])
        info["witness_mm"] = points[0] if points else None
        info["interior_mm"] = points
        info["frame"] = frame(info["centroid_mm"], info["normal"])
    elif kind == "cylinder":
        axis = _canonical(info["axis"])
        point = info.pop("point")
        # V is length along the underlying cylinder axis, independent of
        # which direction we selected as the canonical z direction.
        ends = [
            offset(point, info["axis"], v)
            for v in (surface.FirstVParameter(), surface.LastVParameter())
        ]
        start, end = sorted(ends, key=lambda p: _dot(p, axis))
        info.update(_span(start, end, axis))
        info["radius_mm"] = info.pop("radius")
        info["sweep_rad"] = surface.LastUParameter() - surface.FirstUParameter()
        u = (surface.FirstUParameter() + surface.LastUParameter()) / 2
        info["mid_radial"] = _radial(surface.Value(u, 0).Coord(), point, axis)
    else:
        info["geometry_sha256"] = _fingerprint(face)
    return info


def _edge(edge, neighbors):
    curve = BRepAdaptor_Curve(edge)
    kind = curve.GetType()
    low, high = curve.FirstParameter(), curve.LastParameter()
    a, b = [list(curve.Value(t).Coord()) for t in (low, high)]
    midpoint = list(curve.Value(low / 2 + high / 2).Coord())
    result = {
        "type": kind.name.removeprefix("GeomAbs_").lower(),
        "length_mm": GCPnts_AbscissaPoint.Length_s(curve, 1e-9),
        "start_mm": a,
        "end_mm": b,
        "witness_mm": midpoint,
        "bounds_mm": _surfaces.bounds(edge),
        "neighbors": sorted(f.get("side", f["type"]) for f in neighbors),
    }
    if kind == GeomAbs_Line:
        axis = _canonical(curve.Line().Direction().Coord())
        start, end = sorted((a, b), key=lambda p: _dot(axis, p))
        result.update(_span(start, end, axis))
    elif kind == GeomAbs_Circle:
        circle = curve.Circle()
        axis = _canonical(circle.Axis().Direction().Coord())
        center = list(circle.Location().Coord())
        # Both circular boundaries of a shoulder are inner-wall rims.
        # Their incident cylinders, however, extend to opposite sides.
        rims = []
        for face in neighbors:
            if face["type"] == "cylinder" and math.hypot(*_cross(face["axis"], axis)) <= ANGLE:
                sign = _dot(axis, difference(face["centroid_mm"], center))
                rims.append(face["side"] + ("+" if sign > 0 else "-"))
        result.update(
            center_mm=center,
            axis=axis,
            radius_mm=circle.Radius(),
            sweep_rad=high - low,
            frame=frame(center, axis),
            rims=sorted(rims),
            mid_radial=_radial(midpoint, center, axis),
        )
    else:
        result["geometry_sha256"] = _fingerprint(edge)
    return result


def _components(indices, faces, adjacent):
    """Connect cylindrical patches only along real seams on the same wall."""
    work = set(indices)
    while work:
        first = min(work)
        base = faces[first]
        group = {first}
        active = [first]
        work.remove(first)
        while active:
            index = active.pop()
            for j in adjacent[index] & work:
                item = faces[j]
                if (
                    item["side"] == base["side"]
                    and abs(base["radius_mm"] - item["radius_mm"]) <= EPS
                    and math.dist(item["start_mm"], base["start_mm"]) <= EPS
                    and math.dist(item["end_mm"], base["end_mm"]) <= EPS
                    and coaxial(base, item)
                ):
                    group.add(j)
                    work.remove(j)
                    active.append(j)
        yield sorted(group)


def _segments(faces, adjacent):
    regular = []
    for i, face in enumerate(faces):
        if face["type"] != "cylinder" or face["length_mm"] <= EPS:
            continue
        # Reject interrupted walls, e.g. a radial drilling or a slanted end.
        expected = face["length_mm"] * face["radius_mm"] * face["sweep_rad"]
        if math.isclose(face["area_mm2"], expected, rel_tol=1e-8, abs_tol=EPS**2):
            regular.append(i)
    for members in _components(regular, faces, adjacent):
        base = faces[members[0]]
        sweep = math.fsum(faces[i]["sweep_rad"] for i in members)
        if not (
            math.isclose(sweep, math.tau, abs_tol=ANGLE)
            or math.isclose(sweep, math.pi, abs_tol=ANGLE)
        ):
            continue
        segment = {
            k: base[k]
            for k in ("side", "axis", "radius_mm", "start_mm", "end_mm", "length_mm", "frame")
        }
        segment.update(members=members, sweep_rad=sweep)
        if sweep < 1.5 * math.pi:
            # The centroid of an open half-cylinder points into its rounded cap.
            mass = math.fsum(faces[i]["area_mm2"] for i in members)
            center = [
                math.fsum(faces[i]["centroid_mm"][j] * faces[i]["area_mm2"] for i in members) / mass
                for j in range(3)
            ]
            axis_point = offset(base["start_mm"], base["axis"], base["length_mm"] / 2)
            segment["radial"] = list(_unit(difference(center, axis_point)))
        yield segment


def _access(shape, segment, reach):
    """Establish an empty center and report straight axial access in each direction."""
    axis = segment["axis"]
    half = segment["length_mm"] / 2
    center = gp_Pnt(*offset(segment["start_mm"], axis, half))
    if BRepClass3d_SolidClassifier(shape, center, EPS).State() != TopAbs_OUT:
        return None
    ray = IntCurvesFace_ShapeIntersector()
    ray.Load(shape, EPS)
    ray.Perform(gp_Lin(center, gp_Dir(*axis)), -reach, reach)
    if not ray.IsDone():
        raise KernelError("recognition_failed", "Could not inspect a cylindrical wall")
    ends = [True, True]
    for i in range(1, ray.NbPnt() + 1):
        t = ray.WParameter(i)
        if abs(t) < half - EPS:
            return None  # A coaxial island or end stop intrudes into the stage.
        index = int(t > 0)
        if ray.Transition(i) == IntCurveSurface_Tangent or ray.State(i) != TopAbs_IN:
            if ends[index]:
                ends[index] = None
        else:
            ends[index] = False
    access = "unknown" if None in ends else ("enclosed", "blind", "through")[sum(ends)]
    return {"access": access, "start_open": ends[0], "end_open": ends[1]}


def _axes(segments):
    groups = []
    for segment in segments:
        group = next((g for g in groups if coaxial(g[0], segment)), None)
        if group is None:
            groups.append([segment])
        else:
            group.append(segment)
    for group in groups:
        axis = group[0]["axis"]
        points = [item[k] for item in group for k in ("start_mm", "end_mm")]
        start, *_, end = sorted(points, key=lambda p: _dot(axis, p))
        yield {"type": "axis", **_span(start, end, axis)}


class Geometry:
    """One detached geometric inventory. Kernel indices never leave this query."""

    def __init__(self, shape):
        with _occt_errors("reference_failed"):
            self._collect(shape)

    def _collect(self, shape):
        topology = ShapeMap()
        incident = {}
        self.faces = []
        self._planes = {}
        for index, raw in enumerate(_unique(shape, TopAbs_FACE)):
            face = TopoDS.Face(raw)
            self.faces.append(_face(face))
            if self.faces[-1]["type"] == "plane":
                self._planes[id(self.faces[-1])] = face
            for edge in _unique(face, TopAbs_EDGE):
                if not BRep_Tool.Degenerated_s(TopoDS.Edge(edge)):
                    incident.setdefault(topology.Add(edge), []).append(index)
        self.edges = []
        self.adjacent = [set() for _ in self.faces]
        for number, ids in incident.items():
            edge = TopoDS.Edge(topology.FindKey(number))
            self.edges.append(_edge(edge, [self.faces[i] for i in ids]))
            for i in ids:
                self.adjacent[i].update(set(ids) - {i})
        for face, neighbors in zip(self.faces, self.adjacent, strict=True):
            face["neighbors"] = sorted(self.faces[j]["type"] for j in neighbors)

        segments = list(_segments(self.faces, self.adjacent))
        self.caps = [w for w in segments if "radial" in w and w["side"] == "inner"]
        self.walls = [w for w in segments if "radial" not in w]
        self.axes = list(_axes(self.walls))
        self.holes = []
        box = _surfaces.bounds(shape)
        reach = math.dist(box["min"], box["max"]) + 1
        for wall in self.walls:
            if wall["side"] == "inner" and (access := _access(shape, wall, reach)):
                wall["hole"] = len(self.holes)
                self.holes.append(
                    {
                        "type": "hole",
                        **{
                            k: wall[k]
                            for k in (
                                "axis",
                                "radius_mm",
                                "start_mm",
                                "end_mm",
                                "length_mm",
                                "frame",
                            )
                        },
                        **access,
                    }
                )

    def signatures(self):
        return {"face": self.faces, "edge": self.edges, "axis": self.axes, "hole": self.holes}

    def intersects_witnesses(self, candidate, points):
        """Confirm trim overlap rather than treating a bounding box as material."""
        face = self._planes[id(candidate)]
        with _occt_errors("reference_failed"):
            return any(
                BRepClass_FaceClassifier(face, gp_Pnt(*point), EPS).State() == TopAbs_IN
                for point in points
            )
