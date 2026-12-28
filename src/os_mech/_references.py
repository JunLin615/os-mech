"""Private analytic geometry and adjacency shared by references and recognition."""

import hashlib
import math
from io import BytesIO

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.BRepTools import BRepTools
from OCP.collections import IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher as ShapeMap
from OCP.ElSLib import ElSLib
from OCP.GCPnts import GCPnts_AbscissaPoint
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Line
from OCP.gp import gp_Ax2, gp_Dir, gp_Lin, gp_Pnt, gp_Pnt2d
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.IntCurveSurface import IntCurveSurface_Tangent
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_OUT
from OCP.TopoDS import TopoDS
from OCP.TopTools import TopTools_FormatVersion_VERSION_3

from . import _surfaces
from ._finishing import _unique
from ._kernel import _boolean, _occt_errors, _solids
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


def _inside(face, u, v):
    # UV bounds enclose the trims. Do not include a seam or a boundary-only contact.
    return BRepClass_FaceClassifier(face, gp_Pnt2d(u, v), EPS).State() == TopAbs_IN


def _witnesses(face, surface, info):
    """Store points on the *trimmed* source face in independent angular/axial strata."""
    cylinder = info["type"] == "cylinder"
    points = []
    if not cylinder:
        centroid = info["centroid_mm"]
        if _inside(face, *ElSLib.Parameters_s(surface.Plane(), gp_Pnt(*centroid))):
            points.append(centroid)
    u0, u1 = surface.FirstUParameter(), surface.LastUParameter()
    v0, v1 = surface.FirstVParameter(), surface.LastVParameter()
    us = (0.125, 0.375, 0.625, 0.875) if cylinder else (0.125, 0.5, 0.875)
    vs = (0.0625, 0.5, 0.9375) if cylinder else us
    for x in us:
        for y in vs:
            u, v = u0 + x * (u1 - u0), v0 + y * (v1 - v0)
            if _inside(face, u, v):
                point = list(surface.Value(u, v).Coord())
                if point not in points:
                    points.append(point)
    # A narrow annular planar seat may miss every regular sample.
    if not points and not cylinder:
        for t in (1 / 32, 1 / 512, 1 / 8192):
            u, v = (u0 + u1) / 2, v0 + t * (v1 - v0)
            if _inside(face, u, v):
                points.append(list(surface.Value(u, v).Coord()))
                break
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
        points = _witnesses(face, surface, info)
        info["witness_mm"] = points[0] if points else None
        info["interior_mm"] = points
        info["frame"] = frame(info["centroid_mm"], info["normal"])
    elif kind == "cylinder":
        info["interior_mm"] = _witnesses(face, surface, info)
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


def _regular_boundary(face, edges):
    """A complete cylindrical patch has axial generators and planar end arcs only."""
    if not edges:
        return False
    for edge in edges:
        if edge["type"] == "line":
            if math.hypot(*_cross(face["axis"], edge["axis"])) > ANGLE:
                return False
            radial = _radial(edge["witness_mm"], face["start_mm"], face["axis"])
            mid = face["mid_radial"]
            separation = math.atan2(math.hypot(*_cross(mid, radial)), _dot(mid, radial))
            if abs(separation - face["sweep_rad"] / 2) > ANGLE + EPS / face["radius_mm"]:
                return False
        elif edge["type"] == "circle":
            center = edge["center_mm"]
            if (
                math.hypot(*_cross(face["axis"], edge["axis"])) > ANGLE
                or abs(face["radius_mm"] - edge["radius_mm"]) > EPS
                or min(math.dist(center, face[key]) for key in ("start_mm", "end_mm")) > EPS
            ):
                return False
        else:
            return False
    return True


def _segments(faces, adjacent, boundaries):
    regular = []
    for i, face in enumerate(faces):
        if face["type"] != "cylinder" or face["length_mm"] <= EPS:
            continue
        # Area alone can miss a small cross-drilling in a much larger wall.
        if not _regular_boundary(face, boundaries[i]):
            continue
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
    """Require an empty cylindrical stage, then classify axial access in each direction."""
    axis = segment["axis"]
    half = segment["length_mm"] / 2
    center = gp_Pnt(*offset(segment["start_mm"], axis, half))
    if BRepClass3d_SolidClassifier(shape, center, EPS).State() != TopAbs_OUT:
        return None
    # A centerline can miss an eccentric post standing on the floor of a
    # circular pocket. In that case filling or resizing would affect the post.
    bore = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(*segment["start_mm"]), gp_Dir(*axis)),
        segment["radius_mm"],
        segment["length_mm"],
    ).Shape()
    if next(_solids(_boolean("common", shape, bore)), None) is not None:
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
        # Two blind drills can leave a web of stock on a common line. An
        # unrelated axis confined to that gap does not overlap either wall.
        intervals = sorted(
            sorted(_dot(difference(item[k], start), axis) for k in ("start_mm", "end_mm"))
            for item in group
        )
        spans = []
        for lo, hi in intervals:
            if spans and lo <= spans[-1][1] + EPS:
                spans[-1][1] = max(spans[-1][1], hi)
            else:
                spans.append([lo, hi])
        yield {"type": "axis", **_span(start, end, axis), "intervals_mm": spans}


class Geometry:
    """One detached geometric inventory. Kernel indices never leave this query."""

    def __init__(self, shape):
        with _occt_errors("reference_failed"):
            self._collect(shape)

    def _collect(self, shape):
        topology = ShapeMap()
        incident = {}
        self.faces = []
        self._trims = {}
        for index, raw in enumerate(_unique(shape, TopAbs_FACE)):
            face = TopoDS.Face(raw)
            self.faces.append(_face(face))
            if self.faces[-1]["type"] in ("plane", "cylinder"):
                self._trims[id(self.faces[-1])] = face
            for edge in _unique(face, TopAbs_EDGE):
                if not BRep_Tool.Degenerated_s(TopoDS.Edge(edge)):
                    incident.setdefault(topology.Add(edge), []).append(index)
        self.edges = []
        self.adjacent = [set() for _ in self.faces]
        boundaries = [[] for _ in self.faces]
        for number, ids in incident.items():
            edge = TopoDS.Edge(topology.FindKey(number))
            self.edges.append(_edge(edge, [self.faces[i] for i in ids]))
            for i in ids:
                self.adjacent[i].update(set(ids) - {i})
                boundaries[i].append(self.edges[-1])
        for face, neighbors in zip(self.faces, self.adjacent, strict=True):
            face["neighbors"] = sorted(self.faces[j]["type"] for j in neighbors)

        segments = list(_segments(self.faces, self.adjacent, boundaries))
        self.caps = [w for w in segments if "radial" in w and w["side"] == "inner"]
        self.walls = [w for w in segments if "radial" not in w]
        self.axes = list(_axes(self.walls))
        self.holes = []
        represented = set()
        box = _surfaces.bounds(shape)
        reach = math.dist(box["min"], box["max"]) + 1
        for wall in self.walls:
            if wall["side"] == "inner" and (access := _access(shape, wall, reach)):
                wall["hole"] = len(self.holes)
                represented.update(wall["members"])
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
        # Preserve conflicting evidence even if an interrupted cylinder did
        # not qualify for a hole entry. A surviving counterbore is not by
        # itself evidence that an old pilot hole should bind to that stage.
        self.other_inner_walls = [
            face
            for i, face in enumerate(self.faces)
            if face.get("side") == "inner" and i not in represented
        ]

    def signatures(self):
        return {"face": self.faces, "edge": self.edges, "axis": self.axes, "hole": self.holes}

    def intersects_witnesses(self, candidate, source, tolerance):
        """Project an old interior witness onto the new support and check its trim."""
        face = self._trims[id(candidate)]
        with _occt_errors("reference_failed"):
            surface = BRepAdaptor_Surface(face)
            points = source.get("interior_mm", ())
            if candidate["type"] == "plane":
                plane = surface.Plane()
                return any(
                    plane.Distance(point) <= max(tolerance, EPS)
                    and _inside(face, *ElSLib.Parameters_s(plane, point))
                    for point in (gp_Pnt(*xyz) for xyz in points)
                )
            cylinder = surface.Cylinder()
            middle = (surface.FirstUParameter() + surface.LastUParameter()) / 2
            for point in points:
                # Preserve angular direction and physical axial station when a
                # diameter changes. OCCT may move the seam between revisions.
                radial = _radial(point, source["start_mm"], source["axis"])
                station = offset(point, radial, -source["radius_mm"])
                depth = _dot(candidate["axis"], difference(station, candidate["start_mm"]))
                center = offset(candidate["start_mm"], candidate["axis"], depth)
                if math.dist(center, station) > max(tolerance, EPS):
                    continue
                radial = _unit(_cross(_cross(candidate["axis"], radial), candidate["axis"]))
                projected = offset(center, radial, candidate["radius_mm"])
                u, v = ElSLib.Parameters_s(cylinder, gp_Pnt(*projected))
                u = middle + math.remainder(u - middle, math.tau)
                if _inside(face, u, v):
                    return True
            return False
