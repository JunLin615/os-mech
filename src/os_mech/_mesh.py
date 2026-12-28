"""Private OCCT tessellation and exact queries scoped to a single copied shape."""

import math
from collections import Counter
from itertools import combinations, pairwise

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape, BRepExtrema_IsInFace
from OCP.BRepLProp import BRepLProp_SLProps
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.gp import gp_Pnt, gp_Pnt2d, gp_Vec
from OCP.Precision import Precision
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_FORWARD, TopAbs_IN, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

from ._kernel import _occt_errors
from ._placement import place
from .errors import KernelError

_TOL = Precision.Confusion_s()


def _xyz(point) -> list[float]:
    coordinates = list(point.Coord())
    if not all(map(math.isfinite, coordinates)):
        raise KernelError("invalid_coordinate", "Expected finite coordinates")
    return coordinates


def _append_face(face, data):
    orientation = face.Orientation()
    if orientation not in (TopAbs_FORWARD, TopAbs_REVERSED):
        raise KernelError("mesh_failed", "Expected a directed boundary face")
    location = TopLoc_Location()
    mesh = BRep_Tool.Triangulation_s(face, location)
    if mesh is None or mesh.NbTriangles() == 0:
        raise KernelError("mesh_failed", "A boundary face has no triangulation")
    if not math.isfinite(mesh.Deflection()) or mesh.Deflection() < 0:
        raise KernelError("mesh_failed", "Invalid triangulation deflection")

    transform = location.Transformation()
    nodes = [mesh.Node(i).Transformed(transform) for i in range(1, mesh.NbNodes() + 1)]
    first_vertex = len(data["vertices_mm"])
    first_triangle = len(data["triangles"])
    face_id = len(data["faces"])
    data["vertices_mm"].extend(_xyz(p) for p in nodes)
    for i in range(1, mesh.NbTriangles() + 1):
        a, b, c = (index - 1 for index in mesh.Triangle(i).Get())
        if min(a, b, c) < 0 or max(a, b, c) >= len(nodes):
            raise KernelError("mesh_failed", "Triangle references a missing node")
        if orientation == TopAbs_REVERSED:
            b, c = c, b
        ab, ac = gp_Vec(nodes[a], nodes[b]), gp_Vec(nodes[a], nodes[c])
        area2 = ab.Crossed(ac).Magnitude()
        if not math.isfinite(area2):
            raise KernelError("mesh_failed", "Invalid triangle area")
        # OCCT can emit collapsed triangles at poles of a parametric surface.
        if area2 <= 16 * math.ulp(1.0) * max(ab.SquareMagnitude(), ac.SquareMagnitude()):
            continue
        data["triangles"].append([first_vertex + index for index in (a, b, c)])
        data["triangle_faces"].append(face_id)
    count = len(data["triangles"]) - first_triangle
    if not count:
        raise KernelError("mesh_failed", "A boundary face has only degenerate triangles")
    surface = BRepAdaptor_Surface(face).GetType().name.removeprefix("GeomAbs_").lower()
    data["faces"].append(
        {
            "type": surface,
            "first_vertex": first_vertex,
            "vertex_count": len(nodes),
            "first_triangle": first_triangle,
            "triangle_count": count,
            "omitted_degenerate": mesh.NbTriangles() - count,
            "estimated_deflection_mm": mesh.Deflection(),
        }
    )


def triangulate(shape, frame, *, deflection_mm, angle_deg):
    """Mesh only an independent geometry copy, using absolute deflection and serial OCCT."""
    with _occt_errors("mesh_failed"):
        copied = place(shape, frame)
        if copied.IsPartner(shape):
            raise KernelError("mesh_failed", "Could not isolate the shape for meshing")
        mesh = BRepMesh_IncrementalMesh(
            copied, deflection_mm, False, math.radians(angle_deg), False
        )
        if not mesh.IsDone() or mesh.GetStatusFlags():
            raise KernelError(
                "mesh_failed", f"Triangulation failed (flags {mesh.GetStatusFlags()})"
            )
        data = {"vertices_mm": [], "triangles": [], "triangle_faces": [], "faces": []}
        faces = []
        explorer = TopExp_Explorer(copied, TopAbs_FACE)
        while explorer.More():
            face = TopoDS.Face(explorer.Current())
            _append_face(face, data)
            faces.append(face)
            explorer.Next()
        if not faces:
            raise KernelError("mesh_failed", "Expected at least one boundary face")
        return data, faces


def _query(point, shape):
    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
    result = BRepExtrema_DistShapeShape(vertex, shape)
    if (
        not result.IsDone()
        or not result.NbSolution()
        or result.InnerSolution()
        or not math.isfinite(result.Value())
        or result.Value() < 0
    ):
        raise KernelError("projection_failed", "Could not establish the closest point")
    return result


def _boundary_edges(face, active):
    # A chord of a circular rim can lie strictly inside a planar cap. Match the
    # two consecutive polygon nodes to the real rim before projecting to the cap.
    if len(active) == 3:
        return
    location = TopLoc_Location()
    mesh = BRep_Tool.Triangulation_s(face, location)
    explorer = TopExp_Explorer(face, TopAbs_EDGE)
    while explorer.More():
        edge = TopoDS.Edge(explorer.Current())
        polygon = BRep_Tool.PolygonOnTriangulation_s(edge, mesh, location)
        if polygon is not None and not BRep_Tool.Degenerated_s(edge):
            nodes = (polygon.Node(i) for i in range(1, polygon.NbNodes() + 1))
            if any(active <= {a, b} for a, b in pairwise(nodes)):
                yield edge
        explorer.Next()


def _points(query):
    return [query.PointOnShape2(i) for i in range(1, query.NbSolution() + 1)]


def _at_mesh_boundary(item, face, support):
    """Distinguish a boundary from a two-sided diagonal when edge mapping is absent."""
    if len(support) == 3:
        return False
    first = face["first_triangle"]
    counts = Counter()
    for triangle in item["triangles"][first : first + face["triangle_count"]]:
        if support.issubset(triangle):
            for pair in combinations(triangle, 2):
                if support.issubset(pair):
                    counts[tuple(sorted(pair))] += 1
    return any(count != 2 for count in counts.values())


def _incident(faces, points):
    # Give boundary classification the uncertainty of the rounded world
    # point. Otherwise a point just within the trim guard can round outside.
    tolerances = [_TOL + 8 * max(map(math.ulp, point.Coord())) for point in points]
    return [
        i
        for i, face in enumerate(faces)
        if any(
            _query(point, face).Value() <= tol
            for point, tol in zip(points, tolerances, strict=True)
        )
    ]


def _unknown(reason, sample, points, candidates):
    unique = []
    for point in points:
        if all(point.Distance(other) > _TOL for other in unique):
            unique.append(point)
    return {
        "status": "unknown",
        "reason": reason,
        "point_mm": None,
        "normal": None,
        "distance_mm": min((sample.Distance(p) for p in unique), default=None),
        "candidate_faces": candidates,
        "candidate_points_mm": [_xyz(p) for p in unique],
    }


def _project(sample, faces, index, active, direction, mesh_boundary):
    face = faces[index]
    boundary = [p for edge in _boundary_edges(face, active) for p in _points(_query(sample, edge))]
    if boundary:
        return _unknown("face_boundary", sample, boundary, _incident(faces, boundary))
    if mesh_boundary:
        return _unknown("unresolved_boundary", sample, [], [index])

    query = _query(sample, face)
    points = _points(query)
    candidates = _incident(faces, points)
    if len(points) != 1:
        return _unknown("ambiguous_projection", sample, points, candidates)
    if index not in candidates:
        return _unknown("unresolved_projection", sample, points, candidates)
    if query.SupportTypeShape2(1) != BRepExtrema_IsInFace or candidates != [index]:
        return _unknown("face_boundary", sample, points, candidates)
    uv = query.ParOnFaceS2(1)
    if BRepClass_FaceClassifier(face, gp_Pnt2d(*uv), _TOL).State() != TopAbs_IN:
        return _unknown("face_boundary", sample, points, candidates)
    surface = BRepAdaptor_Surface(face)
    point = surface.Value(*uv)
    props = BRepLProp_SLProps(surface, *uv, 1, _TOL)
    if point.Distance(points[0]) > _TOL or not props.IsNormalDefined():
        return _unknown("unresolved_projection", sample, points, candidates)
    normal = props.Normal()
    if face.Orientation() == TopAbs_REVERSED:
        normal.Reverse()
    if direction.Dot(gp_Vec(normal)) <= 0:
        return _unknown("inconsistent_normal", sample, points, candidates)
    return {
        "status": "ok",
        "reason": "projected",
        "point_mm": _xyz(point),
        "distance_mm": sample.Distance(point),
        "normal": _xyz(normal),
        "candidate_faces": candidates,
    }


def project(item, faces, triangle, weights):
    """Use only the freshly generated triangle and its own native face table."""
    ids = item["triangles"][triangle]
    index = item["triangle_faces"][triangle]
    face = item["faces"][index]
    support = {node for node, w in zip(ids, weights, strict=True) if w > 1e-12}
    active = {node - face["first_vertex"] + 1 for node in support}
    mesh_boundary = _at_mesh_boundary(item, face, support)
    vertices = [item["vertices_mm"][i] for i in ids]
    # Interpolate offsets in the triangle's local coordinates. A weighted
    # sum of three huge world coordinates can move a pick across a trim edge.
    xyz = [
        math.fsum((a, (b - a) * weights[1], (c - a) * weights[2]))
        for a, b, c in zip(*vertices, strict=True)
    ]
    sample = gp_Pnt(*xyz)
    if any(8 * math.ulp(c) > _TOL for vertex in vertices for c in vertex):
        return {
            "mesh_point_mm": _xyz(sample),
            **_unknown("placement_precision", sample, [], [index]),
        }
    a, b, c = (gp_Pnt(*v) for v in vertices)
    direction = gp_Vec(a, b).Crossed(gp_Vec(a, c))
    try:
        with _occt_errors("projection_failed"):
            result = _project(sample, faces, index, active, direction, mesh_boundary)
    except KernelError as exc:
        result = _unknown("projection_failed", sample, [], [])
        result["error"] = {"code": exc.code, "message": str(exc)}
    return {"mesh_point_mm": _xyz(sample), **result}
