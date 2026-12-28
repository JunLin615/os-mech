"""Private BRep queries on the actual faces of a built shape."""

import math
from copy import deepcopy
from functools import cached_property

from OCP.Bnd import Bnd_Box
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.ElSLib import ElSLib
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Pnt, gp_Pnt2d
from OCP.TopAbs import TopAbs_FACE, TopAbs_FORWARD, TopAbs_IN, TopAbs_OUT, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Face, TopoDS_Shape

from ._kernel import _occt_errors
from ._quadrature import face_properties
from .errors import KernelError
from .frames import _dot, _unit
from .interfaces import BIND_MM, matches


def _finite(*values: float) -> None:
    if not all(map(math.isfinite, values)):
        raise KernelError("surface_failed", "Non-finite surface measurement")


def bounds(shape: TopoDS_Shape) -> dict:
    """Tight world bounds from geometry, independent of any existing triangulation."""
    with _occt_errors("bounds_failed"):
        box = Bnd_Box()
        BRepBndLib.AddOptimal_s(shape, box, useTriangulation=False, useShapeTolerance=False)
        if box.IsVoid() or box.IsOpen():
            raise KernelError("bounds_failed", "Expected a nonempty bounded shape")
        low, high = box.CornerMin().Coord(), box.CornerMax().Coord()
        _finite(*low, *high)
        return {"min": list(low), "max": list(high)}


def _support(face: TopoDS_Face) -> dict:
    surface = BRepAdaptor_Surface(face)
    kind = surface.GetType()
    if kind not in (GeomAbs_Plane, GeomAbs_Cylinder):
        return {"type": kind.name.removeprefix("GeomAbs_").lower()}

    if face.Orientation() not in (TopAbs_FORWARD, TopAbs_REVERSED):
        raise KernelError("surface_failed", "Expected an oriented boundary face")
    geometry = surface.Plane() if kind == GeomAbs_Plane else surface.Cylinder()
    # Parametric handedness and face orientation can *both* flip the normal.
    # A revolved inner wall, for example, can be indirect and forward.
    direct = geometry.Position().Direct() == (face.Orientation() == TopAbs_FORWARD)
    point = list(geometry.Location().Coord())
    axis = list(geometry.Axis().Direction().Coord())
    _finite(*point, *axis)
    if kind == GeomAbs_Plane:
        return {"type": "plane", "normal": axis if direct else [-v for v in axis], "point": point}
    radius = geometry.Radius()
    _finite(radius)
    if radius <= 0:
        raise KernelError("surface_failed", "Invalid cylinder radius")
    return {
        "type": "cylinder",
        "point": point,
        "axis": axis,
        "radius": radius,
        "side": "outer" if direct else "inner",
    }


class _Face:
    """Keep the native face for trimmed measurements throughout a single query."""

    def __init__(self, face: TopoDS_Face):
        self.native = face
        self.support = _support(face)

    @cached_property
    def info(self) -> dict:
        with _occt_errors("surface_failed"):
            area, point = face_properties(self.native)
            centre = list(point.Coord())
            _finite(area, *centre)
            if area <= 0:
                raise KernelError("surface_failed", "Expected a positive face area")
            return {
                **self.support,
                "area_mm2": area,
                "centroid_mm": centre,
                "bounds_mm": bounds(self.native),
            }

    def point_distances(self, points: list) -> list[float]:
        """Minimum Euclidean distances to the trimmed face, including its boundary."""
        distances = []
        with _occt_errors("surface_failed"):
            for point in points:
                vertex = BRepBuilderAPI_MakeVertex(gp_Pnt(*point)).Vertex()
                query = BRepExtrema_DistShapeShape(vertex, self.native)
                if not query.IsDone() or not query.NbSolution() or query.InnerSolution():
                    raise KernelError("surface_failed", "Could not establish point distance")
                distance = query.Value()
                _finite(distance)
                if distance < 0:
                    raise KernelError("surface_failed", "Invalid point distance")
                distances.append(distance)
        return distances

    def measure_trim(self, selector: dict) -> dict:
        """Measure a requested qualifier on the actual trim in part coordinates."""
        with _occt_errors("datum_trim_failed"):
            surface = BRepAdaptor_Surface(self.native)
            row = {"bounds_mm": self.info["bounds_mm"]}
            if "interior_point_mm" in selector:
                plane = surface.Plane()
                point = gp_Pnt(*selector["interior_point_mm"])
                distance = plane.Distance(point)
                _finite(distance)
                uv = gp_Pnt2d(*ElSLib.Parameters_s(plane, point))
                state = BRepClass_FaceClassifier(self.native, uv, 1e-6).State()
                if distance <= BIND_MM and state not in (TopAbs_IN, TopAbs_OUT):
                    raise KernelError("datum_boundary", "Cannot establish strict trim interior")
                return {**row, "plane_distance_mm": distance, "interior": state == TopAbs_IN}

            # Cylinder V is length along the native axis. Project both ends
            # onto the directed selector, independent of seam and axis sense.
            axis = _unit(selector["axis"])
            a, b = self.support["point"], selector["point"]
            origin = _dot([x - y for x, y in zip(a, b, strict=True)], axis)
            scale = _dot(self.support["axis"], axis)
            ends = (surface.FirstVParameter(), surface.LastVParameter())
            span = sorted(origin + v * scale for v in ends)
            _finite(*span)
            if span[0] >= span[1] or 64 * max(map(math.ulp, (*a, *b, *ends, *span))) > BIND_MM:
                raise KernelError("datum_precision", "Cannot determine axial trim limits")
            return {**row, "axial_span_mm": span}


class Catalog:
    """Collect analytic supports once and measure face properties on demand."""

    def __init__(self, shape: TopoDS_Shape):
        self._shape = shape
        self._faces = []
        with _occt_errors("surface_failed"):
            explorer = TopExp_Explorer(shape, TopAbs_FACE)
            while explorer.More():
                self._faces.append(_Face(TopoDS.Face(explorer.Current())))
                explorer.Next()
            if not self._faces:
                raise KernelError("surface_failed", "Expected a shape with boundary faces")

    def matching(self, selector: dict) -> list[_Face]:
        return [face for face in self._faces if matches(face.support, selector)]

    def describe(self) -> dict:
        return {
            "bounds_mm": bounds(self._shape),
            "faces": [deepcopy(face.info) for face in self._faces],
        }


def select(shape: TopoDS_Shape, selector: dict) -> list[TopoDS_Face]:
    """All matches for a resolved selector. A caller needing one must check uniqueness."""
    return [face.native for face in Catalog(shape).matching(selector)]


def describe(shape: TopoDS_Shape) -> dict:
    """Return plain geometry evidence for the final shape."""
    return Catalog(shape).describe()
