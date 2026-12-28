"""Private BRep queries on the actual faces of a built shape."""

import math
from copy import deepcopy
from functools import cached_property

from OCP.Bnd import Bnd_Box
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeVertex
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.ElSLib import ElSLib
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Ax3, gp_Dir, gp_Pln, gp_Pnt, gp_Pnt2d, gp_Trsf
from OCP.TopAbs import TopAbs_FACE, TopAbs_FORWARD, TopAbs_IN, TopAbs_OUT, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Face, TopoDS_Shape

from ._kernel import _occt_errors
from ._quadrature import face_properties
from .errors import KernelError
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


def _axial_span(native, selector, world_box):
    """Bound the actual trim along the requested axis and witness both extremes."""
    # A cylinder's UV rectangle can substantially overrun an oblique end cut.
    # Move the native trim into the selector frame before taking tight bounds.
    origin = selector["point"]
    transform = gp_Trsf()
    transform.SetTransformation(gp_Ax3(gp_Pnt(*origin), gp_Dir(*selector["axis"])))
    face = native.Moved(TopLoc_Location(transform))
    box = bounds(face)
    low, high = box["min"], box["max"]
    scale = (*origin, *world_box["min"], *world_box["max"], *low, *high)
    if 64 * max(map(math.ulp, scale)) > BIND_MM:
        raise KernelError("datum_precision", "Cannot distinguish axial trim limits")

    # A box only encloses the trim. Confirm each end with a closest point
    # on the face from a parallel probe plane one millimetre beyond the box.
    span, witnesses = [], []
    to_part = transform.Inverted()
    for limit, sign in ((low[2], -1), (high[2], 1)):
        axes = gp_Ax3(gp_Pnt(0, 0, limit + sign), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0))
        probe = BRepBuilderAPI_MakeFace(
            gp_Pln(axes), low[0] - 1, high[0] + 1, low[1] - 1, high[1] + 1
        )
        query = BRepExtrema_DistShapeShape(face, probe.Face())
        if not query.IsDone() or not query.NbSolution() or query.InnerSolution():
            raise KernelError("datum_trim_failed", "Cannot witness axial trim limit")
        point = query.PointOnShape1(1)
        end = point.Z()
        witness = list(point.Transformed(to_part).Coord())
        _finite(end, query.Value(), *witness)
        if abs(end - limit) > BIND_MM or abs(query.Value() - 1) > BIND_MM:
            raise KernelError("datum_precision", "Axial trim limit is unconfirmed")
        span.append(end)
        witnesses.append(witness)
    if span[0] >= span[1]:
        raise KernelError("datum_precision", "Cannot determine axial trim limits")
    return {"axial_span_mm": span, "axial_endpoints_mm": witnesses}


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

    def _closest(self, point):
        vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
        query = BRepExtrema_DistShapeShape(vertex, self.native)
        if not query.IsDone() or not query.NbSolution() or query.InnerSolution():
            raise KernelError("surface_failed", "Could not establish point distance")
        distance = query.Value()
        closest = list(query.PointOnShape2(1).Coord())
        _finite(distance, *closest)
        if distance < 0:
            raise KernelError("surface_failed", "Invalid point distance")
        return distance, closest

    def point_distances(self, points: list) -> list[float]:
        """Minimum Euclidean distances to the trimmed face, including its boundary."""
        with _occt_errors("surface_failed"):
            return [self._closest(gp_Pnt(*point))[0] for point in points]

    def measure_trim(self, selector: dict) -> dict:
        """Measure a requested qualifier on the actual trim in part coordinates."""
        with _occt_errors("datum_trim_failed"):
            row = {"bounds_mm": self.info["bounds_mm"]}
            if "interior_point_mm" in selector:
                plane = BRepAdaptor_Surface(self.native).Plane()
                point = gp_Pnt(*selector["interior_point_mm"])
                distance = plane.Distance(point)
                _finite(distance)
                uv = gp_Pnt2d(*ElSLib.Parameters_s(plane, point))
                state = BRepClass_FaceClassifier(self.native, uv, 1e-6).State()
                if distance <= BIND_MM and state not in (TopAbs_IN, TopAbs_OUT):
                    raise KernelError("datum_boundary", "Cannot establish strict trim interior")
                if state == TopAbs_IN and distance <= BIND_MM:
                    # Keep the finite-face witness independent of the input
                    # pick. A stale interior flag cannot by itself select a face.
                    measured, nearest = self._closest(point)
                    if (
                        abs(measured - distance) > BIND_MM
                        or math.dist(point.Coord(), nearest) > 2 * BIND_MM
                    ):
                        raise KernelError(
                            "datum_trim_failed", "Trimmed and planar distances disagree"
                        )
                    row["closest_point_mm"] = nearest
                return {
                    **row,
                    "sample_point_mm": list(point.Coord()),
                    "plane_distance_mm": distance,
                    "interior": state == TopAbs_IN,
                }

            return {**row, **_axial_span(self.native, selector, row["bounds_mm"])}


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
