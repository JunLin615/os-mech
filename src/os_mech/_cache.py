"""Private copy boundary for in-memory feature geometry."""

from OCP.BRepBuilderAPI import BRepBuilderAPI, BRepBuilderAPI_Copy
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepLib import BRepLib
from OCP.Precision import Precision
from OCP.TopoDS import TopoDS_Shape

from ._kernel import _occt_errors
from .errors import KernelError


def precision() -> dict:
    """Include the native precision settings in the geometry namespace."""
    return {
        "builder_mm": BRepBuilderAPI.Precision_s(),
        "brep_mm": BRepLib.Precision_s(),
        "angular_rad": Precision.Angular_s(),
        "confusion_mm": Precision.Confusion_s(),
        "approximation_mm": Precision.Approximation_s(),
        "intersection_mm": Precision.Intersection_s(),
    }


def copy_shape(shape: TopoDS_Shape, feature: str) -> TopoDS_Shape:
    """Detach topology and geometry before handing a shape to another operation."""
    with _occt_errors("cache_copy_failed", feature):
        builder = BRepBuilderAPI_Copy(shape, copyGeom=True, copyMesh=False)
        if not builder.IsDone():
            raise KernelError("cache_copy_failed", "Could not copy the feature")
        clone = builder.Shape()
        if clone.IsNull() or clone.IsSame(shape) or not BRepCheck_Analyzer(clone).IsValid():
            raise KernelError("cache_copy_failed", "Expected a valid independent feature copy")
        return clone
