"""Apply a resolved local-to-parent frame at the Open CASCADE boundary."""

from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.gp import gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf
from OCP.TopoDS import TopoDS_Shape

from .errors import KernelError
from .frames import Frame


def place(shape: TopoDS_Shape, frame: dict, *, history=None) -> TopoDS_Shape:
    """Place an independent copy, preserving the original for later operations."""
    from ._kernel import _occt_errors

    pose = Frame.from_dict(frame)
    with _occt_errors("placement_failed"):
        if shape.IsNull():
            raise KernelError("invalid_solid", "Cannot place a null shape")
        target = gp_Ax3(gp_Pnt(*pose.origin), gp_Dir(*pose.z), gp_Dir(*pose.x))
        transform = gp_Trsf()
        # Actively move the geometry from the default axes onto the workplane.
        transform.SetDisplacement(gp_Ax3(), target)
        builder = BRepBuilderAPI_Transform(shape, transform, theCopyGeom=True)
        if not builder.IsDone() or builder.Shape().IsNull():
            raise KernelError("placement_failed", "Could not apply rigid placement")
        if history is not None:
            history.append(builder)
        return builder.Shape()
