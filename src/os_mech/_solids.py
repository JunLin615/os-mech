"""Native construction and selection on explicit solid histories."""

from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone, BRepPrimAPI_MakeSphere
from OCP.collections import List_TopoDS_Shape
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf
from OCP.TopAbs import TopAbs_IN, TopAbs_ON

from ._kernel import _BOOLEAN, _solids
from ._placement import place
from .errors import KernelError


def many(mode, stock, tools):
    arguments, cutters = List_TopoDS_Shape(), List_TopoDS_Shape()
    arguments.Append(stock)
    for tool in tools:
        cutters.Append(tool)
    operation = _BOOLEAN[mode]()
    operation.SetNonDestructive(True)
    operation.SetArguments(arguments)
    operation.SetTools(cutters)
    operation.Build()
    if not operation.IsDone():
        raise KernelError("boolean_failed", f"Failed to {mode} tools")
    return operation.Shape()


def make(node, shapes):
    op = node["op"]
    if op == "sphere":
        return BRepPrimAPI_MakeSphere(gp_Pnt(*node["center"]), node["radius"]).Shape()
    if op == "cone":
        axis = gp_Ax2(gp_Pnt(*node["origin"]), gp_Dir(0, 0, 1))
        return BRepPrimAPI_MakeCone(axis, *node["radii"], node["height"]).Shape()
    stock = shapes[node["source"]]
    if op in ("mirror", "scale"):
        transform = gp_Trsf()
        if op == "mirror":
            transform.SetMirror(gp_Ax2(gp_Pnt(*node["point"]), gp_Dir(*node["normal"])))
        else:
            transform.SetScale(gp_Pnt(*node["center"]), node["factor"])
        builder = BRepBuilderAPI_Transform(stock, transform, theCopyGeom=True)
        if not builder.IsDone():
            raise KernelError("transform_failed", "Could not transform the solid")
        return builder.Shape()
    if op == "pattern":
        tools = [place(shapes[node["tool"]], frame) for frame in node["placements"]]
    else:
        tools = [shapes[x] for x in node["tools"]]
    result = many(node["mode"], stock, tools)
    if op != "fragment":
        return result
    point = gp_Pnt(*node["point"])
    matches = []
    for solid in _solids(result):
        state = BRepClass3d_SolidClassifier(solid, point, 1e-7).State()
        if state == TopAbs_ON:
            raise KernelError("fragment_boundary", "Selection must be strictly inside a body")
        if state == TopAbs_IN:
            matches.append(solid)
    if len(matches) != 1:
        raise KernelError("fragment_count", f"Expected one selected body, found {len(matches)}")
    return matches[0]
