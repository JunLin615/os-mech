"""Write one posed assembly as a STEP product with named occurrences."""

from __future__ import annotations

from io import BytesIO
from typing import TYPE_CHECKING

from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.gp import gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf
from OCP.IFSelect import IFSelect_RetDone
from OCP.Message import Message_Messenger
from OCP.StepBasic import StepBasic_Product
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.StepRepr import StepRepr_NextAssemblyUsageOccurrence
from OCP.TCollection import TCollection_ExtendedString, TCollection_HAsciiString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Shape
from OCP.XCAFDoc import XCAFDoc_DocumentTool

from ._kernel import _occt_errors
from .errors import KernelError
from .exchange import _NESTED, _PATH_MARK
from .frames import Frame

if TYPE_CHECKING:
    from .kinematics import Mechanism


def _location(frame: Frame) -> TopLoc_Location:
    axes = gp_Ax3(gp_Pnt(*frame.origin), gp_Dir(*frame.z), gp_Dir(*frame.x))
    transform = gp_Trsf()
    transform.SetDisplacement(gp_Ax3(), axes)
    return TopLoc_Location(transform)


def _definition(shape: TopoDS_Shape) -> TopoDS_Shape:
    # Keep one independent definition per part key. A located top-level shape
    # can be interpreted as another occurrence, losing the original product name.
    if shape.IsNull():
        raise KernelError("step_failed", "Cannot export a null component")
    copy = BRepBuilderAPI_Transform(
        shape.Located(TopLoc_Location()), shape.Location().Transformation(), theCopyGeom=True
    )
    if not copy.IsDone() or copy.Shape().IsNull():
        raise KernelError("step_failed", "Could not prepare the component definition")
    return copy.Shape()


def _document(parts: dict, instances: dict, frames: dict) -> tuple[TDocStd_Document, dict, dict]:
    doc = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    XCAFDoc_DocumentTool.SetLengthUnit_s(doc, 0.001)  # metres per document unit
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    root = tool.NewShape()
    TDataStd_Name.Set_s(root, TCollection_ExtendedString("root"))
    title = "OS Mech assembly"
    while title in parts:
        title += "_"
    products = {"root": title}
    occurrences = {}
    labels = {}
    for name, instance in instances.items():
        part = instance["part"]
        if part not in labels:
            label = tool.NewShape()
            tool.SetShape(label, _definition(parts[part]._shape))
            key = f"part{len(labels)}"
            TDataStd_Name.Set_s(label, TCollection_ExtendedString(key))
            products[key] = part
            labels[part] = label
        component = tool.AddComponent(root, labels[part], _location(frames[name]))
        if component.IsNull():
            raise KernelError("step_failed", f"Could not place instance {name!r}")
        key = f"instance{len(occurrences)}"
        TDataStd_Name.Set_s(component, TCollection_ExtendedString(key))
        occurrences[key] = name
    tool.UpdateAssemblies()
    return doc, products, occurrences


def _names(model, products: dict, occurrences: dict) -> None:
    # XCAF strips spaces from labels and generates numeric occurrence IDs.
    # Replace the temporary keys on the typed STEP entities before serialization.
    for i in range(1, model.NbEntities() + 1):
        item = model.Value(i)
        if isinstance(item, StepBasic_Product):
            names = products
        elif isinstance(item, StepRepr_NextAssemblyUsageOccurrence):
            names = occurrences
        else:
            continue
        name = names.pop(item.Name().ToCString(), None)
        if name is None:
            raise KernelError("step_failed", "Unexpected or repeated STEP assembly entity")
        value = TCollection_HAsciiString(name)
        item.SetName(value)
        item.SetId(value)
        if isinstance(item, StepRepr_NextAssemblyUsageOccurrence) and name.startswith(_NESTED):
            item.SetDescription(TCollection_HAsciiString(_PATH_MARK))
    if products or occurrences:
        raise KernelError("step_failed", "Incomplete STEP assembly transfer")


def assembly_step_bytes(mechanism: Mechanism, positions: dict | None = None) -> bytes:
    """Export one pose with shared product geometry and world-space occurrences."""
    frames = mechanism.frames(positions)
    with _occt_errors("step_failed"):
        doc, products, occurrences = _document(mechanism.parts, mechanism.instances, frames)
        writer = STEPCAFControl_Writer()
        writer.SetNameMode(True)
        messenger = Message_Messenger()
        messenger.ChangePrinters().Clear()
        writer.ChangeWriter().WS().TransferWriter().FinderProcess().SetMessenger(messenger)
        if not writer.Transfer(doc, STEPControl_AsIs):
            raise KernelError("step_failed", "Could not transfer the assembly to STEP")
        model = writer.Writer().Model()
        if model.WriteLengthUnit() != 1.0:
            raise KernelError("step_failed", "Expected STEP output in millimetres")
        _names(model, products, occurrences)
        stream = BytesIO()
        if writer.WriteStream(stream) != IFSelect_RetDone or not stream.getvalue():
            raise KernelError("step_failed", "Could not write assembly STEP data")
        return stream.getvalue()
