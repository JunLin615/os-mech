"""STEP product definitions, declared dimensions and world-space occurrences."""

import math
import re
from io import BytesIO

from OCP.collections import Sequence_TDF_Label
from OCP.IFSelect import IFSelect_RetDone
from OCP.StepBasic import (
    StepBasic_ConversionBasedUnitAndLengthUnit,
    StepBasic_DocumentFile,
    StepBasic_ProductDefinitionWithAssociatedDocuments,
    StepBasic_SiUnitAndLengthUnit,
)
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.STEPConstruct import STEPConstruct_ExternRefs
from OCP.StepShape import StepShape_ShapeRepresentation
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_Tool
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool

from .errors import KernelError
from .exchange import _SCALES
from .frames import Frame
from .model import ModelError

_SI = {"": "m", "Centi": "cm", "Milli": "mm", "Micro": "um"}
_CONVERSION = {"inch": "in", "in": "in", "foot": "ft", "feet": "ft", "ft": "ft"}


def _millimetres(unit) -> str:
    if isinstance(unit, StepBasic_SiUnitAndLengthUnit):
        prefix = unit.Prefix().name.removeprefix("StepBasic_sp") if unit.HasPrefix() else ""
        if unit.Name().name == "StepBasic_sunMetre" and prefix in _SI:
            return _SI[prefix]
    if isinstance(unit, StepBasic_ConversionBasedUnitAndLengthUnit):
        name = _CONVERSION.get(unit.Name().ToCString().strip().lower())
        conversion = unit.ConversionFactor()
        base = conversion.UnitComponent().Value()
        if name and isinstance(base, StepBasic_SiUnitAndLengthUnit):
            scale = conversion.ValueComponent() * _SCALES[_millimetres(base)]
            if not math.isclose(scale, _SCALES[name], rel_tol=1e-12):
                raise ModelError("unit_mismatch", "data", "STEP unit name and factor disagree")
            return name
    raise ModelError("unsupported_units", "data", "Unknown STEP length unit or conversion")


def _units(reader, expected: str | None) -> list:
    # Inspect each shape context. A single global list would hide a
    # representation with no unit beside one with valid units.
    session = reader.WS()
    external = STEPConstruct_ExternRefs(session)
    external.LoadExternRefs()
    if external.NbExternRefs():
        raise ModelError("external_reference", "data", "Expected a self-contained STEP file")
    data = reader.StepModel()
    units = set()
    for i in range(1, data.NbEntities() + 1):
        entry = data.Value(i)
        if isinstance(
            entry, (StepBasic_DocumentFile, StepBasic_ProductDefinitionWithAssociatedDocuments)
        ):
            raise ModelError(
                "external_reference", "data", "External STEP documents are unsupported"
            )
        if not isinstance(entry, StepShape_ShapeRepresentation):
            continue
        context = entry.ContextOfItems()
        if not hasattr(context, "NbUnits"):
            raise ModelError("missing_units", "data", "Missing STEP representation units")
        lengths = []
        for j in range(1, context.NbUnits() + 1):
            unit = context.UnitsValue(j)
            if isinstance(
                unit, (StepBasic_SiUnitAndLengthUnit, StepBasic_ConversionBasedUnitAndLengthUnit)
            ):
                lengths.append(_millimetres(unit))
        if len(lengths) != 1:
            raise ModelError(
                "missing_units" if not lengths else "ambiguous_units",
                "data",
                "Expected one length unit per STEP shape representation",
            )
        units.add(lengths[0])
    if not units:
        raise ModelError("missing_units", "data", "No STEP shape length declaration")
    if expected is not None and units != {expected}:
        raise ModelError("unit_mismatch", "units", "STEP length units disagree with the assertion")
    return [{"unit": unit, "scale_to_mm": _SCALES[unit]} for unit in sorted(units)]


def _check(iterator, phase: str) -> int:
    iterator.Start()
    count = 0
    while iterator.More():
        check = iterator.Value()
        if check.NbFails():
            raise KernelError("invalid_step", f"STEP {phase} failed on entity {iterator.Number()}")
        count += check.NbWarnings()
        iterator.Next()
    return count


def _name(label, fallback: str) -> str:
    attribute = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attribute):
        value = attribute.Get().ToExtString()
        if value.strip() and value.isprintable():
            return value
    return fallback


def _key(label) -> str:
    # A tag alone is only unique among siblings.
    entry = TCollection_AsciiString()
    TDF_Tool.Entry_s(label, entry)
    return entry.ToCString()


def _frame(location) -> Frame:
    transform = location.Transformation()
    if transform.IsNegative() or abs(transform.ScaleFactor() - 1.0) > 1e-10:
        raise KernelError("nonrigid_placement", "Expected right-handed STEP placement")
    x, _, z, origin = (tuple(transform.Value(i, j) for i in (1, 2, 3)) for j in (1, 2, 3, 4))
    return Frame(origin, x, z)


def _products(document):
    tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    definitions, rows = {}, []
    is_assembly = roots.Length() > 1

    def visit(label, parent: Frame, path: list, active: set) -> None:
        nonlocal is_assembly
        definition = label
        frame = parent
        if tool.IsReference_s(label):
            definition = TDF_Label()
            if not tool.GetReferredShape_s(label, definition):
                raise KernelError("invalid_step", "Unresolved component definition")
            frame = parent.compose(_frame(tool.GetLocation_s(label)))
        key = _key(definition)
        if key in active:
            raise KernelError("invalid_step", "Circular STEP assembly reference")
        product = _name(definition, f"part-{definition.Tag()}")
        name = _name(label, product)
        trail = [*path, {"name": name, "product": product}]
        if tool.IsAssembly_s(definition):
            is_assembly = True
            children = Sequence_TDF_Label()
            if not tool.GetComponents_s(definition, children) or children.IsEmpty():
                raise KernelError("invalid_step", "Empty STEP assembly")
            for i in range(1, children.Length() + 1):
                visit(children.Value(i), frame, trail, active | {key})
        else:
            if key not in definitions:
                definitions[key] = product, tool.GetShape_s(definition)
            rows.append({"key": key, "name": name, "frame": frame.to_dict(), "path": trail})

    for i in range(1, roots.Length() + 1):
        visit(roots.Value(i), Frame(), [], set())
    return definitions, rows, is_assembly


def extract(data: bytes, units: str | None):
    # Some schemas leave document entities untyped in the model. Reject
    # those as well, without mistaking a product name for an entity.
    structure = re.sub(rb"'(?:[^']|'')*'|/\*.*?\*/", b" ", data, flags=re.S)
    if re.search(
        rb"\b(?:DOCUMENT_FILE|PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS|"
        rb"APPLIED_DOCUMENT_REFERENCE|EXTERNALLY_DEFINED_REPRESENTATION)\s*\(|;\s*REFERENCE\s*;",
        structure,
        flags=re.I,
    ):
        raise ModelError("external_reference", "data", "Expected a self-contained STEP file")
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(False)
    reader.SetLayerMode(False)
    reader.SetViewMode(False)
    reader.SetGDTMode(False)
    reader.SetMatMode(False)
    if reader.ReadStream("input.step", BytesIO(data)) != IFSelect_RetDone:
        raise KernelError("invalid_step", "Could not read STEP data")
    basic = reader.ChangeReader()
    session = basic.WS()
    warnings = {"read": _check(session.ModelCheckList(), "read")}
    lengths = _units(basic, units)
    # The source unit is applied by OCCT to both geometry and translations.
    basic.SetSystemLengthUnit(1.0)
    document = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    XCAFDoc_DocumentTool.SetLengthUnit_s(document, 0.001)
    if not reader.Transfer(document):
        raise KernelError("invalid_step", "Could not transfer STEP products")
    warnings["transfer"] = _check(session.TransferReader().LastCheckList(), "transfer")
    if basic.SystemLengthUnit() != 1.0:
        raise KernelError("scale_failed", "STEP target is not mm")
    return *_products(document), lengths, warnings
