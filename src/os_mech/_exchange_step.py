"""STEP product definitions, declared dimensions and world-space occurrences."""

import math
import re
from collections import Counter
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
from OCP.STEPConstruct import STEPConstruct_ExternRefs, STEPConstruct_Tool
from OCP.StepRepr import StepRepr_NextAssemblyUsageOccurrence
from OCP.StepShape import StepShape_ShapeRepresentation
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_Tool
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool

from .errors import KernelError
from .exchange import _NESTED, _PATH_MARK, _SCALES, _UNRESOLVED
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


def _occurrence_ids(reader, tool):
    """Map product usage IDs by the XDE transfer map, never display order or pose."""
    basic = reader.Reader()
    model = basic.StepModel()
    transfer = STEPConstruct_Tool(basic.WS())
    labels = reader.GetShapeLabelMap()
    identities, flattened = {}, set()
    for index in range(1, model.NbEntities() + 1):
        item = model.Value(index)
        if not isinstance(item, StepRepr_NextAssemblyUsageOccurrence):
            continue
        component = reader.FindInstance_s(item, tool, transfer, labels)
        if component.IsNull():
            continue
        key = _key(component)
        identifier = item.Id().ToCString() if item.Id() is not None else ""
        if key in identities or not identifier.strip() or not identifier.isprintable():
            identities[key] = None
        else:
            identities[key] = identifier
            if (
                identifier.startswith(_NESTED)
                and item.HasDescription()
                and item.Description().ToCString() == _PATH_MARK
            ):
                flattened.add(key)
    return identities, flattened


def _instance_key(path):
    components = [item for item in path if "occurrence_id" in item]
    if not components:
        value = path[-1]["name"]
        return _UNRESOLVED + value if value.startswith(_NESTED) else value
    parts = [item["occurrence_id"] or item["name"] for item in components]
    if len(parts) == 1:
        # Escaping a flat "arm/1" would bind it to an unrelated literal
        # "arm~11" on the next round trip. Escape only actual path components.
        name = parts[0]
        if name.startswith(_UNRESOLVED):
            return name
        if components[0]["unique_id"] and (
            not name.startswith(_NESTED) or components[0].get("flattened")
        ):
            return name
        return _UNRESOLVED + name
    encoded = "/".join(part.replace("~", "~0").replace("/", "~1") for part in parts)
    stable = all(item["unique_id"] for item in components) and not any(
        name.startswith(_UNRESOLVED) for name in parts
    )
    return (_NESTED if stable else _UNRESOLVED) + encoded


def _products(document, reader):
    tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    identities, flattened = _occurrence_ids(reader, tool)
    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    definitions, rows = {}, []
    is_assembly = roots.Length() > 1

    def visit(label, parent: Frame, path: list, active: set, siblings=None) -> None:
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
        record = {"name": name, "product": product}
        if siblings is not None:
            identifier = identities.get(_key(label))
            record["occurrence_id"] = identifier
            record["unique_id"] = identifier is not None and siblings[identifier] == 1
            if _key(label) in flattened:
                record["flattened"] = True
        trail = [*path, record]
        if tool.IsAssembly_s(definition):
            is_assembly = True
            children = Sequence_TDF_Label()
            if not tool.GetComponents_s(definition, children) or children.IsEmpty():
                raise KernelError("invalid_step", "Empty STEP assembly")
            members = [children.Value(i) for i in range(1, children.Length() + 1)]
            counts = Counter(identities.get(_key(child)) for child in members)
            for child in members:
                visit(child, frame, trail, active | {key}, counts)
        else:
            if key not in definitions:
                definitions[key] = product, tool.GetShape_s(definition)
            rows.append(
                {"key": key, "name": _instance_key(trail), "frame": frame.to_dict(), "path": trail}
            )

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
    return *_products(document, reader), lengths, warnings
