"""Private OCCT shape transfer, validity checks and opt-in repairs."""

import base64
import hashlib
import math
from collections import Counter
from io import BytesIO

from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Check
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.BRepLib import BRepLib
from OCP.BRepTools import BRepTools
from OCP.gp import gp_Pnt, gp_Trsf
from OCP.GProp import GProp_GProps
from OCP.ShapeFix import ShapeFix_Shape, ShapeFix_Solid
from OCP.TopAbs import (
    TopAbs_COMPOUND,
    TopAbs_COMPSOLID,
    TopAbs_EDGE,
    TopAbs_FACE,
    TopAbs_SHELL,
    TopAbs_SOLID,
    TopAbs_VERTEX,
)
from OCP.TopoDS import TopoDS, TopoDS_Iterator, TopoDS_Shape
from OCP.TopTools import TopTools_FormatVersion_VERSION_3

from . import engine, model
from ._finishing import _unique
from ._kernel import _occt_errors
from ._surfaces import bounds
from .errors import KernelError
from .exchange import _SCALES, _UNRESOLVED, _available, _unstable_instance
from .frames import Frame


def _brep(data: bytes) -> TopoDS_Shape:
    shape = TopoDS_Shape()
    with _occt_errors("invalid_brep"):
        BRepTools.Read_s(shape, BytesIO(data), BRep_Builder())
    if shape.IsNull():
        raise KernelError("invalid_brep", "OCCT could not read the BREP shape")
    return shape


def _topology(shape: TopoDS_Shape) -> dict:
    """Keep independent failure reasons, even for a valid shell or inverted solid."""
    if shape.IsNull():
        raise KernelError("invalid_topology", "Empty geometry")
    shells = list(_unique(shape, TopAbs_SHELL))
    report = {
        "type": shape.ShapeType().name.removeprefix("TopAbs_").lower(),
        "shells": len(shells),
        "closed": bool(shells) and all(BRep_Tool.IsClosed_s(s) for s in shells),
        "valid": BRepCheck_Analyzer(shape).IsValid(),
        "boolean_ready": None,
        "signed_volume_mm3": None,
        "max_tolerance_mm": 0.0,
    }
    for name, kind, cast in (
        ("faces", TopAbs_FACE, TopoDS.Face),
        ("edges", TopAbs_EDGE, TopoDS.Edge),
        ("vertices", TopAbs_VERTEX, TopoDS.Vertex),
    ):
        items = list(_unique(shape, kind))
        report[name] = len(items)
        for item in items:
            tolerance = BRep_Tool.Tolerance_s(cast(item))
            if not math.isfinite(tolerance) or tolerance < 0:
                raise KernelError("invalid_topology", "Invalid shape tolerance")
            report["max_tolerance_mm"] = max(report["max_tolerance_mm"], tolerance)
    failures = []
    if shape.ShapeType() != TopAbs_SOLID:
        failures.append("not_solid")
    if not report["valid"]:
        failures.append("invalid_topology")
    if not report["closed"]:
        failures.append("open_boundary")
    if not failures:
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, props, Eps=1e-9, OnlyClosed=True)
        value = props.Mass()
        if math.isfinite(value):
            report["signed_volume_mm3"] = value
        if not math.isfinite(value) or value <= 0:
            failures.append("invalid_volume")
        report["boolean_ready"] = BRepAlgoAPI_Check(shape, True, True).IsValid()
        if not report["boolean_ready"]:
            failures.append("invalid_geometry")
        report["bounds_mm"] = bounds(shape)
    return {**report, "failures": failures}


def _accept(report: dict) -> None:
    if failures := report["failures"]:
        raise KernelError(failures[0], "Unusable CAD body (" + ", ".join(failures) + ")")


def make_brep(feature: dict) -> TopoDS_Shape:
    """Build a validated embedded feature. Model resolution already checked the digest."""
    with _occt_errors("invalid_brep", feature["id"]):
        shape = _brep(base64.b64decode(feature["data"], validate=True))
        _accept(_topology(shape))
        return shape


def _repair(shape, before: dict, steps: list):
    if shape.ShapeType() == TopAbs_SHELL and before["closed"] and before["valid"]:
        steps.append("solid_from_closed_shell")
        return ShapeFix_Solid().SolidFromShell(TopoDS.Shell(shape))
    if shape.ShapeType() != TopAbs_SOLID:
        return shape
    if not before["valid"] or not before["closed"] or not before["boolean_ready"]:
        steps.append("shape_fix")
        fixer = ShapeFix_Shape(shape)
        fixer.SetPrecision(1e-7)
        fixer.SetMaxTolerance(1e-4)
        fixer.Perform()
        shape = fixer.Shape()
    if shape.ShapeType() == TopAbs_SOLID:
        solid = TopoDS.Solid(shape)
        steps.append("orient_closed_solid")
        if BRepLib.OrientClosedSolid_s(solid):
            return solid
    return shape


def _design(name: str, shape, repair: bool, diagnostics: list) -> dict:
    before = _topology(shape)
    record = {"part": name, "before": before, "repairs": [], "after": before}
    diagnostics.append(record)
    if before["failures"] and repair:
        shape = _repair(shape, before, record["repairs"])
        record["after"] = _topology(shape)
    _accept(record["after"])
    stream = BytesIO()
    BRepTools.Write_s(shape, stream, False, False, TopTools_FormatVersion_VERSION_3)
    data = stream.getvalue()
    node = {
        "id": "imported",
        "op": "brep",
        "data": base64.b64encode(data).decode("ascii"),
        "sha256": hashlib.sha256(data).hexdigest(),
    }
    design = {"schema": "os-mech/design/1", "units": "mm", "features": [node], "result": node["id"]}
    # Verify the transferred, portable representation as the caller will receive it.
    replay = engine.build(design)
    actual = bounds(replay._shape)
    target = record["after"]
    if not math.isclose(replay.volume_mm3, target["signed_volume_mm3"], rel_tol=1e-9) or any(
        not math.isclose(x, y, rel_tol=1e-12, abs_tol=1e-7)
        for key in ("min", "max")
        for x, y in zip(actual[key], target["bounds_mm"][key], strict=True)
    ):
        raise KernelError("brep_roundtrip", "Embedded BREP changed size or volume")
    return design


def _members(shape):
    if shape.IsNull():
        raise KernelError("invalid_topology", "Missing definition geometry")
    if shape.ShapeType() in (TopAbs_COMPOUND, TopAbs_COMPSOLID):
        children = TopoDS_Iterator(shape)
        if not children.More():
            raise KernelError("invalid_topology", "Empty compound")
        while children.More():
            yield from _members(children.Value())
            children.Next()
    else:
        # Pass *every* leaf to validation, including loose edges or open faces.
        yield shape


def _extract_brep(data: bytes, units: str) -> tuple:
    shape = _brep(data)
    scale = _SCALES[units]
    if scale != 1:
        transform = gp_Trsf()
        transform.SetScale(gp_Pnt(), scale)
        change = BRepBuilderAPI_Transform(shape, transform, theCopyGeom=True)
        if not change.IsDone():
            raise KernelError("scale_failed", "Could not convert BREP to mm")
        shape = change.Shape()
    rows = [{"key": 1, "name": "body", "frame": Frame().to_dict(), "path": []}]
    return {1: ("body", shape)}, rows, False, [{"unit": units, "scale_to_mm": scale}], {}


def _transfer(data: bytes, diagnostics: list, *, format: str, units: str | None, repair: bool):
    if format == "step":
        from ._exchange_step import extract

        definitions, rows, assembly, lengths, warnings = extract(data, units)
    else:
        definitions, rows, assembly, lengths, warnings = _extract_brep(data, units)

    parts, keys = {}, {}
    for key, (name, shape) in definitions.items():
        names = keys[key] = []
        members = list(_members(shape))
        for index, body in enumerate(members, 1):
            label = name if len(members) == 1 else f"{name}-{index}"
            part = _available(label, parts)
            names.append(part)
            parts[part] = _design(part, body, repair, diagnostics)
    used, instances, occurrences = set(), [], []
    names_used = Counter(row["name"] for row in rows)
    # Stabilize duplicate occurrence suffixes when STEP reorders subassemblies.
    for row in sorted(rows, key=lambda item: [(p["name"], p["product"]) for p in item["path"]]):
        names = keys[row["key"]]
        for i, part in enumerate(names, 1):
            label = row["name"] if len(names) == 1 else f"{row['name']}-{i}"
            if not _unstable_instance(label) and (len(names) > 1 or names_used[row["name"]] > 1):
                label = _UNRESOLVED + label
            instance = _available(label, used)
            used.add(instance)
            item = {"id": instance, "part": part, "frame": row["frame"]}
            instances.append(item)
            identity = "source" if row["path"] else "derived"
            if _unstable_instance(instance):
                identity = "ambiguous"
            occurrences.append({**item, "path": row["path"], "identity": identity})
    if not instances:
        raise KernelError("invalid_topology", "No CAD bodies found")
    if assembly or len(instances) > 1:
        document = {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": parts,
            "instances": instances,
        }
    else:
        item = instances[0]
        document = parts[item["part"]]
        if item["frame"] != Frame().to_dict():
            document["features"][0]["frame"] = item["frame"]
            engine.build(document)
    return {
        "schema": "os-mech/import/1",
        "units": "mm",
        "versions": engine._versions(),
        "source": {
            "format": format,
            "sha256": hashlib.sha256(data).hexdigest(),
            "bytes": len(data),
            "length_units": lengths,
            "warnings": warnings,
        },
        "repair_requested": repair,
        "diagnostics": diagnostics,
        "occurrences": occurrences,
        "document": document,
    }


def read(data, diagnostics, **options):
    try:
        return _transfer(data, diagnostics, **options)
    except (model.ModelError, KernelError):
        raise
    except Exception as exc:
        raise KernelError("import_failed", f"OCCT import failed ({type(exc).__name__})") from exc
