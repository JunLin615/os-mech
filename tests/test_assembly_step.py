"""Read the product structure, names and located solids back from a STEP stream."""

from dataclasses import replace
from io import BytesIO
from itertools import product

import pytest
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.collections import Sequence_TDF_Label
from OCP.gp import gp_Trsf, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.StepBasic import StepBasic_Product
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.StepRepr import StepRepr_NextAssemblyUsageOccurrence
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool

from os_mech import KernelError, ModelError, build
from os_mech._assembly_step import assembly_step_bytes
from os_mech._kernel import volume
from os_mech._surfaces import bounds
from os_mech.frames import Frame


def _box(size):
    return build(
        {
            "schema": "os-mech/design/1",
            "units": "mm",
            "features": [{"id": "body", "op": "box", "origin": [0, 0, 0], "size": size}],
            "result": "body",
        }
    )


class Fixture:
    def __init__(self):
        self.parts = {"jaw": _box([2, 3, 4]), "rail": _box([20, 4, 1]), "spare": _box([1, 1, 1])}
        self.instances = {
            "left": {"part": "jaw"},
            "right": {"part": "jaw", "parent": "track"},
            "track": {"part": "rail"},
        }

    def frames(self, positions=None):
        offset = (positions or {}).get("right", 0)
        if offset > 12:
            raise ModelError("joint_limit", "positions.right", "Outside travel")
        result = {name: Frame.identity() for name in self.instances}
        if "right" in result:
            result["right"] = Frame.axis_angle((0, 0, 1), 90, origin=(offset, 5, 2))
        return result


def _name(label):
    attr = TDataStd_Name()
    assert label.FindAttribute(TDataStd_Name.GetID_s(), attr)
    return attr.Get().ToExtString()


def _read(data):
    assert data.startswith(b"ISO-10303-21;") and data.rstrip().endswith(b"END-ISO-10303-21;")
    assert b"SI_UNIT(.MILLI.,.METRE.)" in data
    reader = STEPCAFControl_Reader()
    assert reader.ReadStream("assembly.step", BytesIO(data)) == IFSelect_RetDone
    model = reader.Reader().StepModel()
    for i in range(1, model.NbEntities() + 1):
        item = model.Value(i)
        if isinstance(item, (StepBasic_Product, StepRepr_NextAssemblyUsageOccurrence)):
            assert item.Name().ToCString() == item.Id().ToCString()
    doc = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    assert reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    assert roots.Length() == 1
    root = roots.Value(1)
    assert _name(root) == "OS Mech assembly"
    assert tool.IsAssembly_s(root)
    components = Sequence_TDF_Label()
    assert tool.GetComponents_s(root, components)
    records = {}
    for i in range(1, components.Length() + 1):
        component = components.Value(i)
        definition = TDF_Label()
        assert tool.GetReferredShape_s(component, definition)
        shape = tool.GetShape_s(component)
        assert shape.ShapeType() == TopAbs_SOLID
        assert BRepCheck_Analyzer(shape).IsValid()
        name = _name(component)
        assert name not in records
        records[name] = (_name(definition), definition.Tag(), volume(shape), bounds(shape))
    return records


def test_named_assembly_reuses_a_definition_and_preserves_the_requested_pose(capfd):
    assembly = Fixture()
    data = assembly_step_bytes(assembly, {"right": 10})
    assert capfd.readouterr() == ("", "")
    assert data.count(b"MANIFOLD_SOLID_BREP(") == 2
    result = _read(data)
    assert set(result) == {"left", "right", "track"}
    left, right, rail = result["left"], result["right"], result["track"]
    assert left[:2] == right[:2] and left[0] == "jaw"
    assert left[2] == pytest.approx(24)
    assert right[2] == pytest.approx(24)
    assert left[3] == {"min": [0, 0, 0], "max": [2, 3, 4]}
    assert right[3]["min"] == pytest.approx([7, 5, 2])
    assert right[3]["max"] == pytest.approx([10, 7, 6])
    assert rail[0] == "rail" and rail[2] == pytest.approx(80)
    assert _read(assembly_step_bytes(assembly))["right"][3]["min"] == pytest.approx([-3, 5, 2])
    assert bounds(assembly.parts["jaw"]._shape) == left[3]


def test_equal_poses_and_similar_names_remain_distinct_even_for_one_shared_source():
    assembly = Fixture()
    part = assembly.parts["jaw"]
    assembly.parts = {"jaw": part, "jaw ": part}
    assembly.instances = {
        "arm": {"part": "jaw"},
        "arm ": {"part": "jaw "},
        "arm's \u03b1": {"part": "jaw"},
    }
    records = _read(assembly_step_bytes(assembly))
    assert set(records) == set(assembly.instances)
    assert records["arm"][0] == "jaw"
    assert records["arm "][0] == "jaw "
    assert records["arm"][1] != records["arm "][1]
    assert records["arm"] == records["arm's \u03b1"]


def test_single_oblique_occurrence_preserves_internal_part_placement():
    assembly = Fixture()
    part = assembly.parts["jaw"]
    translation = gp_Trsf()
    translation.SetTranslation(gp_Vec(11, -2, 1))
    located = part._shape.Moved(TopLoc_Location(translation))
    assembly.parts["jaw"] = replace(part, _shape=located)
    assembly.instances = {"solo": {"part": "jaw"}}
    frame = Frame.axis_angle((1, 2, 3), 42.5, origin=(7, 3, 4))
    assembly.frames = lambda positions: {"solo": frame}
    records = _read(assembly_step_bytes(assembly))
    assert records["solo"][0] == "jaw"
    corners = [frame.point(xyz) for xyz in product([11, 13], [-2, 1], [1, 5])]
    for key, extrema in (("min", min), ("max", max)):
        expected = [extrema(axis) for axis in zip(*corners, strict=True)]
        assert records["solo"][3][key] == pytest.approx(expected)


def test_joint_errors_and_failed_assembly_transfers_stay_distinct(monkeypatch):
    from os_mech import _assembly_step

    with pytest.raises(ModelError) as invalid:
        assembly_step_bytes(Fixture(), {"right": 13})
    assert invalid.value.path == "positions.right"
    prepare = _assembly_step._document

    def interrupted(*args):
        doc, products, occurrences = prepare(*args)
        occurrences["lost"] = "lost"
        return doc, products, occurrences

    monkeypatch.setattr(_assembly_step, "_document", interrupted)
    with pytest.raises(KernelError, match="Incomplete STEP") as failed:
        assembly_step_bytes(Fixture())
    assert failed.value.code == "step_failed"
