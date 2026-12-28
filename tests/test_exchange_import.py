"""Real in-memory STEP, XDE and BREP round trips."""

import base64
import hashlib
import json
import re
from io import BytesIO

import pytest
from OCP.BRep import BRep_Builder
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.BRepTools import BRepTools
from OCP.IFSelect import IFSelect_RetDone
from OCP.Message import Message_Messenger
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.StepRepr import StepRepr_NextAssemblyUsageOccurrence
from OCP.TCollection import TCollection_ExtendedString, TCollection_HAsciiString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_SHELL
from OCP.TopoDS import TopoDS_Compound
from OCP.TopTools import TopTools_FormatVersion_VERSION_1, TopTools_FormatVersion_VERSION_2
from OCP.XCAFDoc import XCAFDoc_DocumentTool

from os_mech import Assembly, FeatureCache, Frame, ModelError, build, model
from os_mech._assembly_step import _location
from os_mech._finishing import _unique
from os_mech.exchange import ExchangeError, compare_cad, import_cad
from os_mech.references import catalog, resolve_reference


def box():
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "features": [{"id": "base", "op": "box", "size": [2, 3, 4], "origin": [0, 0, 0]}],
        "result": "base",
    }


def brep(shape):
    stream = BytesIO()
    BRepTools.Write_s(shape, stream)
    return stream.getvalue()


@pytest.mark.parametrize(
    "version", [TopTools_FormatVersion_VERSION_1, TopTools_FormatVersion_VERSION_2]
)
def test_legacy_brep_is_reencoded_as_a_detached_v3_mm_solid(version):
    stream = BytesIO()
    shape = BRepPrimAPI_MakeBox(1, 2, 3).Shape()
    BRepTools.Write_s(shape, stream, False, False, version)
    data = b"DBRep_DrawableShape\n" + stream.getvalue()
    doc = import_cad(data, format="brep", units="cm")["document"]
    assert b"CASCADE Topology V3" in base64.b64decode(doc["features"][0]["data"])
    assert build(doc).volume_mm3 == pytest.approx(6000)


def test_step_single_solid_roundtrip_editable_with_no_source_path_or_cache_aliasing(capfd):
    data = build(box()).step_bytes()
    record = import_cad(data, format="step")
    assert capfd.readouterr() == ("", "")
    assert record["source"]["sha256"] == hashlib.sha256(data).hexdigest()
    assert record["source"]["length_units"] == [{"unit": "mm", "scale_to_mm": 1.0}]
    assert record["diagnostics"][0]["before"]["boolean_ready"] is True
    doc = json.loads(json.dumps(record, allow_nan=False))["document"]
    (node,) = doc["features"]
    assert set(node) == {"id", "op", "data", "sha256"}
    assert node["op"] == "brep"
    assert node["sha256"] == hashlib.sha256(base64.b64decode(node["data"])).hexdigest()
    node["frame"] = Frame(origin=(10, 20, 30)).to_dict()
    doc["features"].extend(
        [
            {"id": "drill", "op": "cylinder", "origin": [11, 21, 29], "radius": 0.5, "height": 6},
            {"id": "cut", "op": "cut", "left": node["id"], "right": "drill"},
        ]
    )
    doc["result"] = "cut"
    part = build(doc)
    assert part.inspect()["bounds_mm"]["min"] == pytest.approx([10, 20, 30])
    cache = FeatureCache()
    report, stats = cache.evaluate(doc)
    assert not stats["reused"]
    assert report["volume_mm3"] == pytest.approx(24 - 3.141592653589793)
    assert cache.evaluate(doc)[1]["reused"] == [node["id"], "drill", "cut"]
    reloaded = import_cad(part.step_bytes(), format="step")
    assert build(reloaded["document"]).volume_mm3 == pytest.approx(part.volume_mm3)


def test_xde_step_preserves_product_identity_names_and_converted_placements():
    pose = Frame.axis_angle((1, 2, 3), 31, (2, -7, 5))
    source = Assembly(
        {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"jaw": box(), "jaw ": box()},
            "instances": [
                {"id": "arm", "part": "jaw"},
                {"id": "arm's α", "part": "jaw", "frame": pose.to_dict()},
                {"id": "arm ", "part": "jaw "},
            ],
        }
    )
    data = source.step_bytes().replace(b".MILLI.,.METRE.", b".CENTI.,.METRE.")
    doc = import_cad(data, format="step", units="cm")["document"]
    result = Assembly(doc)
    assert set(result.parts) == {"jaw", "jaw "}
    assert result.parts["jaw"].volume_mm3 == pytest.approx(24000)
    assert {k: v["part"] for k, v in result.instances.items()} == {
        "arm": "jaw",
        "arm's α": "jaw",
        "arm ": "jaw ",
    }
    actual = result.frames()["arm's α"]
    assert actual.origin == pytest.approx((20, -70, 50))
    assert actual.x == pytest.approx(pose.x)
    assert actual.z == pytest.approx(pose.z)
    with pytest.raises(ModelError) as mismatch:
        import_cad(data, format="step", units="mm")
    assert mismatch.value.code == "unit_mismatch"


def nested_step(parent, child, *, right_pose=None, identifiers=None):
    doc = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    XCAFDoc_DocumentTool.SetLengthUnit_s(doc, 0.001)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    root, branch, solid = [tool.NewShape() for _ in range(3)]
    tool.SetShape(solid, BRepPrimAPI_MakeBox(2, 3, 4).Shape())
    tip = tool.AddComponent(branch, solid, _location(child))
    left = tool.AddComponent(root, branch, _location(parent)) if parent else None
    right = tool.AddComponent(root, branch, _location(right_pose or Frame()))
    for label, name in zip(
        (root, branch, solid, tip, left, right),
        ("Main", "Branch", "Part", "Tip", "Left", "Right"),
        strict=True,
    ):
        if label is not None:
            TDataStd_Name.Set_s(label, TCollection_ExtendedString(name))
    tool.UpdateAssemblies()
    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    messenger = Message_Messenger()
    messenger.ChangePrinters().Clear()
    writer.ChangeWriter().WS().TransferWriter().FinderProcess().SetMessenger(messenger)
    assert writer.Transfer(doc, STEPControl_AsIs)
    if identifiers:
        data = writer.Writer().Model()
        for i in range(1, data.NbEntities() + 1):
            item = data.Value(i)
            if isinstance(item, StepRepr_NextAssemblyUsageOccurrence):
                item.SetId(TCollection_HAsciiString(identifiers[item.Name().ToCString()]))
    stream = BytesIO()
    assert writer.WriteStream(stream) == IFSelect_RetDone
    return stream.getvalue()


def test_nested_shared_subassembly_flattens_to_world_frames_and_retains_paths():
    parent = Frame.axis_angle((0, 0, 1), 90, (4, 5, 6))
    child = Frame.axis_angle((0, 1, 0), 41.3, (10, 2, 3))
    packet = import_cad(nested_step(parent, child), format="step")
    result = Assembly(packet["document"])
    assert len(result.parts) == 1
    assert len(result.instances) == 2
    for leaf in packet["occurrences"]:
        assert leaf["id"] == "~2path/" + "/".join(
            node["occurrence_id"] for node in leaf["path"][1:]
        )
        assert leaf["identity"] == "source"
    frames = result.frames()
    paths = {
        tuple(row["name"] for row in leaf["path"]): leaf["id"] for leaf in packet["occurrences"]
    }
    for branch, expected in (("Left", parent.compose(child)), ("Right", child)):
        frame = frames[paths[("Main", branch, "Tip")]]
        assert frame.origin == pytest.approx(expected.origin)
        assert frame.x == pytest.approx(expected.x)
        assert frame.z == pytest.approx(expected.z)


def test_step_conversion_factor_and_missing_length_unit():
    raw = build(box()).step_bytes()
    metric = b"( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );"
    inch = raw.replace(
        metric,
        b"""( CONVERSION_BASED_UNIT('INCH',#9002) LENGTH_UNIT() NAMED_UNIT(#9001) );
#9001 = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);
#9002 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#9003);
#9003 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );""",
    )
    record = import_cad(inch, format="step", units="in")
    assert build(record["document"]).volume_mm3 == pytest.approx(24 * 25.4**3)
    with pytest.raises(ModelError) as mismatch:
        import_cad(inch.replace(b"(25.4)", b"(2.54)"), format="step")
    assert mismatch.value.code == "unit_mismatch"
    with pytest.raises((ModelError, ExchangeError)) as missing:
        import_cad(raw.replace(metric, b"( NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );"), format="step")
    assert missing.value.code in ("missing_units", "invalid_step")


def test_brep_compound_explodes_all_solids_and_rejects_strays():
    compound = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(compound)
    shape = BRepPrimAPI_MakeBox(2, 3, 4).Shape()
    builder.Add(compound, shape)
    builder.Add(compound, BRepPrimAPI_MakeBox(1, 1, 2).Shape())
    doc = import_cad(brep(compound), format="brep", units="in")["document"]
    result = Assembly(doc)
    assert len(result.instances) == 2
    assert sorted(p.volume_mm3 for p in result.parts.values()) == pytest.approx(
        [2 * 25.4**3, 24 * 25.4**3]
    )
    builder.Add(compound, next(_unique(shape, TopAbs_FACE)))
    with pytest.raises(ExchangeError) as rejected:
        import_cad(brep(compound), format="brep", units="mm", repair=True)
    assert rejected.value.code == "not_solid"
    assert rejected.value.diagnostics[-1]["before"]["type"] == "face"


@pytest.mark.parametrize("shell", [True, False])
def test_diagnose_before_opt_in_repair(shell):
    shape = BRepPrimAPI_MakeBox(2, 3, 4).Shape()
    payload = brep(next(_unique(shape, TopAbs_SHELL)) if shell else shape.Reversed())
    with pytest.raises(ExchangeError) as caught:
        import_cad(payload, format="brep", units="mm")
    assert caught.value.code == ("not_solid" if shell else "invalid_volume")
    assert caught.value.diagnostics[0]["repairs"] == []
    record = import_cad(payload, format="brep", units="mm", repair=True)
    (report,) = record["diagnostics"]
    assert report["before"]["failures"] == [caught.value.code]
    assert report["repairs"] == ["solid_from_closed_shell" if shell else "orient_closed_solid"]
    assert report["after"]["failures"] == []
    assert build(record["document"]).volume_mm3 == pytest.approx(24)


def test_validation_rejects_malformed_input_units_content_and_deadline():
    payload = brep(BRepPrimAPI_MakeBox(2, 3, 4).Shape())
    for data, options, code in (
        ("file.step", {"format": "step"}, "invalid_data"),
        (payload, {"format": "iges"}, "unsupported_format"),
        (payload, {"format": "brep"}, "missing_units"),
        (payload, {"format": "brep", "units": "mil"}, "unsupported_units"),
        (payload[:-20], {"format": "brep", "units": "mm"}, "invalid_brep"),
        (b"broken", {"format": "step"}, "invalid_step"),
        (payload, {"format": "brep", "repair": 1}, "invalid_type"),
    ):
        with pytest.raises(ModelError) as exc:
            import_cad(data, **options)
        assert exc.value.code == code
    with pytest.raises(ExchangeError):
        import_cad(b"ISO-10303-21;\nBAD FILE\nEND-ISO-10303-21;", format="step")
    with pytest.raises(ExchangeError) as expired:
        import_cad(payload, format="brep", units="mm", timeout_s=1e-6)
    assert expired.value.code == "import_timeout"
    doc = import_cad(payload, format="brep", units="mm")["document"]
    for field, bad, code in (
        ("sha256", "0" * 64, "checksum_mismatch"),
        ("data", "not-base64!", "invalid_base64"),
        ("path", "../external", "unknown_field"),
    ):
        damaged = {**doc, "features": [{**doc["features"][0], field: bad}]}
        with pytest.raises(ModelError) as exc:
            model.resolve(damaged)
        assert exc.value.code == code and exc.value.path == f"features[0].{field}"


def test_step_document_entities_refused_before_occt_can_transfer_external_links():
    contents = build(box()).step_bytes()
    extra = b"""#9001=DOCUMENT_TYPE('cad');
#9002=(CHARACTERIZED_OBJECT('',$) DOCUMENT('synthetic','part.stp',$,#9001) DOCUMENT_FILE());
"""
    split = contents.rindex(b"ENDSEC;")
    with pytest.raises(ModelError) as blocked:
        import_cad(contents[:split] + extra + contents[split:], format="step")
    assert blocked.value.code == "external_reference"
    assembly = Assembly(
        {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"DOCUMENT_FILE(": box()},
            "instances": [{"id": "bracket", "part": "DOCUMENT_FILE("}],
        }
    )
    record = import_cad(assembly.step_bytes(), format="step")
    assert list(record["document"]["parts"]) == ["DOCUMENT_FILE("]
    assert record["document"]["schema"] == "os-mech/assembly/1"


def _top(assembly, key):
    return next(
        item
        for item in catalog(assembly, instance=key)["references"]
        if item["kind"] == "face" and item["signature"].get("normal") == [0, 0, 1]
    )


def _same_name(items, forced_id=None):
    source = Assembly(
        {
            "schema": "os-mech/assembly/1",
            "units": "mm",
            "parts": {"jaw": box()},
            "instances": [
                {"id": key, "part": "jaw", "frame": Frame(origin=(x, 0, 0)).to_dict()}
                for key, x in items
            ],
        }
    )
    data, count = re.subn(
        rb"NEXT_ASSEMBLY_USAGE_OCCURRENCE\('([^']+)',\s*'[^']+'",
        lambda match: (
            b"NEXT_ASSEMBLY_USAGE_OCCURRENCE('"
            + (match[1] if forced_id is None else forced_id)
            + b"','jaw'"
        ),
        source.step_bytes(),
    )
    assert count == len(items)
    return import_cad(data, format="step")


def test_step_identity_survives_duplicate_display_names_and_sibling_deletion():
    old = _same_name([("a", 0), ("b", 25)])
    new = _same_name([("b", 25)])
    assert {item["id"] for item in old["occurrences"]} == {"a", "b"}
    assert {item["path"][-1]["name"] for item in old["occurrences"]} == {"jaw"}
    lost, retained = [_top(old["document"], name) for name in ("a", "b")]
    assert resolve_reference(new["document"], lost)["status"] == "deleted"
    assert resolve_reference(new["document"], retained)["status"] == "matched"
    assert compare_cad(old, new)["instances"] == {"added": [], "removed": ["a"], "changed": []}


def test_nested_ids_escape_path_separators_and_do_not_follow_deleted_siblings():
    identifiers = {"Left": "one/two", "Right": "one~1two", "Tip": "jaw/~"}
    first = nested_step(Frame(origin=(5, 0, 0)), Frame(), identifiers=identifiers)
    second = nested_step(
        None, Frame(), right_pose=Frame(origin=(30, 0, 0)), identifiers=identifiers
    )
    old, new = [import_cad(data, format="step") for data in (first, second)]
    left, right = "~2path/one~1two/jaw~1~0", "~2path/one~01two/jaw~1~0"
    assert {item["id"] for item in old["occurrences"]} == {left, right}
    assert {item["id"] for item in new["occurrences"]} == {right}
    assert resolve_reference(new["document"], _top(old["document"], left))["status"] == "deleted"
    assert resolve_reference(new["document"], _top(old["document"], right))["status"] == "matched"
    instances = compare_cad(old, new)["instances"]
    assert instances["removed"] == [left]
    (moved,) = instances["changed"]
    assert moved["id"] == right and moved["translation_mm"] == pytest.approx(30)
    exported = Assembly(old["document"]).step_bytes()
    flat = import_cad(exported, format="step")
    assert {r["id"] for r in flat["occurrences"]} == {left, right}
    assert resolve_reference(flat["document"], _top(old["document"], right))["status"] == "matched"
    # A raw vendor key resembling a flattened path cannot establish that identity.
    unmarked = import_cad(exported.replace(b"os-mech/flattened-path/1", b"other"), format="step")
    assert all(r["identity"] == "ambiguous" for r in unmarked["occurrences"])
    assert (
        resolve_reference(unmarked["document"], _top(old["document"], right))["status"]
        == "ambiguous"
    )


def test_literal_slashes_tildes_and_uncertain_instance_ids_survive_repeated_export():
    names = ["arm/1", "arm~11", "arm~011", "arm~0011", "~2unresolved/jaw"]
    original = current = Assembly(
        dict(
            schema="os-mech/assembly/1",
            units="mm",
            parts={"jaw": box()},
            instances=[
                dict(id=key, part="jaw", frame=Frame(origin=(25 * i, 0, 0)).to_dict())
                for i, key in enumerate(names)
            ],
        )
    )
    refs = {name: _top(original, name) for name in names}
    for _ in range(2):
        packet = import_cad(current.step_bytes(), format="step")
        current = Assembly(packet["document"])
        assert current.frames() == original.frames()
        for name, ref in refs.items():
            expected = "ambiguous" if name.startswith("~2unresolved/") else "matched"
            assert resolve_reference(current, ref)["status"] == expected
        assert not compare_cad(original, current)["instances"]["changed"]


@pytest.mark.parametrize("identifier", [b"", b"b"])
def test_missing_or_repeated_occurrence_identity_withholds_binding_and_motion(identifier):
    ambiguous = _same_name([("a", 0), ("b", 25)], forced_id=identifier)
    stable = _same_name([("b", 25)])
    rows = ambiguous["occurrences"]
    assert len(rows) == 2 and all(row["identity"] == "ambiguous" for row in rows)
    assert all(row["path"][-1]["unique_id"] is False for row in rows)
    old_ref = _top(ambiguous["document"], rows[0]["id"])
    for packet in (ambiguous, stable):
        result = resolve_reference(packet["document"], old_ref)
        assert result["status"] == "ambiguous" and result["match"] is None
    new_ref = _top(stable["document"], "b")
    assert resolve_reference(ambiguous["document"], new_ref)["status"] == "ambiguous"
    diff = compare_cad(ambiguous, stable)
    assert diff["status"] == "unknown"
    assert diff["instances"]["ambiguous"]["after"] == ["b"]
    assert not any(diff["instances"][key] for key in ("added", "removed", "changed"))
