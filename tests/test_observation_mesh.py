"""Mesh isolation, singularities and unavailable exact geometry."""

import math

from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeSphere
from OCP.gp import gp_Pnt, gp_Vec
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

from os_mech import Frame, KernelError, _mesh, build
from os_mech.observation import observe, pick


def _part():
    return build(
        {
            "schema": "os-mech/design/1",
            "units": "mm",
            "features": [
                {"id": "pin", "op": "cylinder", "origin": [1, 2, 3], "radius": 10, "height": 5}
            ],
            "result": "pin",
        }
    )


def _cached_meshes(shape):
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    meshes = []
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        meshes.append(BRep_Tool.Triangulation_s(face, TopLoc_Location()))
        explorer.Next()
    return meshes


def test_meshing_and_picking_leave_source_triangulations_untouched():
    part = _part()
    before = part.report()
    assert _cached_meshes(part._shape) == [None] * 3
    packet = observe(part)
    pick(part, packet, instance=None, triangle=0, weights=(0.3, 0.3, 0.4))
    assert _cached_meshes(part._shape) == [None] * 3
    # A user's own mesh on the same shape must neither leak into the observation
    # nor be replaced by a later mesh request.
    BRepMesh_IncrementalMesh(part._shape, 0.01, False, math.radians(8), False)
    original = _cached_meshes(part._shape)
    counts = [mesh.NbTriangles() for mesh in original]
    assert observe(part) == packet
    assert _cached_meshes(part._shape) == original
    assert [mesh.NbTriangles() for mesh in original] == counts
    assert part.report() == before


def test_spherical_poles_do_not_emit_zero_area_or_inverted_triangles():
    shape = BRepPrimAPI_MakeSphere(8).Shape()
    packet, faces = _mesh.triangulate(
        shape, Frame.identity().to_dict(), deflection_mm=0.25, angle_deg=25
    )
    assert len(faces) == 1
    face = packet["faces"][0]
    raw = BRep_Tool.Triangulation_s(faces[0], TopLoc_Location())
    assert face["triangle_count"] + face["omitted_degenerate"] == raw.NbTriangles()
    for triangle in packet["triangles"]:
        a, b, c = (gp_Pnt(*packet["vertices_mm"][v]) for v in triangle)
        normal = gp_Vec(a, b).Crossed(gp_Vec(a, c))
        assert normal.Dot(gp_Vec(gp_Pnt(), a)) > 0
    assert _cached_meshes(shape) == [None]


def test_projection_failure_does_not_fall_back_to_a_triangle_point(monkeypatch):
    part = _part()
    packet = observe(part)

    def unavailable(*args):
        raise KernelError("projection_failed", "No closest point")

    monkeypatch.setattr(_mesh, "_query", unavailable)
    result = pick(part, packet, instance=None, triangle=0, weights=(0.25, 0.25, 0.5))
    assert result["status"] == "unknown"
    assert result["reason"] == "projection_failed"
    assert result["point_mm"] is result["normal"] is None
    assert result["error"]["code"] == "projection_failed"
    assert len(result["mesh_point_mm"]) == 3
