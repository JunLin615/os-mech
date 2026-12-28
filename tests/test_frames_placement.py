"""Compare placed B-reps with independent geometry and transformed coordinates."""

import math
from itertools import product

import pytest
from OCP.BRep import BRep_Tool
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_VERTEX
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Shape

from os_mech._kernel import measure, volume
from os_mech._placement import place
from os_mech.errors import KernelError
from os_mech.frames import Frame
from os_mech.model import ModelError


def _vertices(shape):
    vertices = set()
    explorer = TopExp_Explorer(shape, TopAbs_VERTEX)
    while explorer.More():
        vertex = TopoDS.Vertex(explorer.Current())
        vertices.add(BRep_Tool.Pnt_s(vertex).Coord())
        explorer.Next()
    return vertices


def test_workplane_moves_a_copy_and_preserves_the_original():
    source = BRepPrimAPI_MakeBox(gp_Pnt(1, 2, 3), 2, 3, 5).Shape()
    pose = Frame((15, 10, 7), x=(0, 1, 0), z=(1, 0, 0))
    placed = place(source, pose.to_dict())
    expected = BRepPrimAPI_MakeBox(gp_Pnt(18, 11, 9), 5, 2, 3).Shape()
    assert not placed.IsPartner(source)
    assert _vertices(source) == set(product((1, 3), (2, 5), (3, 8)))
    assert volume(placed) == pytest.approx(30)
    assert measure(placed, expected)["interference_mm3"] == pytest.approx(30)


def test_oblique_rotation_and_inverse_match_all_box_vertices():
    source = BRepPrimAPI_MakeBox(2, 7, 9).Shape()
    pose = Frame.axis_angle((2, -5, 1), -49, (30, 0, -18))
    placed = place(source, pose.to_dict())
    restored = place(placed, pose.inverse().to_dict())
    corners = _vertices(placed)
    original = _vertices(restored)
    assert len(corners) == len(original) == 8
    for vertex in product((0, 2), (0, 7), (0, 9)):
        assert min(math.dist(pose.point(vertex), point) for point in corners) < 1e-12
        assert min(math.dist(vertex, point) for point in original) < 1e-12


def test_placement_preserves_curved_geometry_and_turns_local_z_into_world_x():
    source = BRepPrimAPI_MakeCylinder(2, 8).Shape()
    horizontal = Frame.axis_angle((0, 1, 0), 90, (10, 2, 1))
    placed = place(source, horizontal.to_dict())
    end_stop = BRepPrimAPI_MakeBox(gp_Pnt(19, 0, -1), 1, 4, 4).Shape()
    assert BRepCheck_Analyzer(placed).IsValid()
    assert volume(placed) == pytest.approx(32 * math.pi)
    assert measure(placed, end_stop)["gap_mm"] == pytest.approx(1)


def test_reject_scaled_axes_and_null_geometry():
    with pytest.raises(ModelError):
        place(TopoDS_Shape(), {**Frame().to_dict(), "x": [2, 0, 0]})
    with pytest.raises(KernelError) as caught:
        place(TopoDS_Shape(), Frame().to_dict())
    assert caught.value.code == "invalid_solid"
