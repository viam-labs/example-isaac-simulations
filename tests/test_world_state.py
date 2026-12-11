"""Offline tests for common.world_state: fake transforms and a fake robot, no network, no simulation."""

from __future__ import annotations

import asyncio
import logging
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
from google.protobuf.json_format import MessageToDict, ParseDict
from viam.errors import ResourceNotFoundError
from viam.proto.common import Capsule, Geometry, Mesh, Pose, PoseInFrame, RectangularPrism, Sphere, Transform, Vector3, WorldState

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from common import world_state as ws  # noqa: E402

OFFSET = (100.0, 20.0, 5.0)


def box(label="blk", dims=(50, 60, 70), center=Pose(o_z=1)) -> Geometry:
    return Geometry(label=label, center=center, box=RectangularPrism(dims_mm=Vector3(x=dims[0], y=dims[1], z=dims[2])))


def tf(name="blk", pose=None, geo=None, parent="world", uuid=b"u1", metadata=None) -> Transform:
    t = Transform(
        uuid=uuid,
        reference_frame=name,
        pose_in_observer_frame=PoseInFrame(reference_frame=parent, pose=pose or Pose(x=10, y=20, z=30, o_z=1)),
        physical_object=geo or box(name),
    )
    if metadata:
        from viam.utils import dict_to_struct

        t.metadata.CopyFrom(dict_to_struct(metadata))
    return t


def geoms(state: WorldState) -> list[Geometry]:
    assert len(state.obstacles) <= 1
    return list(state.obstacles[0].geometries) if state.obstacles else []


def test_box_at_identity_keeps_pose_and_dims():
    out = ws.obstacles_from_transforms([tf()])
    assert out.obstacles[0].reference_frame == "world"
    assert not out.transforms
    (g,) = geoms(out)
    assert g.label == "blk"
    assert (g.center.x, g.center.y, g.center.z) == (10, 20, 30)
    assert (g.center.o_z, g.center.theta) == (1, 0)
    assert (g.box.dims_mm.x, g.box.dims_mm.y, g.box.dims_mm.z) == (50, 60, 70)


def test_sphere_and_capsule_kept():
    s = Geometry(label="ball", center=Pose(o_z=1), sphere=Sphere(radius_mm=25))
    c = Geometry(label="cap", center=Pose(o_z=1), capsule=Capsule(radius_mm=10, length_mm=80))
    out = geoms(ws.obstacles_from_transforms([tf("ball", geo=s, uuid=b"a"), tf("cap", geo=c, uuid=b"b")]))
    by = {g.label: g for g in out}
    assert by["ball"].sphere.radius_mm == 25
    assert (by["cap"].capsule.radius_mm, by["cap"].capsule.length_mm) == (10, 80)


# (pose orientation vector as the module publishes it, offset rotated into the world), hard-coded from the
# module's own quat_rotate (isaac-sim 0.0.7 spatial.py), not from an SDK round trip
POLE_CASES = {
    "upright_yaw37": ((0.0, 0.0, 1.0, 37.0), (67.827251, 76.154213, 5.0)),
    "tilt_1e-5_deg_yaw90": ((1.3962634e-07, -1.04719755e-07, 0.999999999999985, 90.0), (-19.999999, 99.999999, 5.000013)),
    "upside_down_yaw37": ((0.0, 0.0, -1.0, -143.0), (67.827251, -76.154213, -5.0)),
    "on_side_x90_yaw37": ((0.601815023152048, -0.798635510047293, 0.0, 90.0), (82.872626, 56.188325, 20.0)),
    "generic": ((0.490446862308347, 0.312199003444328, 0.813629926625285, 57.406724938983), (-23.168414, 97.895981, -17.452838)),
    "o_z_just_over_1_theta15": ((0.0, 0.0, 1.0000000000000002, 15.0), (91.416202, 45.200421, 5.0)),
}


@pytest.mark.parametrize("name", sorted(POLE_CASES))
def test_nonzero_center_rotates_with_the_prop(name):
    (ox, oy, oz, theta), want = POLE_CASES[name]
    pose = Pose(x=1000, y=-200, z=300, o_x=ox, o_y=oy, o_z=oz, theta=theta)
    g = box(center=Pose(x=OFFSET[0], y=OFFSET[1], z=OFFSET[2], o_z=1))
    (got,) = geoms(ws.obstacles_from_transforms([tf(pose=pose, geo=g)]))
    assert math.dist((got.center.x, got.center.y, got.center.z), (1000 + want[0], -200 + want[1], 300 + want[2])) < 0.01
    # orientation passes through exactly
    assert (got.center.o_x, got.center.o_y, got.center.o_z, got.center.theta) == (ox, oy, oz, theta)


def test_mesh_and_non_world_parent_skipped_with_warning(caplog):
    mesh = Geometry(label="blk_visual", center=Pose(o_z=1), mesh=Mesh(content_type="ply", mesh=b"ply\n"))
    ts = [tf(), tf("blk_visual", geo=mesh, parent="blk", uuid=b"v"), tf("kid", parent="blk", uuid=b"k")]
    with caplog.at_level(logging.WARNING):
        out = geoms(ws.obstacles_from_transforms(ts))
    assert [g.label for g in out] == ["blk"]
    text = caplog.text
    assert "blk_visual" in text and "mesh" in text and "kid" in text and "parent" in text


def test_invisible_collider_is_still_an_obstacle():
    # render mode "models" hides the primitive (metadata.invisible) but it is still the collision shape
    out = geoms(ws.obstacles_from_transforms([tf(metadata={"invisible": True})]))
    assert [g.label for g in out] == ["blk"]


def test_exclude_by_name_and_unknown_name_warns(caplog):
    ts = [tf("a", uuid=b"a"), tf("pick_block", uuid=b"b")]
    with caplog.at_level(logging.WARNING):
        out = geoms(ws.obstacles_from_transforms(ts, exclude=("pick_block", "pick_blok")))
    assert [g.label for g in out] == ["a"]
    assert "pick_blok" in caplog.text and "labels present" in caplog.text
    assert "'pick_block' matched nothing" not in caplog.text


def test_duplicate_labels_made_unique_and_deterministic():
    ts = [tf("x", uuid=b"2"), tf("x", uuid=b"1", pose=Pose(x=5, o_z=1))]
    a = geoms(ws.obstacles_from_transforms(ts))
    b = geoms(ws.obstacles_from_transforms(list(reversed(ts))))
    assert [g.label for g in a] == ["x", "x_2"] == [g.label for g in b]
    assert a[0].center.x == 5  # uuid order decides who keeps the plain name


def test_label_equal_to_robot_resource_is_renamed(caplog):
    with caplog.at_level(logging.WARNING):
        out = geoms(ws.obstacles_from_transforms([tf("table"), tf("ok", uuid=b"o")], reserved={"table", "pick-arm"}))
    assert sorted(g.label for g in out) == ["ok", "table_store"]
    assert "table" in caplog.text and "renaming" in caplog.text


def test_extra_labels_clash_renamed():
    (g,) = geoms(ws.obstacles_from_transforms([tf("shelf")], extra_labels=["shelf"]))
    assert g.label == "shelf_2"


def test_empty_store_returns_empty_world_state(caplog):
    with caplog.at_level(logging.WARNING):
        out = ws.obstacles_from_transforms([])
    assert not out.obstacles and not out.transforms
    assert "no obstacles" in caplog.text


def test_world_state_round_trips_through_proto_json():
    out = ws.obstacles_from_transforms([tf(), tf("b", uuid=b"b", pose=Pose(x=1, o_x=0.6, o_y=0.8, o_z=0, theta=33))])
    again = ParseDict(MessageToDict(out), WorldState())
    assert again == out


class FakeStore:
    def __init__(self, items):
        self.items = items

    async def list_uuids(self):
        return list(self.items)

    async def get_transform(self, uuid):
        v = self.items[uuid]
        if isinstance(v, Exception):
            raise v
        return v


def fake_robot(*names, store_names=()):
    res = [SimpleNamespace(name=n, subtype="arm") for n in names]
    res += [SimpleNamespace(name=n, subtype="world_state_store") for n in store_names]
    return SimpleNamespace(resource_names=res)


def test_obstacles_from_store_reads_and_tolerates_vanished_uuid(monkeypatch, caplog):
    store = FakeStore({b"1": tf("a", uuid=b"1"), b"2": RuntimeError("gone"), b"3": tf("table", uuid=b"3")})
    monkeypatch.setattr(ws.WorldStateStoreClient, "from_robot", staticmethod(lambda robot, name: store))
    robot = fake_robot("pick-arm", "table", store_names=["world-state"])
    with caplog.at_level(logging.WARNING):
        out = asyncio.run(ws.obstacles_from_store(robot, "world-state", exclude=()))
    assert sorted(g.label for g in geoms(out)) == ["a", "table_store"]
    assert "left the store" in caplog.text


def test_missing_store_error_names_stores_present(monkeypatch):
    def boom(robot, name):
        raise ResourceNotFoundError("world_state_store", name)

    monkeypatch.setattr(ws.WorldStateStoreClient, "from_robot", staticmethod(boom))
    robot = fake_robot("pick-arm", store_names=["world_state_store"])
    with pytest.raises(RuntimeError) as e:
        asyncio.run(ws.obstacles_from_store(robot, "world-state"))
    msg = str(e.value)
    assert "world-state" in msg and "world_state_store" in msg and "rdk:builtin:builtin" in msg
