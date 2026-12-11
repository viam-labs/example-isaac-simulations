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
from grpclib import GRPCError, Status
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
    """items: uuid -> Transform, or an exception raised by get_transform. `gone` are uuids that vanish from
    the listing after the first list_uuids call."""

    def __init__(self, items, gone=(), list_error=None):
        self.items = items
        self.gone = set(gone)
        self.list_error = list_error
        self.lists = 0
        self.timeouts = []

    async def list_uuids(self, timeout=None):
        self.timeouts.append(timeout)
        if self.list_error:
            raise self.list_error
        self.lists += 1
        return [u for u in self.items if self.lists == 1 or u not in self.gone]

    async def get_transform(self, uuid, timeout=None):
        self.timeouts.append(timeout)
        v = self.items[uuid]
        if isinstance(v, BaseException):
            raise v
        return v


def fake_robot(*names, store_names=(), frames=None):
    res = [SimpleNamespace(name=n, subtype="arm") for n in names]
    res += [SimpleNamespace(name=n, subtype="world_state_store") for n in store_names]

    async def get_frame_system_config():
        if frames is None:
            raise RuntimeError("no frame system")
        return frames

    return SimpleNamespace(resource_names=res, get_frame_system_config=get_frame_system_config)


def run(store, monkeypatch, robot=None, *args, **kwargs):
    monkeypatch.setattr(ws.WorldStateStoreClient, "from_robot", staticmethod(lambda r, n: store))
    return asyncio.run(ws.obstacles_from_store(robot or fake_robot(store_names=["world-state"]), "world-state", *args, **kwargs))


def labels(state):
    return sorted(g.label for g in geoms(state))


def test_vanished_uuid_is_skipped_only_when_relisting_confirms(monkeypatch, caplog):
    store = FakeStore({b"1": tf("a", uuid=b"1"), b"2": GRPCError(Status.NOT_FOUND, "transform not found"), b"3": tf("c", uuid=b"3")}, gone={b"2"})
    with caplog.at_level(logging.WARNING):
        out = run(store, monkeypatch)
    assert labels(out) == ["a", "c"]
    assert "left the store" in caplog.text


def test_unavailable_store_raises_not_empty_world_state(monkeypatch):
    err = GRPCError(Status.UNAVAILABLE, "connection lost")
    store = FakeStore({b"1": tf("a", uuid=b"1"), b"2": err})  # the uuid is still listed: a real error
    with pytest.raises(RuntimeError, match="no WorldState built"):
        run(store, monkeypatch)


def test_timeout_on_read_raises(monkeypatch):
    store = FakeStore({b"1": asyncio.TimeoutError()})
    with pytest.raises(RuntimeError, match="no WorldState built"):
        run(store, monkeypatch)


def test_failed_read_and_failed_relist_raises(monkeypatch):
    class Flaky(FakeStore):
        async def list_uuids(self, timeout=None):
            self.lists += 1
            if self.lists > 1:
                raise GRPCError(Status.UNAVAILABLE, "down")
            return list(self.items)

    with pytest.raises(RuntimeError, match="could not list it again"):
        run(Flaky({b"1": GRPCError(Status.NOT_FOUND, "x")}), monkeypatch)


def test_cancelled_error_is_never_swallowed(monkeypatch):
    store = FakeStore({b"1": tf("a", uuid=b"1"), b"2": asyncio.CancelledError()})
    with pytest.raises(asyncio.CancelledError):
        run(store, monkeypatch)


def test_list_uuids_error_is_wrapped(monkeypatch):
    store = FakeStore({}, list_error=GRPCError(Status.UNAVAILABLE, "down"))
    with pytest.raises(RuntimeError, match="could not list world state store 'world-state'"):
        run(store, monkeypatch)


def test_timeout_is_passed_to_every_call(monkeypatch):
    store = FakeStore({b"1": tf("a", uuid=b"1")})
    run(store, monkeypatch, timeout=3.5)
    assert store.timeouts and set(store.timeouts) == {3.5}


def test_exclude_and_extra_labels_through_obstacles_from_store(monkeypatch):
    store = FakeStore({b"1": tf("pick_block", uuid=b"1"), b"2": tf("a", uuid=b"2"), b"3": tf("shelf", uuid=b"3")})
    out = run(store, monkeypatch, None, exclude=("pick_block",), extra_labels=["shelf"])
    assert labels(out) == ["a", "shelf_2"]


def test_exclude_matches_frame_name_when_label_differs():
    t = tf("blk", geo=box("other_label"))
    assert not geoms(ws.obstacles_from_transforms([t], exclude=("blk",)))
    assert not geoms(ws.obstacles_from_transforms([t], exclude=("other_label",)))


def test_label_falls_back_to_frame_name():
    t = tf("blk", geo=box(""))
    assert [g.label for g in geoms(ws.obstacles_from_transforms([t]))] == ["blk"]


def test_bare_string_exclude_is_a_type_error(monkeypatch):
    with pytest.raises(TypeError, match="not the string"):
        ws.obstacles_from_transforms([tf()], exclude="blk")
    with pytest.raises(TypeError, match="not the string"):
        run(FakeStore({}), monkeypatch, None, exclude="blk")


def test_zero_orientation_vector_gives_finite_centre():
    g = box(center=Pose(x=100, o_z=1))
    (got,) = geoms(ws.obstacles_from_transforms([tf(pose=Pose(x=5), geo=g)]))
    assert math.isfinite(got.center.x) and abs(got.center.x - 105) < 1e-9


def test_zero_orientation_vector_with_theta_rotates_about_z():
    g = box(center=Pose(x=100, o_z=1))
    (got,) = geoms(ws.obstacles_from_transforms([tf(pose=Pose(theta=90), geo=g)]))
    assert abs(got.center.x) < 1e-9 and abs(got.center.y - 100) < 1e-9


def test_centre_offset_in_z_only_is_applied():
    g = box(center=Pose(z=40, o_z=1))
    (got,) = geoms(ws.obstacles_from_transforms([tf(pose=Pose(z=10, o_z=1), geo=g)]))
    assert got.center.z == 50


def test_rotated_centre_warns(caplog):
    g = box(center=Pose(o_z=1, theta=30))
    with caplog.at_level(logging.WARNING):
        ws.obstacles_from_transforms([tf(geo=g)])
    assert "rotated centre" in caplog.text


def test_unsupported_geometry_kind_skipped(caplog):
    t = tf("x", geo=Geometry(label="x", center=Pose(o_z=1)))
    with caplog.at_level(logging.WARNING):
        out = ws.obstacles_from_transforms([t])
    assert not geoms(out) and "no box, sphere or capsule" in caplog.text


def test_everything_excluded_says_so_not_sim_down(caplog):
    with caplog.at_level(logging.WARNING):
        ws.obstacles_from_transforms([tf("pick_block")], exclude=("pick_block",))
    assert "all props excluded" in caplog.text and "is the sim running" not in caplog.text


def test_reserved_label_also_blocks_a_plain_duplicate():
    # a prop named "t_store" must not collide with the renamed "t" (which is renamed to "t_store_2")
    out = ws.obstacles_from_transforms([tf("t"), tf("t_store", uuid=b"2")], reserved={"t"})
    assert labels(out) == ["t_store", "t_store_2"]


def frame_part(name, links=()):
    from google.protobuf.struct_pb2 import Struct
    from viam.proto.robot import FrameSystemConfig

    k = Struct()
    if links:
        k.update({"links": [{"id": i} for i in links]})
    return FrameSystemConfig(frame=Transform(reference_frame=name), kinematics=k)


def test_reserved_names_include_origin_and_link_names():
    robot = fake_robot("pick-arm", frames=[frame_part("pick-arm", ["base", "wrist"]), frame_part("table", ["table"])])
    names = asyncio.run(ws._reserved_names(robot))
    assert {"pick-arm", "pick-arm:base", "pick-arm:wrist", "pick-arm_origin", "table:table", "table_origin"} <= names
    assert "floor" not in names and "base" not in names


def test_reserved_names_fall_back_softly(caplog):
    robot = fake_robot("pick-arm")  # get_frame_system_config raises
    with caplog.at_level(logging.WARNING):
        names = asyncio.run(ws._reserved_names(robot))
    assert names == {"pick-arm", "pick-arm_origin"} and "frame system config" in caplog.text


def test_store_label_equal_to_origin_name_is_renamed(monkeypatch):
    store = FakeStore({b"1": tf("cam_origin", uuid=b"1")})
    out = run(store, monkeypatch, fake_robot("cam", store_names=["world-state"]))
    assert labels(out) == ["cam_origin_store"]


def test_obstacles_from_store_reads_and_renames_table(monkeypatch):
    store = FakeStore({b"1": tf("a", uuid=b"1"), b"3": tf("table", uuid=b"3")})
    out = run(store, monkeypatch, fake_robot("pick-arm", "table", store_names=["world-state"]))
    assert labels(out) == ["a", "table_store"]


def test_missing_store_error_names_stores_present(monkeypatch):
    def boom(robot, name):
        raise ResourceNotFoundError("world_state_store", name)

    monkeypatch.setattr(ws.WorldStateStoreClient, "from_robot", staticmethod(boom))
    robot = fake_robot("pick-arm", store_names=["world_state_store"])
    with pytest.raises(RuntimeError) as e:
        asyncio.run(ws.obstacles_from_store(robot, "world-state"))
    msg = str(e.value)
    assert "world-state" in msg and "world_state_store" in msg and "rdk:builtin:builtin" in msg
    assert "stores present: ['world_state_store']" in msg


def test_missing_store_none_present(monkeypatch):
    def boom(robot, name):
        raise ResourceNotFoundError("world_state_store", name)

    monkeypatch.setattr(ws.WorldStateStoreClient, "from_robot", staticmethod(boom))
    with pytest.raises(RuntimeError, match="stores present: none"):
        asyncio.run(ws.obstacles_from_store(fake_robot("pick-arm"), "x"))


def test_rename_avoids_another_reserved_name():
    out = ws.obstacles_from_transforms([tf("t")], reserved={"t", "t_store"})
    assert labels(out) == ["t_store_2"]


def test_default_store_name_is_world_state(monkeypatch):
    seen = []
    monkeypatch.setattr(ws.WorldStateStoreClient, "from_robot", staticmethod(lambda r, n: seen.append(n) or FakeStore({})))
    asyncio.run(ws.obstacles_from_store(fake_robot()))
    assert seen == ["world-state"]
