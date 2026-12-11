"""Read the props the Isaac world publishes to a world state store and turn them into planner obstacles.

The motion planner never reads the world state store. Obstacles reach it only through the `world_state`
argument of `motion.move`. `obstacles_from_store` reads the store (the transforms the `viam-labs:isaac-sim`
world keeps current at about 5 Hz) and returns a `WorldState` you pass to `motion.move`:

    ws = await obstacles_from_store(robot, "world-state", exclude=("pick_block",))
    await motion.move(component_name="pick-gripper", destination=dest, world_state=ws)

Store name. This repo's configs name the store `world-state`, which is the default here. The module's own
default is `world_state_store`; use that if your machine's store has no other name.

What it takes. Every transform in the store whose parent frame is `world` and whose geometry is a box, sphere
or capsule. That includes shapes another tool drew in the store, not only the sim's props. Props of type `usd`
are published as bounding boxes unless they have a `collider`.

What it skips (each with a logged warning):
- meshes. The sim publishes binary PLY; the planner parses only ASCII PLY, so passing one fails the move.
- transforms whose parent is not `world`, such as `<prop>_visual` (the prop's primitive is already included).

Exclude the pick target and the held prop (`exclude`). The target blocks the final approach, so a grasp move
fails if it is left in. A held prop moves with the gripper, but its obstacle stays at the pose it had when you
built the WorldState, so it must be excluded too. Pairs of geometry already touching at the start of a move are
ignored by the planner for that move, which is not a way to handle held props. An untested alternative for the
approach only is a `CollisionSpecification` that `allows` (gripper frame, prop label); the arm's other links
then still avoid the prop.

Names. Geometry labels must be unique across the whole plan. A prop whose name equals a resource or frame name
on the robot (for example a prop named like an `rdk:builtin:obstacle`) is renamed `<name>_store` with a
warning; the helper cannot see other geometry labels, so keep prop names different from every frame name and
geometry label on the machine.

The store keeps transforms after the sim stops, so props from an earlier run stay obstacles. Poses lag the sim
by up to 1 / `world_state_sync_hz` seconds; wait after moving a prop, then build the WorldState.

Poses. A stored pose is already in the world frame, in mm, with an orientation vector in degrees, which is what
a `Pose` holds. The stored geometry `center` is an offset in the prop's own frame (non-zero for any prop that
has a `collider` centre or a bounding box that is not centred on its origin, not a rare case). The obstacle's
centre is pose position + R(pose orientation) * offset, using viam-sdk's spatialmath; the orientation passes
through unchanged. Not run against a live sim: unit tested only.
"""

from __future__ import annotations

import asyncio
import logging
from collections.abc import Iterable, Sequence

from viam.errors import ResourceNotFoundError
from viam.proto.common import Geometry, GeometriesInFrame, Pose, Transform, WorldState
from viam.services.worldstatestore import WorldStateStoreClient
from viam.spatialmath import Quaternion, Vector3

LOGGER = logging.getLogger(__name__)

WORLD_FRAME = "world"
DEFAULT_STORE_NAME = "world-state"  # this repo's configs; the module's default is "world_state_store"


def _has_offset(c: Pose) -> bool:
    return bool(c.x or c.y or c.z)


def _world_center(pose: Pose, center: Pose) -> Pose:
    """The geometry's centre in the world frame. The geometry centre has identity orientation, so the
    obstacle keeps the stored pose's orientation and only the offset needs rotating into the world."""
    x, y, z = pose.x, pose.y, pose.z
    if _has_offset(center):
        off = Quaternion.from_pose(pose).rotate_vector(Vector3(center.x, center.y, center.z))
        x, y, z = x + off.x, y + off.y, z + off.z
    if center.theta or center.o_x or center.o_y:
        LOGGER.warning("a stored geometry has a rotated centre; its rotation is ignored")
    return Pose(x=x, y=y, z=z, o_x=pose.o_x, o_y=pose.o_y, o_z=pose.o_z, theta=pose.theta)


def _unique(label: str, taken: set[str]) -> str:
    if label not in taken:
        return label
    n = 2
    while f"{label}_{n}" in taken:
        n += 1
    return f"{label}_{n}"


def obstacles_from_transforms(
    transforms: Iterable[Transform],
    exclude: Iterable[str] = (),
    reserved: Iterable[str] = (),
    extra_labels: Iterable[str] = (),
) -> WorldState:
    """The pure core: store transforms to a WorldState of world-frame obstacles. `reserved` are resource and
    frame names on the robot; a label equal to one is renamed `<label>_store`."""
    exclude_set = set(exclude)
    reserved_set = set(reserved)
    taken = set(extra_labels)
    ordered = sorted(transforms, key=lambda t: (t.reference_frame, bytes(t.uuid)))
    seen_names: list[str] = []
    out: list[Geometry] = []
    for t in ordered:
        label = t.physical_object.label or t.reference_frame
        seen_names.append(label)
        if label in exclude_set or t.reference_frame in exclude_set:
            continue
        kind = t.physical_object.WhichOneof("geometry_type")
        if kind == "mesh":
            LOGGER.warning("skipping %r: mesh geometry (the planner reads only ASCII PLY, the sim publishes binary)", label)
            continue
        if kind not in ("box", "sphere", "capsule"):
            LOGGER.warning("skipping %r: no box, sphere or capsule geometry", label)
            continue
        if t.pose_in_observer_frame.reference_frame != WORLD_FRAME:
            LOGGER.warning("skipping %r: parent frame is %r, not %r", label, t.pose_in_observer_frame.reference_frame, WORLD_FRAME)
            continue
        geo = Geometry()
        geo.CopyFrom(t.physical_object)
        geo.center.CopyFrom(_world_center(t.pose_in_observer_frame.pose, t.physical_object.center))
        wanted = label
        if label in reserved_set:
            wanted = f"{label}_store"
            LOGGER.warning("renaming store label %r to %r: it equals a resource or frame name on the robot", label, wanted)
        final = _unique(wanted, taken | reserved_set)
        if final != wanted:
            LOGGER.warning("duplicate obstacle label %r renamed %r", wanted, final)
        geo.label = final
        taken.add(final)
        out.append(geo)
    for name in exclude_set - set(seen_names) - {t.reference_frame for t in ordered}:
        LOGGER.warning("exclude name %r matched nothing in the store; labels present: %s", name, sorted(set(seen_names)))
    if not out:
        LOGGER.warning("no obstacles from the store; is the sim running and the world state store configured?")
        return WorldState()
    return WorldState(obstacles=[GeometriesInFrame(reference_frame=WORLD_FRAME, geometries=out)])


def _store_names(robot) -> list[str]:
    return sorted(n.name for n in robot.resource_names if n.subtype == "world_state_store")


async def obstacles_from_store(
    robot,
    store_name: str = DEFAULT_STORE_NAME,
    exclude: Sequence[str] = (),
    *,
    extra_labels: Iterable[str] = (),
) -> WorldState:
    """Read the world state store `store_name` and return a WorldState of obstacles for `motion.move`.
    `exclude` names props to leave out (the pick target and the held prop). `extra_labels` are labels of
    obstacles you add yourself, so a store label that matches one is renamed."""
    try:
        store = WorldStateStoreClient.from_robot(robot, store_name)
    except ResourceNotFoundError:
        present = _store_names(robot)
        raise RuntimeError(
            f"no world state store named {store_name!r} on this machine; stores present: {present or 'none'}. "
            "This repo's configs name it 'world-state'; the module's default name is 'world_state_store'. "
            "Add a service with api rdk:service:world_state_store and model rdk:builtin:builtin."
        ) from None
    uuids = await store.list_uuids()
    results = await asyncio.gather(*(store.get_transform(u) for u in uuids), return_exceptions=True)
    transforms = []
    for u, r in zip(uuids, results):
        if isinstance(r, BaseException):
            LOGGER.warning("transform %s left the store while reading; skipped (%s)", u.hex(), type(r).__name__)
            continue
        transforms.append(r)
    reserved = {n.name for n in robot.resource_names}
    return obstacles_from_transforms(transforms, exclude, reserved=reserved, extra_labels=extra_labels)
