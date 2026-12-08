"""TIAGo pick (Isaac Sim port of viam-mujoco-sim's examples/tiago-pick/tiago_pick.py): the TIAGo++ of
examples/tiago-pick/tiago-pick.json drives to the low table, looks at it with its head camera, picks the
block up with its left gripper, drives to the shelf and puts the block on it, in one client session.

Usage: uv run python examples/tiago-pick/tiago_pick.py <machine address> <api key id> <api key>

As in MuJoCo, the robot's limbs hang off tiago-base, whose frame stays at the spawn pose however far the
base drives, so every motion.move plans in the "tiago-base" frame: the block's and the tables' world poses
are moved into it with the base's odometry pose. The left arm is framed on the torso arm, so the torso's
lift is part of the left gripper's chain: the planner lowers or raises it with the arm (the script prints
the torso before and after each move). Differences from the MuJoCo script: the block and the robot are
read through this module's world and odometry, and the held block rides at the grasp point.
"""

import asyncio
import math
import sys
from pathlib import Path

from grpclib.exceptions import GRPCError
from viam.components.arm import Arm, JointPositions
from viam.components.base import Base
from viam.components.camera import Camera
from viam.components.gripper import Gripper
from viam.components.movement_sensor import MovementSensor
from viam.proto.common import (
    GeometriesInFrame,
    Geometry,
    Pose,
    PoseInFrame,
    RectangularPrism,
    Transform,
    Vector3,
    WorldState,
)
from viam.proto.service.motion import Constraints, LinearConstraint
from viam.services.motion import MotionClient

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import World, connect, parser  # noqa: E402

BLOCK = "block"
BLOCK_MM = 40
TABLES = {  # name: centre, size (mm) in the world, as in tiago-pick.json
    "table": ((0, 2650, 225), (800, 500, 450)),
    "shelf": ((-2650, 1300, 400), (500, 800, 800)),
}
SHELF_TOP_MM = 800
SPEED_MM_S = 300
TO_TABLE_MM = 2000
BACK_UP_MM = 400
TO_SHELF_MM = 2000
PLACE_MM = (-2500, 1400)  # on the shelf, 100 mm in from its near edge
ABOVE_MM = 120
# the block's obstacle while the gripper swings over it, padded on every side: with the bare block the open
# fingertips knocked it 60-130 mm away on the approach (cause not isolated; this margin and the straight
# descent stopped it)
BLOCK_CLEARANCE_MM = 40
# the table and the shelf get the same margin on their sides, except for the straight descents: swinging up
# over the shelf's front edge, the arm clipped it, stalled 18 degrees short and dropped the block (2 runs of 3;
# cause not isolated)
TABLE_CLEARANCE_MM = 40
DOWN = {"o_x": 0, "o_y": 0, "o_z": -1, "theta": 0}
CARRY_MM = (300, 250, 750)  # the carry pose in the tiago-base frame (+x forward): pulled in, to the left
LOOK_DOWN_DEG = -40  # the head's tilt to see the table
IMAGE = "tiago-table"
HELD = Transform(  # the held block, centred on the grasp point, 10 mm taller to cover a slip
    reference_frame="held_block",
    pose_in_observer_frame=PoseInFrame(reference_frame="left-gripper", pose=Pose(o_z=1)),
    physical_object=Geometry(
        center=Pose(o_z=1),  # RDK rejects a geometry without a centre pose
        box=RectangularPrism(dims_mm=Vector3(x=BLOCK_MM, y=BLOCK_MM, z=BLOCK_MM + 10)),
        label="held_block",
    ),
)


# the robot's own base, which the limbs' chain leaves out (they hang off tiago-base): tiago.urdf's chassis box
CHASSIS = Geometry(center=Pose(z=200, o_z=1), box=RectangularPrism(dims_mm=Vector3(x=600, y=500, z=180)), label="chassis")


def to_base(x: float, y: float, base: tuple[float, float, float]) -> tuple[float, float]:
    """A world point (mm) in the tiago-base frame (+x forward); base is the robot's world pose (x, y mm,
    heading rad counter-clockwise from world +x)."""
    bx, by, yaw = base
    dx, dy = x - bx, y - by
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def box(label: str, center, size, base) -> Geometry:
    """A world-aligned box (mm) as a planner obstacle in the tiago-base frame, labelled apart from the
    obstacle components' own geometry."""
    x, y = to_base(center[0], center[1], base)
    pose = Pose(x=x, y=y, z=center[2], o_z=1, theta=-math.degrees(base[2]))
    return Geometry(center=pose, box=RectangularPrism(dims_mm=Vector3(x=size[0], y=size[1], z=size[2])), label=f"{label}-near")


def on_shelf(x: float, y: float, z: float) -> bool:
    (cx, cy, _), (sx, sy, _) = TABLES["shelf"]
    return abs(x - cx) < (sx - BLOCK_MM) / 2 and abs(y - cy) < (sy - BLOCK_MM) / 2 and abs(z - (SHELF_TOP_MM + BLOCK_MM / 2)) < 5


async def base_pose(odometry: MovementSensor) -> tuple[float, float, float]:
    """The robot's world pose (x, y mm, heading rad)."""
    r = await odometry.get_readings()
    p = r["sim_position_m"]
    return p["x"] * 1000, p["y"] * 1000, math.radians(float(r["yaw_deg"]))


async def tiago_pick(world: World, base: Base, odometry: MovementSensor, torso: Arm, head: Arm, head_cam: Camera,
                     gripper: Gripper, motion: MotionClient) -> tuple[float, float, float]:
    async def block_mm() -> tuple[float, float, float]:
        position, _ = await world.prop_pose(BLOCK)
        x, y, z = (v * 1000 for v in position)
        return x, y, z

    async def move_base(bx: float, by: float, z: float, pose, step: str, *extra: Geometry, held: bool = False,
                        straight: bool = False) -> None:
        """The left gripper's grasp point to (bx, by, z) mm in the tiago-base frame, pointing down.
        straight: keep the grasp point on the line there (the descent and the lift: a joint-space path swept
        the open fingers through the block and knocked it 130 mm away)."""
        lift = (await torso.get_joint_positions()).values[0]
        pad = 0 if straight else 2 * TABLE_CLEARANCE_MM
        tables = [box(name, center, (size[0] + pad, size[1] + pad, size[2]), pose)
                  for name, (center, size) in TABLES.items()]
        state = WorldState(
            obstacles=[GeometriesInFrame(reference_frame="tiago-base", geometries=[CHASSIS, *tables, *extra])],
            transforms=[HELD] if held else [],
        )
        destination = PoseInFrame(reference_frame="tiago-base", pose=Pose(x=bx, y=by, z=z, **DOWN))
        for attempt in range(3):
            try:
                constraints = Constraints(linear_constraint=[LinearConstraint(line_tolerance_mm=5)]) if straight else None
                if not await motion.move(component_name="left-gripper", destination=destination, world_state=state,
                                         constraints=constraints):
                    raise RuntimeError(f"motion.move failed: {step}")
                break
            except GRPCError as e:
                # RDK's IK can land a joint a rounding error past its own limit (-120.0007 against
                # -120.00067 degrees) and then refuses the plan before the arm moves: plan again
                if "needs to be within range" not in str(e.message) or attempt == 2:
                    raise
                print(f"{step}: plan ended past a joint limit by a rounding error, planning again")
        print(f"{step}: torso {lift:.0f} -> {(await torso.get_joint_positions()).values[0]:.0f} mm")

    async def move(x: float, y: float, z: float, pose, step: str, *extra: Geometry, held: bool = False,
                   straight: bool = False) -> None:
        """The same, to world (x, y, z) mm."""
        await move_base(*to_base(x, y, pose), z, pose, step, *extra, held=held, straight=straight)

    await world.reset()
    await gripper.open()

    await base.move_straight(TO_TABLE_MM, SPEED_MM_S)
    pose = await base_pose(odometry)
    x, y, z = await block_mm()
    print(f"at the table: base at ({pose[0]:.0f}, {pose[1]:.0f}) mm, heading {math.degrees(pose[2]):.0f} deg, "
          f"block at ({x:.0f}, {y:.0f}, {z:.0f}) mm")
    await head.move_to_joint_positions(JointPositions(values=[0, LOOK_DOWN_DEG]))
    images, _ = await head_cam.get_images()
    path = f"{IMAGE}.{images[0].mime_type.split('/')[-1]}"
    await asyncio.to_thread(Path(path).write_bytes, images[0].data)
    print(f"saved the head camera's view of the table to {path}")
    if "--debug" not in sys.argv:
        await head.move_to_joint_positions(JointPositions(values=[0, 0]))

    # the block stays an obstacle until the last, straight-down approach
    await move(x, y, z + ABOVE_MM, pose, "above the block",
               box(BLOCK, (x, y, z), (BLOCK_MM + 2 * BLOCK_CLEARANCE_MM,) * 3, pose))
    if "--debug" in sys.argv:
        print("  above it: block at ({:.0f}, {:.0f}, {:.0f}) mm".format(*await block_mm()))
        g = (await motion.get_pose(component_name="left-gripper", destination_frame="tiago-base")).pose
        print(f"  above it: grasp point in tiago-base ({g.x:.0f}, {g.y:.0f}, {g.z:.0f})")
        images, _ = await head_cam.get_images()
        Path("tiago-above.jpeg").write_bytes(images[0].data)
    await move(x, y, z, pose, "down to the block", straight=True)
    if "--debug" in sys.argv:
        g = (await motion.get_pose(component_name="left-gripper", destination_frame="tiago-base")).pose
        bx, by = to_base(x, y, pose)
        print(f"  grasp point in tiago-base ({g.x:.0f}, {g.y:.0f}, {g.z:.0f}) ov ({g.o_x:.2f}, {g.o_y:.2f}, {g.o_z:.2f}) "
              f"th {g.theta:.0f}; block ({bx:.0f}, {by:.0f}, {z:.0f})")
        print("  before the grab: block at ({:.0f}, {:.0f}, {:.0f}) mm".format(*await block_mm()))
        images, _ = await head_cam.get_images()
        Path("tiago-grasp.jpeg").write_bytes(images[0].data)
    await gripper.grab()
    await asyncio.sleep(1.0)  # Grab returns at once; let the jaws close
    if not (await gripper.is_holding_something()).is_holding_something:
        raise RuntimeError("the gripper is not holding the block")
    print("after the grab: block at ({:.0f}, {:.0f}, {:.0f}) mm".format(*await block_mm()))
    await move(x, y, z + ABOVE_MM, pose, "lift the block", straight=True)
    lifted = await block_mm()
    print("after the lift: block at ({:.0f}, {:.0f}, {:.0f}) mm".format(*lifted))
    if lifted[2] < z + ABOVE_MM / 2:
        raise RuntimeError("the block did not come up with the gripper")
    await move_base(*CARRY_MM, pose, "pull in", held=True)

    await base.move_straight(-BACK_UP_MM, SPEED_MM_S)
    await base.spin(90, 45)  # left: now facing world -x
    await base.move_straight(TO_SHELF_MM, SPEED_MM_S)
    pose = await base_pose(odometry)
    print(f"at the shelf: base at ({pose[0]:.0f}, {pose[1]:.0f}) mm, heading {math.degrees(pose[2]):.0f} deg")
    x, y = PLACE_MM
    z = SHELF_TOP_MM + BLOCK_MM / 2
    await move(x, y, z + ABOVE_MM, pose, "above the shelf", held=True)
    await move(x, y, z + 2, pose, "down onto the shelf", straight=True)  # let go 2 mm above it
    await gripper.open()
    await asyncio.sleep(1.0)  # let the block settle before reading it back
    await move(x, y, z + ABOVE_MM, pose, "retreat from the shelf")
    return await block_mm()


async def main() -> None:
    debug = "--debug" in sys.argv
    if debug:
        sys.argv.remove("--debug")
    args = parser(__doc__).parse_args()
    if debug:
        sys.argv.append("--debug")
    robot = await connect(args, need=("tiago-base", "torso", "left-arm", "head", "head-cam", "left-gripper", "odometry"))
    try:
        x, y, z = await tiago_pick(
            World(robot), Base.from_robot(robot, "tiago-base"), MovementSensor.from_robot(robot, "odometry"),
            Arm.from_robot(robot, "torso"), Arm.from_robot(robot, "head"), Camera.from_robot(robot, "head-cam"),
            Gripper.from_robot(robot, "left-gripper"), MotionClient.from_robot(robot, "builtin"),
        )
    except Exception:
        images, _ = await Camera.from_robot(robot, "scene-cam").get_images()
        Path("tiago-failure.jpeg").write_bytes(images[0].data)
        print("saved the scene camera's view to tiago-failure.jpeg")
        raise
    finally:
        await robot.close()
    print(f"block at ({x:.0f}, {y:.0f}, {z:.0f}) mm")
    if not on_shelf(x, y, z):
        sys.exit("the block is not on the shelf")
    print("the block is on the shelf")


if __name__ == "__main__":
    asyncio.run(main())
