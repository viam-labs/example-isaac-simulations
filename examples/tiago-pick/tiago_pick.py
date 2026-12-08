"""TIAGo pick (Isaac Sim port of viam-mujoco-sim's examples/tiago-pick/tiago_pick.py): the TIAGo++ of
examples/tiago-pick/tiago-pick.json drives to the low table, looks at it with its head camera, picks the
block up with its left gripper, drives to the shelf and puts the block on it.

Usage: uv run python examples/tiago-pick/tiago_pick.py <machine address> <api key id> <api key>

Differences from the MuJoCo script: the base rides virtual x / y / yaw joints (the base-joints arm), so its
pose is in the frame system and every motion.move plans in the world frame, as in mobile_pick.py; MuJoCo's
base frame stays at the spawn pose, so its script converts everything into the base's frame with odometry
first. The route is the same (forward 2000 mm, pick, back 400 mm, turn 90 degrees left, forward 2000 mm,
place), each leg driven to its end pose closed loop on the odometry. The torso and the base joints are in
the left gripper's frame chain, so the motion planner moves them with the arm (the script prints the torso
before and after each move).
"""

import asyncio
import math
import sys
import time
from pathlib import Path

from viam.components.arm import Arm, JointPositions
from viam.components.base import Base
from viam.components.camera import Camera
from viam.components.gripper import Gripper
from viam.components.movement_sensor import MovementSensor
from viam.proto.common import Geometry, Pose, PoseInFrame, RectangularPrism, Transform, Vector3, WorldState
from viam.services.motion import MotionClient

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import World, connect, down, parser  # noqa: E402

BLOCK = "block"
BLOCK_MM = 40
TABLES = {  # centre, size (mm), as in tiago-pick.json
    "table": ((0, 2650, 225), (800, 500, 450)),
    "shelf": ((-2650, 1300, 400), (500, 800, 800)),
}
SHELF_TOP_MM = 800
PLACE_MM = (-2500, 1400)  # on the shelf, 100 mm in from its near edge
SPEED_MM_S = 300
# base poses (x, y mm, heading deg counter-clockwise from world +x): MuJoCo's legs from the spawn facing +y
AT_TABLE = (0, 2000, 90)  # forward 2000
BACKED_UP = (0, 1600, 90)  # back 400
TURNED = (0, 1600, 180)  # 90 degrees left
AT_SHELF = (-2000, 1600, 180)  # forward 2000
ABOVE_MM = 80
THETA_DEG = 0
LOOK_DOWN_DEG = -40  # the head's tilt to see the table
IMAGE = "tiago-table"
HELD = Transform(  # the held block, centred on the grasp point, 10 mm taller to cover a slip
    reference_frame="held_block",
    pose_in_observer_frame=PoseInFrame(reference_frame="left-gripper", pose=Pose(o_z=1)),
    physical_object=Geometry(center=Pose(o_z=1), box=RectangularPrism(dims_mm=Vector3(x=BLOCK_MM, y=BLOCK_MM, z=BLOCK_MM + 10)), label="held_block"),
)


def on_shelf(x: float, y: float, z: float) -> bool:
    (cx, cy, _), (sx, sy, _) = TABLES["shelf"]
    return abs(x - cx) < (sx - BLOCK_MM) / 2 and abs(y - cy) < (sy - BLOCK_MM) / 2 and abs(z - (SHELF_TOP_MM + BLOCK_MM / 2)) < 5


def wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


async def pose_of(odometry: MovementSensor) -> tuple[float, float, float]:
    r = await odometry.get_readings()
    p = r["sim_position_m"]
    return p["x"] * 1000, p["y"] * 1000, float(r["yaw_deg"])


async def drive_to(base: Base, odometry: MovementSensor, goal: tuple[float, float, float], timeout_s: float = 60) -> None:
    """Drive the holonomic base to a world pose, closed loop on the odometry (SetVelocity: linear.y is forward,
    linear.x right, angular.z left)."""
    gx, gy, gh = goal
    deadline = time.monotonic() + timeout_s
    try:
        while True:
            x, y, h = await pose_of(odometry)
            dx, dy, dh = gx - x, gy - y, wrap(gh - h)
            if math.hypot(dx, dy) < 5 and abs(dh) < 0.5:
                return
            if time.monotonic() > deadline:
                raise RuntimeError(f"drive to {goal} timed out at ({x:.0f}, {y:.0f}, {h:.0f})")
            c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
            forward, left = dx * c + dy * s, -dx * s + dy * c  # the error in the base's axes
            scale = min(1.0, SPEED_MM_S / max(1e-6, math.hypot(forward, left) * 1.5))
            await base.set_velocity(Vector3(x=-left * 1.5 * scale, y=forward * 1.5 * scale), Vector3(z=max(-45, min(45, 2 * dh))))
            await asyncio.sleep(0.05)
    finally:
        await base.stop()


async def tiago_pick(world: World, base: Base, odometry: MovementSensor, torso: Arm, head: Arm, head_cam: Camera,
                     gripper: Gripper, motion: MotionClient) -> tuple[float, float, float]:
    async def block_mm() -> tuple[float, float, float]:
        position, _ = await world.prop_pose(BLOCK)
        x, y, z = (v * 1000 for v in position)
        return x, y, z

    async def move(x: float, y: float, z: float, step: str, held: bool = False) -> None:
        # the table and shelf are obstacle components, which the planner already keeps the arm clear of
        lift = (await torso.get_joint_positions()).values[0]
        state = WorldState(transforms=[HELD] if held else [])
        if not await motion.move(component_name="left-gripper", destination=down(x, y, z, THETA_DEG), world_state=state):
            raise RuntimeError(f"motion.move failed: {step}")
        print(f"{step}: torso {lift:.0f} -> {(await torso.get_joint_positions()).values[0]:.0f} mm")

    async def where(step: str) -> None:
        x, y, h = await pose_of(odometry)
        print(f"{step}: base at ({x:.0f}, {y:.0f}) mm, yaw {h:.0f} deg")

    await world.reset()
    await gripper.open()
    await drive_to(base, odometry, AT_TABLE)
    await where("at the table")
    x, y, z = await block_mm()
    print(f"block at ({x:.0f}, {y:.0f}, {z:.0f}) mm")
    await head.move_to_joint_positions(JointPositions(values=[0, LOOK_DOWN_DEG]))
    images, _ = await head_cam.get_images()
    path = f"{IMAGE}.{images[0].mime_type.split('/')[-1]}"
    await asyncio.to_thread(Path(path).write_bytes, images[0].data)
    print(f"saved the head camera's view of the table to {path}")
    await head.move_to_joint_positions(JointPositions(values=[0, 0]))

    await move(x, y, z + ABOVE_MM, "above the block")
    await move(x, y, z, "down to the block")
    await gripper.grab()
    await asyncio.sleep(1.0)  # Grab returns at once; let the jaws close
    if not (await gripper.is_holding_something()).is_holding_something:
        raise RuntimeError("the gripper is not holding the block")
    await move(x, y, z + ABOVE_MM, "lift the block", held=True)

    await drive_to(base, odometry, BACKED_UP)
    await drive_to(base, odometry, TURNED)  # left: now facing world -x
    await drive_to(base, odometry, AT_SHELF)
    await where("at the shelf")
    x, y = PLACE_MM
    z = SHELF_TOP_MM + BLOCK_MM / 2
    await move(x, y, z + ABOVE_MM, "above the shelf", held=True)
    await move(x, y, z + 2, "down onto the shelf", held=True)  # let go 2 mm above it
    await gripper.open()
    await asyncio.sleep(1.0)  # let the block settle before reading it back
    await move(x, y, z + ABOVE_MM, "retreat from the shelf")
    return await block_mm()


async def main() -> None:
    args = parser(__doc__).parse_args()
    robot = await connect(args, need=("base-joints", "tiago-base", "torso", "left-arm", "head", "head-cam",
                                      "left-gripper", "odometry"))
    try:
        x, y, z = await tiago_pick(
            World(robot), Base.from_robot(robot, "tiago-base"), MovementSensor.from_robot(robot, "odometry"),
            Arm.from_robot(robot, "torso"), Arm.from_robot(robot, "head"), Camera.from_robot(robot, "head-cam"),
            Gripper.from_robot(robot, "left-gripper"), MotionClient.from_robot(robot, "builtin"),
        )
    finally:
        await robot.close()
    print(f"block at ({x:.0f}, {y:.0f}, {z:.0f}) mm")
    if not on_shelf(x, y, z):
        sys.exit("the block is not on the shelf")
    print("the block is on the shelf")


if __name__ == "__main__":
    asyncio.run(main())
