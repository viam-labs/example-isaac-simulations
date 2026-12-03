"""Mobile pick (Isaac Sim port of viam-mujoco-sim's examples/mobile-pick/mobile_pick.py): the mobile
manipulator of examples/mobile-pick/ridgeback-franka.json drives to table A, picks up the block, backs up,
turns left, drives to table B and sets the block down there.

Usage: uv run python examples/mobile-pick/mobile_pick.py <machine address> <api key id> <api key>

Differences from the MuJoCo script: the robot is Isaac's RidgebackFranka (a holonomic base with a Franka
Panda) instead of a Husky with a UR5e. Its base pose is in the frame system (the base-joints arm), so
every motion.move plans in the world frame; MuJoCo's base frame stays at the spawn pose, so its script
converts everything into the Husky's frame with odometry first. The route is the same (forward 2000 mm,
pick, back 400 mm, turn 90 degrees left, forward 2000 mm, place), but each leg drives to its end pose closed
loop on the odometry with the base's SetVelocity: the motion planner moves the base's x / y / yaw joints too
when it reaches for the block (they are in the gripper's frame chain), so legs measured from wherever the
base stopped would drift.
"""

import asyncio
import math
import sys
import time
from pathlib import Path

from viam.components.base import Base
from viam.components.gripper import Gripper
from viam.components.movement_sensor import MovementSensor
from viam.proto.common import Geometry, Pose, Vector3, PoseInFrame, RectangularPrism, Transform, Vector3, WorldState
from viam.services.motion import MotionClient

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import World, connect, down, parser  # noqa: E402

BLOCK = "block"
BLOCK_MM = 31.3
TABLES = {  # centre, size (mm)
    "table-a": ((0, 2780, 225), (800, 500, 450)),
    "table-b": ((-2780, 1600, 225), (500, 800, 450)),
}
TABLE_TOP_MM = 450
PLACE_MM = (-2780, 1600)  # on table B, 250 mm in from its near edge
SPEED_MM_S = 300
# base poses (x, y mm, heading deg counter-clockwise from world +x): MuJoCo's legs from the spawn facing +y
AT_TABLE_A = (0, 2000, 90)  # forward 2000: the Ridgeback's front (480 mm ahead of its centre) 50 mm short of table A
BACKED_UP = (0, 1600, 90)  # back 400, so the arm clears table A while the base turns
TURNED = (0, 1600, 180)  # 90 degrees left
AT_TABLE_B = (-2000, 1600, 180)  # forward 2000
ABOVE_MM = 100
THETA_DEG = 0  # the hand's twist about the vertical, tool pointing down
HELD = Transform(  # the held block, centred on the grip point, a little smaller than the block
    reference_frame="held_block",
    pose_in_observer_frame=PoseInFrame(reference_frame="gripper", pose=Pose(o_z=1)),
    physical_object=Geometry(center=Pose(o_z=1), box=RectangularPrism(dims_mm=Vector3(x=BLOCK_MM - 4, y=BLOCK_MM - 4, z=BLOCK_MM - 4)), label="held_block"),
)


def on_table_b(x: float, y: float, z: float) -> bool:
    (cx, cy, _), (sx, sy, _) = TABLES["table-b"]
    return abs(x - cx) < (sx - BLOCK_MM) / 2 and abs(y - cy) < (sy - BLOCK_MM) / 2 and abs(z - (TABLE_TOP_MM + BLOCK_MM / 2)) < 5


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


async def mobile_pick(world: World, base: Base, odometry: MovementSensor, gripper: Gripper, motion: MotionClient):
    async def block_mm() -> tuple[float, float, float]:
        position, _ = await world.prop_pose(BLOCK)
        x, y, z = (v * 1000 for v in position)
        return x, y, z

    async def move(x: float, y: float, z: float, step: str, held: bool = False) -> None:
        # the tables are obstacle components, which the planner already keeps the arm and held block clear of
        state = WorldState(transforms=[HELD] if held else [])
        if not await motion.move(component_name="gripper", destination=down(x, y, z, THETA_DEG), world_state=state):
            raise RuntimeError(f"motion.move failed: {step}")

    async def where(step: str) -> None:
        r = await odometry.get_readings()
        p = r["sim_position_m"]
        print(f"{step}: base at ({p['x'] * 1000:.0f}, {p['y'] * 1000:.0f}) mm, yaw {float(r['yaw_deg']):.0f} deg")

    await world.reset()
    await gripper.open()
    await where("start")
    await drive_to(base, odometry, AT_TABLE_A)
    await where("at table A")
    x, y, z = await block_mm()
    print(f"block at ({x:.0f}, {y:.0f}, {z:.0f}) mm")
    await move(x, y, z + ABOVE_MM, "above the block")
    await move(x, y, z, "down to the block")
    await gripper.grab()
    await asyncio.sleep(1.0)
    if not (await gripper.is_holding_something()).is_holding_something:
        raise RuntimeError("the gripper is not holding the block")
    await move(x, y, z + ABOVE_MM, "lift the block", held=True)
    await where("after the pick")
    await drive_to(base, odometry, BACKED_UP)
    await drive_to(base, odometry, TURNED)  # left: now facing world -x
    await drive_to(base, odometry, AT_TABLE_B)
    await where("at table B")
    x, y = PLACE_MM
    z = TABLE_TOP_MM + BLOCK_MM / 2
    await move(x, y, z + ABOVE_MM, "above table B", held=True)
    await move(x, y, z + 2, "down onto table B", held=True)  # let go 2 mm above the table
    await gripper.open()
    await asyncio.sleep(1.0)
    await move(x, y, z + ABOVE_MM, "retreat from table B")
    return await block_mm()


async def main() -> None:
    args = parser(__doc__).parse_args()
    robot = await connect(args, need=("base-joints", "base", "arm", "gripper", "odometry"))
    try:
        x, y, z = await mobile_pick(
            World(robot), Base.from_robot(robot, "base"), MovementSensor.from_robot(robot, "odometry"),
            Gripper.from_robot(robot, "gripper"), MotionClient.from_robot(robot, "builtin"),
        )
    finally:
        await robot.close()
    print(f"block at ({x:.0f}, {y:.0f}, {z:.0f}) mm")
    if not on_table_b(x, y, z):
        sys.exit("the block is not on table B")
    print("the block is on table B")


if __name__ == "__main__":
    asyncio.run(main())
