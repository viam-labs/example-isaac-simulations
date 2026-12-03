"""Mobile pick (Isaac Sim port of viam-mujoco-sim's examples/mobile-pick/mobile_pick.py): the mobile
manipulator of examples/mobile-pick/ridgeback-franka.json drives to table A, picks up the block, backs up,
turns left, drives to table B and sets the block down there.

Usage: uv run python examples/mobile-pick/mobile_pick.py <machine address> <api key id> <api key>

Differences from the MuJoCo script: the robot is Isaac's RidgebackFranka (a holonomic base with a Franka
Panda) instead of a Husky with a UR5e. Its base pose is in the frame system (the base-joints arm), so
every motion.move plans in the world frame; MuJoCo's base frame stays at the spawn pose, so its script
converts everything into the Husky's frame with odometry first. The drive is the same: forward 2000 mm,
pick, back 400 mm, spin 90 degrees left, forward 2000 mm, place.
"""

import asyncio
import sys
from pathlib import Path

from viam.components.base import Base
from viam.components.gripper import Gripper
from viam.components.movement_sensor import MovementSensor
from viam.proto.common import GeometriesInFrame, Geometry, Pose, PoseInFrame, RectangularPrism, Transform, Vector3, WorldState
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
TO_TABLE_A_MM = 2000  # the Ridgeback's front (480 mm ahead of its centre) stops 50 mm short of table A
BACK_UP_MM = 400  # then the arm clears table A while the base turns
TO_TABLE_B_MM = 2000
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


async def mobile_pick(world: World, base: Base, odometry: MovementSensor, gripper: Gripper, motion: MotionClient):
    tables = [
        Geometry(center=Pose(x=c[0], y=c[1], z=c[2], o_z=1), box=RectangularPrism(dims_mm=Vector3(x=s[0], y=s[1], z=s[2])), label=name)
        for name, (c, s) in TABLES.items()
    ]  # also obstacle components; listed here so the planner keeps the held block clear of them too

    async def block_mm() -> tuple[float, float, float]:
        position, _ = await world.prop_pose(BLOCK)
        x, y, z = (v * 1000 for v in position)
        return x, y, z

    async def move(x: float, y: float, z: float, step: str, held: bool = False) -> None:
        state = WorldState(obstacles=[GeometriesInFrame(reference_frame="world", geometries=tables)], transforms=[HELD] if held else [])
        if not await motion.move(component_name="gripper", destination=down(x, y, z, THETA_DEG), world_state=state):
            raise RuntimeError(f"motion.move failed: {step}")

    async def where(step: str) -> None:
        r = await odometry.get_readings()
        p = r["sim_position_m"]
        print(f"{step}: base at ({p['x'] * 1000:.0f}, {p['y'] * 1000:.0f}) mm, yaw {float(r['yaw_deg']):.0f} deg")

    await world.reset()
    await gripper.open()
    await where("start")
    await base.move_straight(TO_TABLE_A_MM, SPEED_MM_S)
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
    await base.move_straight(-BACK_UP_MM, SPEED_MM_S)
    await base.spin(90, 45)  # left: now facing world -x
    await base.move_straight(TO_TABLE_B_MM, SPEED_MM_S)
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
