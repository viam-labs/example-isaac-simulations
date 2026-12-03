"""Hand-over (Isaac Sim port of viam-mujoco-sim's examples/aloha-handover/aloha_handover.py): in
examples/aloha-handover/aloha-handover.json the left arm picks up the block and sets it down in the middle
of the table; the right arm picks it up from there and sets it down on its own side.

Usage: uv run python examples/aloha-handover/aloha_handover.py <machine address> <api key id> <api key>

Differences from the MuJoCo script: the arms are two Lite6 arms with their grippers (viam-labs:isaac-sim
has no ALOHA asset), 700 mm apart instead of 938, so the block starts 100 mm left of the middle and ends
100 mm right of it (MuJoCo: 200). The Lite6 gripper's IsHoldingSomething errors in 0.0.7-rc4, so the
script checks each grasp by the block's height after the lift instead. Everything else is the same: each
arm plans with the builtin motion service, gripper pointing straight down, in the world frame.
"""

import asyncio
import sys
from pathlib import Path

from viam.components.gripper import Gripper
from viam.services.motion import MotionClient

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import World, connect, down, parser  # noqa: E402

BLOCK = "block"
BLOCK_MM = 30
MIDDLE_MM = (0, 50)  # where the left arm sets the block down
RIGHT_MM = (100, 50)  # where the right arm sets it down
LEFT_CLEAR_MM = (-200, 150, 250)  # where the left gripper waits while the right arm works
ABOVE_MM = 100  # approach and retreat height above the grasp
GRASP_MM = BLOCK_MM / 2  # the Lite6 gripper's grip point at the block's centre


async def handover(world: World, grippers: dict[str, Gripper], motion: MotionClient) -> tuple[float, float, float]:
    """Pass the block left to middle, then middle to right; return where it ends (mm, world)."""

    async def block_mm() -> tuple[float, float, float]:
        position, _ = await world.prop_pose(BLOCK)
        x, y, z = (v * 1000 for v in position)
        return x, y, z

    async def move(side: str, x: float, y: float, z: float, step: str) -> None:
        if not await motion.move(component_name=f"{side}-gripper", destination=down(x, y, z)):
            raise RuntimeError(f"motion.move failed: {side} {step}")

    async def pick(side: str, x: float, y: float) -> None:
        await move(side, x, y, GRASP_MM + ABOVE_MM, "above the block")
        await move(side, x, y, GRASP_MM, "down to the block")
        await grippers[side].grab()
        await asyncio.sleep(1.0)  # let the jaws close
        await move(side, x, y, GRASP_MM + ABOVE_MM, "lift the block")
        if (await block_mm())[2] < BLOCK_MM:
            raise RuntimeError(f"the {side} gripper did not lift the block")

    async def place(side: str, x: float, y: float) -> None:
        await move(side, x, y, GRASP_MM + ABOVE_MM, "above the spot")
        await move(side, x, y, GRASP_MM + 2, "down onto the table")  # let go 2 mm above it
        await grippers[side].open()
        await asyncio.sleep(1.0)  # let the block settle
        await move(side, x, y, GRASP_MM + ABOVE_MM, "retreat")

    await world.reset()
    for gripper in grippers.values():
        await gripper.open()
    x, y, _ = await block_mm()
    print(f"block at ({x:.0f}, {y:.0f}) mm")
    await pick("left", x, y)
    await place("left", *MIDDLE_MM)
    # out of the right arm's way: the Lite6 grippers' planning boxes are wide, so further back than MuJoCo's
    await move("left", *LEFT_CLEAR_MM, "back to its side")
    x, y, z = await block_mm()
    print(f"left arm set it down at ({x:.0f}, {y:.0f}, {z:.0f}) mm")
    await pick("right", x, y)
    await place("right", *RIGHT_MM)
    return await block_mm()


async def main() -> None:
    args = parser(__doc__).parse_args()
    robot = await connect(args, need=("left-arm", "left-gripper", "right-arm", "right-gripper"))
    try:
        x, y, z = await handover(
            World(robot),
            {side: Gripper.from_robot(robot, f"{side}-gripper") for side in ("left", "right")},
            MotionClient.from_robot(robot, "builtin"),
        )
    finally:
        await robot.close()
    print(f"block at ({x:.0f}, {y:.0f}, {z:.0f}) mm")
    if abs(x - RIGHT_MM[0]) > 10 or abs(y - RIGHT_MM[1]) > 10 or abs(z - BLOCK_MM / 2) > 5:
        sys.exit("the block is not where the right arm put it")
    print("the block made it across")


if __name__ == "__main__":
    asyncio.run(main())
