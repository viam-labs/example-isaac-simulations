"""Pick the block and drop it in the bin, with the builtin motion service.

Works with both pick configs; pass --cell ur5e for ur5e-pick.json.

    uv run python examples/pick/pick.py <address> <api key id> <api key> [--cell lite6|ur5e]
"""

from __future__ import annotations

import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from viam.components.gripper import Gripper  # noqa: E402
from viam.services.motion import MotionClient  # noqa: E402

from common import World, connect, down, inside_bin, parser, settle  # noqa: E402

BLOCK_HALF_MM = 31.3 / 2
CELLS = {
    # where the block is placed (mm), the bin centre (mm), and the height of the surface they stand on
    # jaw_below_tcp_mm: how far the gripper's planning geometry reaches past its grip point; the grasp
    # stays that much (+5 mm) above the surface or the planner reports a collision with it
    "lite6": {"block": (250, 120), "bin": (320, -220), "surface_mm": 0, "jaw_below_tcp_mm": 0},
    "ur5e": {"block": (500, 150), "bin": (550, -350), "surface_mm": 5, "jaw_below_tcp_mm": 19},
}
APPROACH_MM = 100
CARRY_Z_MM = 200


async def main() -> int:
    ap = parser(__doc__)
    ap.add_argument("--cell", choices=sorted(CELLS), default="lite6")
    args = ap.parse_args()
    cell = CELLS[args.cell]
    surface = cell["surface_mm"]

    robot = await connect(args, need=("pick-arm", "pick-gripper"))
    try:
        world = World(robot)
        gripper = Gripper.from_robot(robot, "pick-gripper")
        motion = MotionClient.from_robot(robot, "builtin")

        async def move_to(x, y, z):
            await motion.move(component_name="pick-gripper", destination=down(x, y, z))

        print("reset and place the block")
        await world.reset()
        bx, by = cell["block"]
        await world.set_prop_pose("pick_block", (bx / 1000, by / 1000, (surface + BLOCK_HALF_MM + 1) / 1000))
        await settle(1.0)
        pos, _ = await world.prop_pose("pick_block")
        bx, by, bz = (v * 1000 for v in pos)
        bz = max(bz, surface + cell["jaw_below_tcp_mm"] + 5)
        print(f"block at ({bx:.0f}, {by:.0f}, {bz:.0f}) mm")

        await gripper.open()
        print("approach")
        await move_to(bx, by, bz + APPROACH_MM)
        await move_to(bx, by, bz)
        print("grab")
        await gripper.grab()
        await settle(0.5)
        # the sensorless Lite6 gripper's IsHoldingSomething errors in viam-labs:isaac-sim 0.0.7-rc4
        # ("Failed to get contact force matrix"), so only the 2F-85 cell checks the grasp here
        if args.cell != "lite6" and not (await gripper.is_holding_something()).is_holding_something:
            print("the gripper is not holding the block")
            return 1
        await move_to(bx, by, CARRY_Z_MM)

        cx, cy = cell["bin"]
        print("carry to the bin")
        await move_to(cx, cy, CARRY_Z_MM)
        await move_to(cx, cy, surface + 80 + 50)
        await gripper.open()
        await settle(1.0)
        await move_to(cx, cy, CARRY_Z_MM)

        pos, _ = await world.prop_pose("pick_block")
        ok = inside_bin(pos, cell["bin"], rim_z_mm=surface + 80)
        print("block", "IN the bin" if ok else f"NOT in the bin: {[round(v * 1000) for v in pos]} mm")
        return 0 if ok else 1
    finally:
        await robot.close()


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
