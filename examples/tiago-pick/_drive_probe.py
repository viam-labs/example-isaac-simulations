"""Left-arm drive check: dynamics metadata, then hold the pose the cell stalled at."""
import asyncio, json, math, sys
from pathlib import Path
from viam.components.arm import Arm, JointPositions
from viam.components.base import Base
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import World, connect, parser  # noqa: E402
TARGET = [0.8812649, -0.6966389, 2.2059452, 1.9283344, -1.1336442, 0.6135185, 0.8066977]  # rad, from the second stall

async def main():
    at_table = '--at-table' in sys.argv
    if at_table: sys.argv.remove('--at-table')
    args = parser(__doc__).parse_args()
    if at_table: sys.argv.append('--at-table')
    robot = await connect(args, need=("left-arm", "torso", "tiago-base"))
    try:
        await World(robot).reset()
        arm = Arm.from_robot(robot, "left-arm")
        meta = await arm.do_command({"command": "dynamics_metadata"})
        print(json.dumps(meta, default=str)[:1500])
        if "--at-table" in sys.argv:
            await Base.from_robot(robot, "tiago-base").move_straight(2000, 300)
        await Arm.from_robot(robot, "torso").move_to_joint_positions(JointPositions(values=[344]))
        await arm.do_command({"command": "set_joint_targets_radians", "values": TARGET})
        for t in (1, 3, 6):
            await asyncio.sleep(t if t == 1 else 3 if t == 3 else 3)
            got = (await arm.do_command({"command": "get_joint_positions_radians"}))["values"]
            print(f"after ~{t}s error deg", [round(math.degrees(g - w), 2) for g, w in zip(got, TARGET)])
    finally:
        await robot.close()
asyncio.run(main())
