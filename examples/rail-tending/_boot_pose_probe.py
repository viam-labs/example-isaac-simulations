"""rc5 probe for #56: the attached UR5e boots at initial_joint_positions_deg and returns there on reset."""
import asyncio, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from viam.components.arm import Arm, JointPositions
from viam.components.generic import Generic
from common import connect, parser

async def main():
    args = parser("probe").parse_args()
    robot = await connect(args, need=("arm", "rail"))
    arm, rail, world = Arm.from_robot(robot, "arm"), Arm.from_robot(robot, "rail"), Generic.from_robot(robot, "sim-world")
    r = lambda j: [round(v, 1) for v in j.values]
    print("boot: arm", r(await arm.get_joint_positions()), "rail", r(await rail.get_joint_positions()))
    await arm.move_to_joint_positions(JointPositions(values=[-60, -100, 100, -90, -90, 0]))
    print("moved: arm", r(await arm.get_joint_positions()))
    await world.do_command({"command": "reset"}); await asyncio.sleep(2)
    print("after reset: arm", r(await arm.get_joint_positions()), "rail", r(await rail.get_joint_positions()))
    await robot.close()

asyncio.run(main())
