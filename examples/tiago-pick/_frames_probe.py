"""Frame-system poses of the TIAGo limbs in tiago-base, with joints, for comparison with tiago.urdf."""
import asyncio, sys
from pathlib import Path
from viam.components.arm import Arm
from viam.services.motion import MotionClient
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import connect, parser  # noqa: E402

async def main():
    args = parser(__doc__).parse_args()
    robot = await connect(args, need=("left-arm", "torso"))
    try:
        motion = MotionClient.from_robot(robot, "builtin")
        for n in ("torso", "left-arm"):
            print(n, "joints", [round(v, 3) for v in (await Arm.from_robot(robot, n).get_joint_positions()).values])
        for n in ("torso", "left-arm", "left-gripper"):
            p = (await motion.get_pose(component_name=n, destination_frame="tiago-base")).pose
            print(f"{n} in tiago-base: ({p.x:.1f}, {p.y:.1f}, {p.z:.1f}) ov ({p.o_x:.2f}, {p.o_y:.2f}, {p.o_z:.2f}) th {p.theta:.1f}")
    finally:
        await robot.close()
asyncio.run(main())
