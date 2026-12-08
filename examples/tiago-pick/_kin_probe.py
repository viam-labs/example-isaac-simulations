"""Dump each TIAGo limb's served kinematics and end pose."""
import asyncio, sys
from pathlib import Path
from viam.components.arm import Arm
from viam.services.motion import MotionClient
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import connect, parser  # noqa: E402

async def main():
    args = parser(__doc__).parse_args()
    robot = await connect(args, need=("left-arm", "torso", "head", "base-joints"))
    try:
        motion = MotionClient.from_robot(robot, "builtin")
        for name in ("base-joints", "torso", "left-arm", "head"):
            a = Arm.from_robot(robot, name)
            k = await a.get_kinematics(); fmt, data = k[0], k[1]
            Path(f"docs/runs/tiago-kin-{name}.{'urdf' if fmt == 2 else 'json'}").write_bytes(data)
            e = await a.get_end_position()
            p = (await motion.get_pose(component_name=name, destination_frame="world")).pose
            print(f"{name}: format {fmt}, {len(data)} bytes; end_position ({e.x:.0f}, {e.y:.0f}, {e.z:.0f}) ov ({e.o_x:.2f},{e.o_y:.2f},{e.o_z:.2f}); frame-system world ({p.x:.0f}, {p.y:.0f}, {p.z:.0f})")
    finally:
        await robot.close()

asyncio.run(main())
