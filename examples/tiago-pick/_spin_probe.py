"""Does the planar yaw joint turn? Spin from a fresh reset and read base-joints + odometry."""
import asyncio, sys
from pathlib import Path
from viam.components.arm import Arm
from viam.components.base import Base
from viam.components.movement_sensor import MovementSensor
from viam.proto.common import Vector3
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import World, connect, parser  # noqa: E402

async def main():
    args = parser(__doc__).parse_args()
    robot = await connect(args, need=("base-joints", "tiago-base", "odometry"))
    try:
        world, base = World(robot), Base.from_robot(robot, "tiago-base")
        bj, odo = Arm.from_robot(robot, "base-joints"), MovementSensor.from_robot(robot, "odometry")
        await world.reset()
        async def show(step):
            r = await odo.get_readings()
            print(step, "joints", [round(v, 1) for v in (await bj.get_joint_positions()).values], "odometry yaw", round(float(r["yaw_deg"]), 1))
        await show("start")
        for w, v in ((30, 0), (30, 200), (-30, 0)):
            await base.set_velocity(Vector3(y=v), Vector3(z=w)); await asyncio.sleep(3); await base.stop()
            await asyncio.sleep(0.5); await show(f"after 3 s at {w} deg/s, {v} mm/s:")
        await base.spin(45, 30)
        await show("after spin(45, 30):")
    finally:
        await robot.close()
asyncio.run(main())
