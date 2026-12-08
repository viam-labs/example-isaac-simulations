"""Spike probe for the TIAGo++ cell: does every limb load, move and report a pose that matches the URDF?

Usage: uv run python examples/tiago-pick/_spike_probe.py <machine address> <api key id> <api key>
"""

import asyncio
import sys
from pathlib import Path

from viam.components.arm import Arm, JointPositions
from viam.components.base import Base
from viam.components.camera import Camera
from viam.components.gripper import Gripper
from viam.components.movement_sensor import MovementSensor
from viam.proto.common import Vector3
from viam.services.motion import MotionClient

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import World, connect, parser  # noqa: E402

LIMBS = ("base-joints", "torso", "left-arm", "right-arm", "head")


async def show(robot, motion, step):
    print(f"--- {step}")
    for name in LIMBS:
        j = await Arm.from_robot(robot, name).get_joint_positions()
        print(f"  {name}: {[round(v, 1) for v in j.values]}")
    for name in ("left-gripper", "right-gripper", "head-cam"):
        p = (await motion.get_pose(component_name=name, destination_frame="world")).pose
        print(f"  {name} in world: ({p.x:.0f}, {p.y:.0f}, {p.z:.0f}) mm, ov ({p.o_x:.2f}, {p.o_y:.2f}, {p.o_z:.2f}) th {p.theta:.0f}")


async def main() -> None:
    args = parser(__doc__).parse_args()
    robot = await connect(args, need=LIMBS + ("tiago-base", "left-gripper", "right-gripper", "head-cam", "odometry"))
    try:
        world = World(robot)
        motion = MotionClient.from_robot(robot, "builtin")
        await show(robot, motion, "boot")
        torso = Arm.from_robot(robot, "torso")
        await torso.move_to_joint_positions(JointPositions(values=[175]))
        await show(robot, motion, "torso to 175 mm")
        g = Gripper.from_robot(robot, "left-gripper")
        await g.open()
        await asyncio.sleep(1)
        print("left open, holding:", (await g.is_holding_something()).is_holding_something)
        await g.grab()
        await asyncio.sleep(1)
        print("left grab (empty), holding:", (await g.is_holding_something()).is_holding_something)
        head = Arm.from_robot(robot, "head")
        await head.move_to_joint_positions(JointPositions(values=[0, -40]))
        images, _ = await Camera.from_robot(robot, "head-cam").get_images()
        Path("docs/runs/tiago-head-cam.jpeg").write_bytes(images[0].data)
        print("saved docs/runs/tiago-head-cam.jpeg", images[0].mime_type)
        base = Base.from_robot(robot, "tiago-base")
        odo = MovementSensor.from_robot(robot, "odometry")
        await base.set_velocity(Vector3(y=300), Vector3())
        await asyncio.sleep(2)
        await base.stop()
        r = await odo.get_readings()
        print("after 2 s forward at 300 mm/s: odometry", {k: r[k] for k in ("sim_position_m", "yaw_deg") if k in r})
        await show(robot, motion, "after driving")
        await world.reset()
        await show(robot, motion, "after reset")
    finally:
        await robot.close()


if __name__ == "__main__":
    asyncio.run(main())
