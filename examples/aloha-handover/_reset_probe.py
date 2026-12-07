"""rc5 probe for #55: sensorless lite6 IsHoldingSomething before and after world reset."""
import asyncio, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from viam.components.generic import Generic
from viam.components.gripper import Gripper
from common import connect, parser

async def cycle(g, tag):
    await g.open(); a = (await g.is_holding_something()).is_holding_something
    await g.grab(); b = await g.is_holding_something()
    await g.open(); c = (await g.is_holding_something()).is_holding_something
    print(tag, g.name, "open:", a, "grab(empty):", b.is_holding_something, dict(b.meta) if b.meta else {}, "open:", c)

async def main():
    args = parser("probe").parse_args()
    robot = await connect(args)
    world = Generic.from_robot(robot, "sim-world")
    gs = [Gripper.from_robot(robot, n) for n in ("left-gripper", "right-gripper")]
    for g in gs: await cycle(g, "boot")
    for i in range(2):
        print("reset", await world.do_command({"command": "reset"}))
        await asyncio.sleep(3)
        for g in gs: await cycle(g, f"after reset {i+1}")
    await robot.close()

asyncio.run(main())
