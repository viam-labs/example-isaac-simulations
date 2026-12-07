"""Probe: does suction let go on world reset and on set_prop_pose while holding? (#58 weld / #61 native)"""
import asyncio, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from viam.components.gripper import Gripper
from viam.proto.common import GeometriesInFrame, WorldState
from viam.services.motion import MotionClient
from common import World, connect, down, parser
import _suction_test as d

async def main():
    args = parser("probe").parse_args()
    robot = await connect(args, need=("pick-arm", "pick-gripper"))
    world, g, motion = World(robot), Gripper.from_robot(robot, "pick-gripper"), MotionClient.from_robot(robot, "builtin")
    async def pose(n): return [round(v * 1000) for v in (await world.do({"command": "get_prop_pose", "prop": n}))["pose"]["position"]]
    async def move(x, y, z, held):
        st = WorldState(obstacles=[GeometriesInFrame(reference_frame="world", geometries=[])], transforms=[d.HELD] if held else [])
        await motion.move(component_name="pick-gripper", destination=down(x, y, z, 0), world_state=st)
    async def pick(n):
        x, y, z = await pose(n)
        top = z + d.SIZE_MM[2] / 2
        await move(x, y, top + 100, False); await move(x, y, top, False)
        await g.grab(); await asyncio.sleep(0.5)
        h = (await g.is_holding_something()).is_holding_something
        await move(x, y, top + 200, True); await asyncio.sleep(0.5)
        print(f"{n}: grabbed holding={h}, lifted to {await pose(n)}")
        return x, y, top
    await g.open()
    spawn = await pose("carton_1"); print("carton_1 spawn", spawn)
    x, y, top = await pick("carton_1")
    # (a) reset while holding
    await world.do({"command": "reset"}); await asyncio.sleep(2)
    print("after reset: holding", (await g.is_holding_something()).is_holding_something, "carton_1", await pose("carton_1"), "spawn", spawn)
    await move(x + 150, y, top + 300, False); await asyncio.sleep(1)
    print("arm moved away: carton_1", await pose("carton_1"))
    # (b) teleport while holding (first grab after a reset)
    try:
        x, y, top = await pick("carton_1")
    except Exception as e:
        print("GRAB AFTER RESET FAILED:", str(e)[:300]); await robot.close(); return
    await world.do({"command": "set_prop_pose", "prop": "carton_1", "position": [-0.45, 0.65, 0.051], "orientation_wxyz": [1, 0, 0, 0]})
    await asyncio.sleep(1)
    print("after set_prop_pose: holding", (await g.is_holding_something()).is_holding_something, "carton_1", await pose("carton_1"), "target (-450, 650, 51)")
    await move(x + 150, y, top + 300, False); await asyncio.sleep(1)
    print("arm moved away: carton_1", await pose("carton_1"))
    # (c) re-grab after reset works
    await world.do({"command": "reset"}); await asyncio.sleep(2)
    await pick("carton_2"); await g.open(); await asyncio.sleep(1)
    print("released carton_2:", await pose("carton_2"))
    await robot.close()

asyncio.run(main())
