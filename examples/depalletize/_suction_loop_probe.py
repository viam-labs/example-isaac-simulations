"""Loop grab/open on carton_1 (with a reset every 5 cycles) to measure suction grab failures."""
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
    await g.open(); await world.do({"command": "reset"}); await asyncio.sleep(2)
    fails = 0
    for i in range(20):
        if i and i % 5 == 0:
            await world.do({"command": "reset"}); await asyncio.sleep(2); print("reset")
        x, y, z = await pose("carton_1"); top = z + d.SIZE_MM[2] / 2
        await move(x, y, top + 60, False); await move(x, y, top, False)
        try:
            await g.grab(); h = (await g.is_holding_something()).is_holding_something
            await move(x, y, top + 60, True)
            lifted = await pose("carton_1")
            await g.open(); await asyncio.sleep(1.0)
            print(f"cycle {i}: holding={h} lifted={lifted} dropped={await pose('carton_1')}")
            if not h: fails += 1
        except Exception as e:
            fails += 1; print(f"cycle {i}: FAILED {str(e)[:160]}")
            await world.do({"command": "reset"}); await asyncio.sleep(2)
    print(f"{fails}/20 failed")
    await robot.close()

asyncio.run(main())
