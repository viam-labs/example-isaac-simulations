"""Loop: grab+lift carton_1, then release it by world reset (even cycles) or set_prop_pose (odd); check it is free."""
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
    spawn = await pose("carton_1"); bad = 0
    for i in range(20):
        x, y, z = await pose("carton_1")
        if abs(x - spawn[0]) > 5 or abs(y - spawn[1]) > 5:
            await world.do({"command": "reset"}); await asyncio.sleep(2); x, y, z = await pose("carton_1")
        top = z + d.SIZE_MM[2] / 2
        await move(x, y, top + 60, False); await move(x, y, top, False)
        await g.grab(); held = (await g.is_holding_something()).is_holding_something
        await move(x, y, top + 150, True)
        if i % 2 == 0:
            await world.do({"command": "reset"}); want = spawn; how = "reset"
        else:
            await world.do({"command": "set_prop_pose", "prop": "carton_1", "position": [-0.45, 0.65, 0.051], "orientation_wxyz": [1, 0, 0, 0]}); want = [-450, 650, 50]; how = "teleport"
        h_after = (await g.is_holding_something()).is_holding_something
        at = await pose("carton_1")
        await move(x + 150, y, top + 250, False); await asyncio.sleep(0.5)
        later = await pose("carton_1")
        ok = held and not h_after and all(abs(at[k] - want[k]) < 10 for k in range(3)) and all(abs(later[k] - at[k]) < 10 for k in range(3))
        bad += not ok
        print(f"cycle {i} {how}: grabbed={held} holding_after={h_after} at={at} after_arm_moved={later} {'OK' if ok else 'BAD'}")
    print(f"{bad}/20 bad")
    await robot.close()

asyncio.run(main())
