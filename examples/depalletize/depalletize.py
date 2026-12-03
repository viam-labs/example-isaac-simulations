"""De-palletize (Isaac Sim port of viam-mujoco-sim's examples/depalletize/depalletize.py): carry the 12
cartons of examples/depalletize/depalletize.json from the pallet to the conveyor with the UR5e.

Usage: uv run python examples/depalletize/depalletize.py <machine address> <api key id> <api key>

Differences from the MuJoCo script: the UR5e carries a Robotiq 2F-85, not an ePick (viam-labs:isaac-sim
0.0.7-rc4 has no suction gripper), so it grips each carton's upper part from the sides instead of
stopping on its top; the cartons are 60 mm across the grasp and spaced for the fingers. Everything else is
the same: restack (park_props), then for each carton, top layer first, approach from above, grip, lift,
carry over the conveyor, lower, let go, check it landed on the belt, and move it off the belt's far end
with set_prop_pose (the conveyor does not move).

Every motion.move passes a WorldState: the cartons still on the pallet as obstacles, read with
get_prop_pose. The one being picked is left out only for the final straight-down approach, and the ones
under it only for the first 25 mm of a lift. While a carton is held it rides on the gripper as the
held_carton transform, so the planner keeps it clear too.
"""

import asyncio
import math
import sys
from pathlib import Path

from viam.components.gripper import Gripper
from viam.proto.common import GeometriesInFrame, Geometry, Pose, PoseInFrame, RectangularPrism, Transform, Vector3, WorldState
from viam.services.motion import MotionClient
from viam.spatialmath import Quaternion

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import World, connect, down, parser  # noqa: E402

CARTONS = [f"carton_{i}" for i in range(1, 13)]  # carton_1..6 are the top layer
SIZE_MM = (160, 60, 100)  # x, y (across the grasp), z
DROP_MM = (-550, 0)  # above the conveyor
CONVEYOR_TOP_MM = 460
CONVEYOR_MM = (300, 1000)  # its footprint, centred on DROP_MM
GRIP_BELOW_TOP_MM = 35  # the grip point this far below a carton's top
HELD_CENTRE_MM = SIZE_MM[2] / 2 - GRIP_BELOW_TOP_MM  # a held carton's centre, past the grip point
CARRY_Z_MM = 600  # grip-point height for carrying: a held carton clears the top layer
ABOVE_MM = 100  # approach and retreat height over a pick or drop
BREAKAWAY_MM = 25  # the first part of a lift, which ignores the cartons below
# Over the conveyor the hand is turned half a turn (the 2F-85 is symmetric): the shoulder swings 180 deg from
# the pallet, and keeping the hand's world twist at 0 made the planner unwind the wrist by up to 310 deg.
CONVEYOR_THETA_DEG = 180
THETA_DEG = 0  # measured: at theta 0 the 2F-85 opens (its y) along world y, across the carton's 60 mm side

HELD = Transform(
    reference_frame="held_carton",
    pose_in_observer_frame=PoseInFrame(reference_frame="pick-gripper", pose=Pose(z=HELD_CENTRE_MM, o_z=1)),
    physical_object=Geometry(
        center=Pose(o_z=1),
        # 4 mm shorter than the carton so it never touches what the carton sat on; in the gripper's frame
        # its long side lies along x, whatever THETA_DEG turns the tool to, so x and y swap with it
        box=RectangularPrism(dims_mm=Vector3(x=SIZE_MM[1], y=SIZE_MM[0], z=SIZE_MM[2] - 4) if THETA_DEG % 180
                             else Vector3(x=SIZE_MM[0], y=SIZE_MM[1], z=SIZE_MM[2] - 4)),
        label="held_carton",
    ),
)


def box(name: str, pose: dict) -> Geometry:
    """A carton, from its get_prop_pose pose, as a planner obstacle."""
    x, y, z = (v * 1000 for v in pose["position"])
    ov = Quaternion(*pose["orientation_wxyz"]).to_orientation_vector()
    center = Pose(x=x, y=y, z=z, o_x=ov.o_x, o_y=ov.o_y, o_z=ov.o_z, theta=math.degrees(ov.theta))
    return Geometry(center=center, box=RectangularPrism(dims_mm=Vector3(x=SIZE_MM[0], y=SIZE_MM[1], z=SIZE_MM[2])), label=name)


def parked(index: int) -> list[float]:
    """Off the conveyor's far end, two by two on the floor (m)."""
    return [-0.45 - 0.2 * (index % 2), 0.65 + 0.17 * (index // 2), SIZE_MM[2] / 2000 + 0.001]


async def depalletize(world: World, gripper: Gripper, motion: MotionClient) -> list[str]:
    """Move every carton to the conveyor; return the ones that missed it."""

    async def pose(name: str) -> dict:
        return (await world.do({"command": "get_prop_pose", "prop": name}))["pose"]

    async def move(x: float, y: float, z: float, obstacles: list[Geometry], held: bool, theta: float = THETA_DEG) -> None:
        state = WorldState(
            obstacles=[GeometriesInFrame(reference_frame="world", geometries=obstacles)],
            transforms=[HELD] if held else [],
        )
        await motion.move(component_name="pick-gripper", destination=down(x, y, z, theta), world_state=state)

    await gripper.open()  # let go of anything a stopped run left in the hand
    await world.do({"command": "park_props", "props": CARTONS})  # restack
    await asyncio.sleep(1.0)
    on_pallet = {name: await pose(name) for name in CARTONS}
    missed = []
    for index, name in enumerate(CARTONS):
        here = on_pallet.pop(name)
        x, y, z = (v * 1000 for v in here["position"])
        grip = z + SIZE_MM[2] / 2 - GRIP_BELOW_TOP_MM
        print(f"{name} ({'top' if index < 6 else 'bottom'} layer) at ({x:.0f}, {y:.0f}, {z:.0f}) mm")
        others = [box(n, p) for n, p in on_pallet.items()]
        beside = [  # the cartons the held one sits on are ignored while it breaks away from them
            box(n, p) for n, p in on_pallet.items()
            if p["position"][2] * 1000 > z - 1
            or abs(p["position"][0] * 1000 - x) > SIZE_MM[0] / 2
            or abs(p["position"][1] * 1000 - y) > SIZE_MM[1] / 2
        ]
        await move(x, y, grip + ABOVE_MM, [*others, box(name, here)], held=False)
        await move(x, y, grip, others, held=False)
        await gripper.grab()
        await asyncio.sleep(0.5)
        if not (await gripper.is_holding_something()).is_holding_something:
            raise RuntimeError(f"{name}: the gripper is not holding it")
        await move(x, y, grip + BREAKAWAY_MM, beside, held=True)
        await move(x, y, CARRY_Z_MM, others, held=True)
        drop_z = CONVEYOR_TOP_MM + SIZE_MM[2] - GRIP_BELOW_TOP_MM + 15  # let go 15 mm above the belt
        await move(*DROP_MM, drop_z + ABOVE_MM, others, held=True, theta=CONVEYOR_THETA_DEG)
        await move(*DROP_MM, drop_z, others, held=True, theta=CONVEYOR_THETA_DEG)
        await gripper.open()
        await asyncio.sleep(1.0)  # let the carton drop onto the belt before reading it back
        await move(*DROP_MM, drop_z + ABOVE_MM, others, held=False, theta=CONVEYOR_THETA_DEG)
        px, py, pz = (v * 1000 for v in (await pose(name))["position"])
        landed = (
            abs(px - DROP_MM[0]) < CONVEYOR_MM[0] / 2 and abs(py) < CONVEYOR_MM[1] / 2
            and abs(pz - (CONVEYOR_TOP_MM + SIZE_MM[2] / 2)) < 10
        )
        print(f"  {'on the conveyor' if landed else 'MISSED the conveyor'}: ({px:.0f}, {py:.0f}, {pz:.0f}) mm")
        if not landed:
            missed.append(name)
        # the stand-in for the belt moving: off its far end, clearing the drop spot
        await world.do({"command": "set_prop_pose", "prop": name, "position": parked(index), "orientation_wxyz": [1, 0, 0, 0]})
    return missed


async def main() -> None:
    args = parser(__doc__).parse_args()
    robot = await connect(args, need=("pick-arm", "pick-gripper"))
    gripper = Gripper.from_robot(robot, "pick-gripper")
    try:
        missed = await depalletize(World(robot), gripper, MotionClient.from_robot(robot, "builtin"))
    finally:
        await gripper.open()
        await robot.close()
    if missed:
        sys.exit(f"missed the conveyor: {missed}")
    print(f"all {len(CARTONS)} cartons on the conveyor")


if __name__ == "__main__":
    asyncio.run(main())
