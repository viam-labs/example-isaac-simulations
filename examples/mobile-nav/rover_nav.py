"""Rover navigation (Isaac Sim port of the map and goal runs of viam-mujoco-sim's
examples/mobile-nav/rover_avoid.py), for examples/mobile-nav/rover-nav.json: map the pen with nav-stack
SLAM while driving a lap, then send nav-stack navigation to a goal across the pen and report how close
the rover got.

Usage: uv run python examples/mobile-nav/rover_nav.py <machine address> <api key id> <api key> [--run map|goal ...]

Differences from the MuJoCo script: the rover is Isaac's Jetbot, which spawns facing world +x (MuJoCo's
rover faces +y), so nav-stack's map frame (origin at the spawn, +x the rover's forward there) is the world
frame in meters. The lap steers from the odometry sensor's readings and stops every 400 mm and after every
turn, since SLAM maps from scans taken at full stops (`map_when_still`); MuJoCo's lap drives continuously and
spins in place at each corner. There are no bumpers (the module has
no range sensor), so the depth, blind and surprise runs are not ported.
"""

import asyncio
import contextlib
import math
import sys
import time
from pathlib import Path

from viam.components.base import Base
from viam.components.movement_sensor import MovementSensor
from viam.proto.common import Vector3
from viam.services.navigation import NavigationClient
from viam.services.slam import SLAMClient

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common import World, connect, parser  # noqa: E402

MAP = "rover-pen"
GOAL_MM = (0.0, 1100.0)  # world: north of the spawn, past box-a's west side
GOAL_REACHED_MM = 300.0
LAP_MM = [(-600, 0), (-600, 1100), (1000, 1100), (1000, -900), (0, -900), (0, 0)]
LAP_SPEED_MM_S, SPIN_DEG_S = 150.0, 45.0
LEG_MM = 400  # the lap stops this often; SLAM maps from scans taken while stopped (map_when_still)
SETTLE_S = 1.5  # longer than nav-stack's 1 s dwell
GOAL_TIMEOUT_S = 180.0
MOVE_TIMEOUT_S = 60.0
LOCALIZE_TOLERANCE = (150.0, 10.0)  # mm, degrees from the spawn
TERMINAL = ("succeeded", "failed", "canceled")


def wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


async def rover_pose(odometry: MovementSensor) -> tuple[float, float, float]:
    """World pose (x, y mm, heading deg counter-clockwise from +x) from the odometry sensor."""
    r = await odometry.get_readings()
    p = r["sim_position_m"]
    return p["x"] * 1000, p["y"] * 1000, float(r["yaw_deg"])


async def turn_to(base: Base, odometry: MovementSensor, heading: float) -> None:
    deadline = time.monotonic() + MOVE_TIMEOUT_S
    while True:
        if time.monotonic() > deadline:
            await base.stop()
            raise RuntimeError(f"turn to {heading:.0f} deg timed out")
        _, _, theta = await rover_pose(odometry)
        error = wrap(heading - theta)
        if abs(error) < 2.0:
            break
        rate = 2.5 * error if abs(error) < 15 else math.copysign(SPIN_DEG_S, error)
        await base.set_velocity(Vector3(), Vector3(z=max(-SPIN_DEG_S, min(SPIN_DEG_S, rate))))
        await asyncio.sleep(0.05)
    await base.stop()


async def drive_to(base: Base, odometry: MovementSensor, x: float, y: float) -> None:
    """Turn to face (x, y) mm, then drive there, steering on the odometry."""
    x0, y0, _ = await rover_pose(odometry)
    await turn_to(base, odometry, math.degrees(math.atan2(y - y0, x - x0)))
    await asyncio.sleep(SETTLE_S)  # a scan after each turn too
    deadline = time.monotonic() + MOVE_TIMEOUT_S
    while True:
        if time.monotonic() > deadline:
            await base.stop()
            raise RuntimeError(f"drive to ({x:.0f}, {y:.0f}) mm timed out")
        px, py, theta = await rover_pose(odometry)
        dx, dy = x - px, y - py
        along = dx * math.cos(math.radians(theta)) + dy * math.sin(math.radians(theta))
        if math.hypot(dx, dy) < 30 or along < 0:
            break
        error = wrap(math.degrees(math.atan2(dy, dx)) - theta)
        await base.set_velocity(Vector3(y=min(LAP_SPEED_MM_S, max(50.0, along * 1.5))), Vector3(z=max(-30.0, min(30.0, 2 * error))))
        await asyncio.sleep(0.05)
    await base.stop()


async def map_run(world: World, base: Base, odometry: MovementSensor, slam: SLAMClient) -> str:  # noqa: D103
    await world.reset()
    with contextlib.suppress(Exception):  # no map yet
        await slam.do_command({"command": "delete_map", "map": MAP})
    started = time.monotonic()
    try:
        await slam.do_command({"command": "start_mapping", "map": MAP})
        await asyncio.sleep(SETTLE_S)  # a first scan at the spawn
        for x, y in LAP_MM:
            x0, y0, _ = await rover_pose(odometry)
            legs = max(1, math.ceil(math.dist((x0, y0), (x, y)) / LEG_MM))
            for i in range(1, legs + 1):  # stop every LEG_MM so SLAM gets a scan
                await drive_to(base, odometry, x0 + (x - x0) * i / legs, y0 + (y - y0) * i / legs)
                await asyncio.sleep(SETTLE_S)
        await turn_to(base, odometry, 0.0)
        await asyncio.sleep(SETTLE_S)
    finally:
        await base.stop()
    print("  end of the lap: " + await slam_vs_truth(slam, odometry), flush=True)
    await slam.do_command({"command": "save_map"})
    await slam.do_command({"command": "start_localizing", "map": MAP})
    return f"map: {MAP} saved after a {time.monotonic() - started:.0f} s lap"


async def localize_at_spawn(world: World, slam: SLAMClient) -> None:
    """Reset the world and put SLAM's pose at the spawn: after a reset, start_localizing alone keeps the last
    run's end pose (MuJoCo's localize_at_spawn)."""
    await world.reset()
    await slam.do_command({"command": "start_localizing", "map": MAP})
    await slam.do_command({"command": "set_initial_pose", "pose": {"x": 0, "y": 0, "theta": 0}, "refine": True})
    deadline = time.monotonic() + 15
    pose = None
    while time.monotonic() < deadline:
        pose = await slam.get_position()
        if math.hypot(pose.x, pose.y) < LOCALIZE_TOLERANCE[0] and abs(wrap(pose.theta)) < LOCALIZE_TOLERANCE[1]:
            return
        await asyncio.sleep(0.5)
    raise RuntimeError(f"SLAM did not localize at the spawn: pose {pose}")


async def slam_vs_truth(slam: SLAMClient, odometry: MovementSensor) -> str:
    s = await slam.get_position()
    x, y, h = await rover_pose(odometry)
    return f"SLAM ({s.x:.0f}, {s.y:.0f}, {s.theta:.0f} deg), truth ({x:.0f}, {y:.0f}, {h:.0f} deg)"


async def goal_run(world: World, base: Base, odometry: MovementSensor, slam: SLAMClient, nav: NavigationClient) -> tuple[str, bool]:
    await localize_at_spawn(world, slam)
    gx, gy = GOAL_MM[0] / 1000, GOAL_MM[1] / 1000  # the map frame is the world frame here
    await nav.do_command({"command": "navigate_to_point", "x": gx, "y": gy})
    started, seen_active, state = time.monotonic(), False, "timeout"
    try:
        while time.monotonic() - started < GOAL_TIMEOUT_S:
            status = await nav.do_command({"command": "get_status"})
            s = status.get("state")
            seen_active = seen_active or s in ("active", "suspended")
            if s in TERMINAL and seen_active:
                state = s
                break
            await asyncio.sleep(0.5)
        else:
            await nav.do_command({"command": "cancel"})
    finally:
        await base.stop()
    print("  at the end: " + await slam_vs_truth(slam, odometry), flush=True)
    x, y, _ = await rover_pose(odometry)
    off = math.dist((x, y), GOAL_MM)
    reached = off <= GOAL_REACHED_MM
    return (f"goal: {state} in {time.monotonic() - started:.0f} s, goal {'reached' if reached else 'NOT reached'} "
            f"(rover at ({x:.0f}, {y:.0f}) mm, {off:.0f} mm off)"), reached


async def main() -> None:
    ap = parser(__doc__)
    ap.add_argument("--run", nargs="+", choices=("map", "goal"), default=["map", "goal"])
    args = ap.parse_args()
    robot = await connect(args, need=("rover", "lidar", "odometry", "slam", "nav"))
    try:
        world, base = World(robot), Base.from_robot(robot, "rover")
        odometry = MovementSensor.from_robot(robot, "odometry")
        slam, nav = SLAMClient.from_robot(robot, "slam"), NavigationClient.from_robot(robot, "nav")
        ok = True
        for run in args.run:
            if run == "map":
                print(await map_run(world, base, odometry, slam), flush=True)
            else:
                line, reached = await goal_run(world, base, odometry, slam, nav)
                print(line, flush=True)
                ok = ok and reached
    finally:
        await robot.close()
    if not ok:
        sys.exit("the rover did not reach the goal")


if __name__ == "__main__":
    asyncio.run(main())
