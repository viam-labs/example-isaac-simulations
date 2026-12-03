"""Helpers shared by the example scripts: connecting and talking to the Isaac world."""

from __future__ import annotations

import argparse
import asyncio
import math

from viam.components.generic import Generic
from viam.proto.common import Pose, PoseInFrame
from viam.proto.robot import ResourceStatus
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions


def parser(description: str) -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument("address", help="machine address, e.g. my-machine-main.abc123.viam.cloud")
    ap.add_argument("api_key_id")
    ap.add_argument("api_key")
    return ap


async def connect(args, need: tuple[str, ...] = ()) -> RobotClient:
    """Connect, then wait until the sim is up and every resource in `need` exists and is ready."""
    opts = RobotClient.Options.with_api_key(api_key=args.api_key, api_key_id=args.api_key_id)
    opts.dial_options = DialOptions.with_api_key(args.api_key, args.api_key_id)
    opts.dial_options.timeout = 60
    for attempt in range(60):  # a sandbox that is still starting refuses connections for a minute or two
        try:
            robot = await RobotClient.at_address(args.address, opts)
            break
        except ConnectionError:
            if attempt == 0:
                print("waiting for the machine to come online")
            await asyncio.sleep(10)
    else:
        raise ConnectionError(f"could not reach {args.address}; is the simulation running?")
    await wait_ready(robot, need=need)
    return robot


async def wait_ready(robot: RobotClient, world: str = "sim-world", timeout_s: float = 600, need: tuple[str, ...] = ()) -> None:
    """Wait until Isaac has booted: the world answers `status`, and the machine has every resource it
    is configured with. A sim that just started, or whose world config just changed, takes a minute or two."""
    deadline = asyncio.get_running_loop().time() + timeout_s
    last = ""
    while True:
        try:
            await robot.refresh()
            gen = Generic.from_robot(robot, world)
            await gen.do_command({"command": "status"})
            status = await robot.get_machine_status()
            pending = sorted(
                r.name.name for r in status.resources
                if r.state != ResourceStatus.STATE_READY and r.name.type in ("component", "service")
            )
            present = {r.name.name for r in status.resources}
            pending += [n for n in need if n not in present]
            if not pending:
                return
            raise RuntimeError("not ready: " + ", ".join(pending))
        except Exception as e:  # not up yet
            msg = f"waiting for the simulation to boot ({e if isinstance(e, RuntimeError) else type(e).__name__})"
            if msg != last:
                print(msg)
                last = msg
        if asyncio.get_running_loop().time() > deadline:
            raise TimeoutError(f"{world} did not come up in {timeout_s:.0f} s; check the machine's LOGS tab")
        await asyncio.sleep(5)


class World:
    """The `sim-world` component's DoCommands."""

    def __init__(self, robot: RobotClient, name: str = "sim-world"):
        self.gen = Generic.from_robot(robot, name)

    async def reset(self):
        await self.gen.do_command({"command": "reset"})

    async def prop_pose(self, prop: str) -> tuple[list[float], list[float]]:
        """(position_m, orientation_wxyz) of a prop, in the world frame."""
        pose = (await self.gen.do_command({"command": "get_prop_pose", "prop": prop}))["pose"]
        return list(pose["position"]), list(pose["orientation_wxyz"])

    async def set_prop_pose(self, prop: str, position_m, yaw_deg: float = 0.0):
        h = math.radians(yaw_deg) / 2
        await self.gen.do_command(
            {"command": "set_prop_pose", "prop": prop, "position": list(position_m),
             "orientation_wxyz": [math.cos(h), 0, 0, math.sin(h)]}
        )


def down(x_mm: float, y_mm: float, z_mm: float, theta_deg: float = 0.0) -> PoseInFrame:
    """A tool-down pose in the world frame (the gripper's z axis points at the floor)."""
    return PoseInFrame(
        reference_frame="world",
        pose=Pose(x=x_mm, y=y_mm, z=z_mm, o_x=0, o_y=0, o_z=-1, theta=theta_deg),
    )


def inside_bin(pos_m, bin_center_mm, bin_size_mm=(150, 150)) -> bool:
    x, y = pos_m[0] * 1000, pos_m[1] * 1000
    return abs(x - bin_center_mm[0]) < bin_size_mm[0] / 2 and abs(y - bin_center_mm[1]) < bin_size_mm[1] / 2


async def settle(seconds: float = 0.5):
    await asyncio.sleep(seconds)
