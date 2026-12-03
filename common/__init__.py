"""Helpers shared by the example scripts: connecting and talking to the Isaac world."""

from __future__ import annotations

import argparse
import asyncio
import math

from viam.components.generic import Generic
from viam.proto.common import Pose, PoseInFrame
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions


def parser(description: str) -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument("address", help="machine address, e.g. my-machine-main.abc123.viam.cloud")
    ap.add_argument("api_key_id")
    ap.add_argument("api_key")
    return ap


async def connect(args) -> RobotClient:
    opts = RobotClient.Options.with_api_key(api_key=args.api_key, api_key_id=args.api_key_id)
    opts.dial_options = DialOptions.with_api_key(args.api_key, args.api_key_id)
    opts.dial_options.timeout = 60
    return await RobotClient.at_address(args.address, opts)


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
