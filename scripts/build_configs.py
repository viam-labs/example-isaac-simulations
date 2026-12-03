"""Generate every example machine config from one description per cell.

A table or bin has to exist twice: as fixed props in Isaac (physics, camera
images) and as an `rdk:builtin:obstacle` (the motion planner and the 3D scene).
Writing both by hand lets them drift apart, so they come from here.

    uv run python scripts/build_configs.py          # write examples/*/*.json
    uv run python scripts/build_configs.py --check  # fail if a file is stale
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MODULE_VERSION = "0.0.7-rc4"

MODULE = {
    "type": "registry",
    "name": "isaac-sim",
    "module_id": "viam-labs:isaac-sim",
    "version": MODULE_VERSION,
    # the first boot outside the sandbox downloads Isaac Sim
    "first_run_timeout": "2h0m0s",
}

# MuJoCo's assets/meshes/bin.stl: a 150 x 150 x 80 mm open box, 5 mm walls and floor
BIN_MM = (150.0, 150.0, 80.0)
BIN_WALL_MM = 5.0


def world(props: list[dict], **extra) -> dict:
    return {
        "name": "sim-world",
        "api": "rdk:component:generic",
        "model": "viam-labs:isaac-sim:world",
        "attributes": {
            "headless": True,
            "livestream": False,
            "world_state_store": "world-state",
            **extra,
            "props": props,
        },
    }


def world_state() -> dict:
    return {"name": "world-state", "api": "rdk:service:world_state_store", "model": "rdk:builtin:builtin"}


def block(name, position, size, color, mass, friction=None, scale=None, yaw_wxyz=None) -> dict:
    """A loose cube prop. It is published to the world state store, so it moves in the 3D scene."""
    p = {"name": name, "type": "cube", "position": list(position), "size": size, "mass": mass, "color": list(color)}
    if scale:
        p["scale"] = list(scale)
    if yaw_wxyz:
        p["orientation_wxyz"] = list(yaw_wxyz)
    if friction is not None:
        p["static_friction"] = friction
        p["dynamic_friction"] = friction
    return p


def _boxes_to_parts(name, origin_mm, boxes, color):
    """boxes: (label, center_mm, size_mm) relative to origin_mm (frame origin).

    Returns the fixed props (meters, world frame) and the obstacle component."""
    props, geoms = [], []
    ox, oy, oz = origin_mm
    for label, (cx, cy, cz), (sx, sy, sz) in boxes:
        props.append(
            {
                "name": f"{name}_{label}" if label != name else name,
                "type": "cube",
                "fixed": True,
                "size": 1,
                "scale": [sx / 1000, sy / 1000, sz / 1000],
                "position": [round((ox + cx) / 1000, 5), round((oy + cy) / 1000, 5), round((oz + cz) / 1000, 5)],
                "color": list(color),
                # the obstacle below draws it in the 3D scene; publishing the prop too would draw it twice
                "world_state": False,
            }
        )
        geoms.append(
            {"type": "box", "x": sx, "y": sy, "z": sz, "label": label, "translation": {"x": cx, "y": cy, "z": cz}}
        )
    obstacle = {
        "name": name,
        "api": "rdk:component:generic",
        "model": "rdk:builtin:obstacle",
        "frame": {"parent": "world", "translation": {"x": ox, "y": oy, "z": oz}},
        "attributes": {"geometries": geoms},
    }
    return props, obstacle


def table(name, center_mm, size_mm, color):
    """MuJoCo's box obstacle: frame at the box centre."""
    return _boxes_to_parts(name, center_mm, [(name, (0, 0, 0), size_mm)], color)


def bin_(name, base_mm, color, scale=(1, 1, 1)):
    """MuJoCo's bin.stl obstacle: frame at the centre of the bin's underside."""
    sx, sy, sz = scale
    w, d, h = BIN_MM[0] * sx, BIN_MM[1] * sy, BIN_MM[2] * sz
    t = BIN_WALL_MM
    boxes = [
        ("floor", (0, 0, t / 2), (w, d, t)),
        ("wall-xn", (-(w - t) / 2, 0, h / 2), (t, d, h)),
        ("wall-xp", ((w - t) / 2, 0, h / 2), (t, d, h)),
        ("wall-yn", (0, -(d - t) / 2, h / 2), (w - 2 * t, t, h)),
        ("wall-yp", (0, (d - t) / 2, h / 2), (w - 2 * t, t, h)),
    ]
    return _boxes_to_parts(name, base_mm, boxes, color)


def camera(name, translation_mm, target_m, width=1280, height=720, **attrs) -> dict:
    return {
        "name": name,
        "api": "rdk:component:camera",
        "model": "viam-labs:isaac-sim:camera",
        "frame": {"parent": "world", "translation": dict(zip("xyz", translation_mm))},
        "attributes": {"world": "sim-world", "target": list(target_m), "width": width, "height": height, **attrs},
    }


def arm(asset, speed=30, accel=60, **attrs) -> dict:
    return {
        "name": "pick-arm",
        "api": "rdk:component:arm",
        "model": "viam-labs:isaac-sim:arm",
        "frame": {"parent": "world"},
        "attributes": {"world": "sim-world", "asset": asset, "max_joint_deg_s": speed, "max_joint_deg_s2": accel, **attrs},
    }


def gripper(asset, tcp_z_mm, **attrs) -> dict:
    return {
        "name": "pick-gripper",
        "api": "rdk:component:gripper",
        "model": "viam-labs:isaac-sim:gripper",
        "frame": {"parent": "pick-arm", "translation": {"x": 0, "y": 0, "z": tcp_z_mm}},
        "attributes": {"world": "sim-world", "arm": "pick-arm", "asset": asset, **attrs},
    }


def assemble(world_props, parts, components, services=(), modules=()) -> dict:
    props = list(world_props)
    obstacles = []
    for p, o in parts:
        props.extend(p)
        obstacles.append(o)
    return {
        "modules": [MODULE, *modules],
        "components": [world(props), *obstacles, *components],
        "services": [world_state(), *services],
    }


# ---------------------------------------------------------------- pick

RED = (1, 0, 0)
BIN_BLUE = (0.3, 0.5, 0.8)
TABLE_BROWN = (0.55, 0.45, 0.35)

# parked out of reach, like MuJoCo's; examples/pick/pick.py moves it in with set_prop_pose
PICK_BLOCK = block("pick_block", (2.5, 0, 0.02), 0.0313, RED, 0.03, friction=2.0)
LITE6_EE = "/World/pick_arm/gripper/uflite_gripper_link"


def lite6_pick() -> dict:
    return assemble(
        [PICK_BLOCK],
        [bin_("bin", (320, -220, 0), BIN_BLUE)],
        [
            arm("lite6", end_effector_prim=LITE6_EE),
            # 83.6 mm is the Isaac Lite6 gripper's grip point (MuJoCo: 81.1)
            gripper("lite6_gripper", 83.6, jaw_layout="wide", sensorless=True, grab_timeout_sec=20),
            camera("scene-cam", (1200, 1200, 1000), (0.3, 0, 0.15)),
        ],
    )


def ur5e_pick() -> dict:
    return assemble(
        [PICK_BLOCK],
        [
            table("table", (600, 0, -5), (800, 1200, 20), TABLE_BROWN),
            bin_("bin", (550, -350, 0), BIN_BLUE),
        ],
        [
            arm("ur5e"),
            # 134 mm is the Isaac 2F-85's grip point (MuJoCo: 155.8)
            gripper("robotiq_2f_85", 134),
            camera("scene-cam", (1800, 1500, 1200), (0.5, 0, 0.2)),
        ],
    )


CONFIGS = {
    "examples/pick/lite6-pick.json": lite6_pick,
    "examples/pick/ur5e-pick.json": ur5e_pick,
}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()
    stale = []
    for rel, fn in CONFIGS.items():
        text = json.dumps(fn(), indent=2) + "\n"
        path = ROOT / rel
        if args.check:
            if not path.exists() or path.read_text() != text:
                stale.append(rel)
            continue
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        print("wrote", rel)
    if stale:
        print("stale (run scripts/build_configs.py):", *stale, sep="\n  ")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
