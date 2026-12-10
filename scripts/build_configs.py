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
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MODULE_VERSION = "0.0.7-rc6"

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
    # the walls and floor scale with the bin, as MuJoCo scales the whole mesh
    tx, ty, tz = BIN_WALL_MM * sx, BIN_WALL_MM * sy, BIN_WALL_MM * sz
    boxes = [
        ("floor", (0, 0, tz / 2), (w, d, tz)),
        ("wall-xn", (-(w - tx) / 2, 0, h / 2), (tx, d, h)),
        ("wall-xp", ((w - tx) / 2, 0, h / 2), (tx, d, h)),
        ("wall-yn", (0, -(d - ty) / 2, h / 2), (w - 2 * tx, ty, h)),
        ("wall-yp", (0, (d - ty) / 2, h / 2), (w - 2 * tx, ty, h)),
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


# tool-down over the table, elbow up (MuJoCo Menagerie's UR5e "home" keyframe). From all-zero joints the
# arm lies flat at table height and the planner's first IK answers swing it through the table.
UR5E_HOME_DEG = [-90, -90, 90, -90, -90, 0]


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
            arm("ur5e", initial_joint_positions_deg=UR5E_HOME_DEG),
            # 134 mm is the Isaac 2F-85's grip point (MuJoCo: 155.8)
            gripper("robotiq_2f_85", 134),
            camera("scene-cam", (1800, 1500, 1200), (0.5, 0, 0.2)),
        ],
    )


# ---------------------------------------------------------------- vision-pick

V_RED, V_BLUE = (0.85, 0.08, 0.08), (0.08, 0.15, 0.85)
SQUARE, RECT = (0.05, 0.05, 0.04), (0.08, 0.04, 0.04)
VISION_BLOCKS = [  # name, scale, position, orientation_wxyz: MuJoCo's vision-pick.json
    ("red_1", SQUARE, (0.38, -0.13, 0.025), (0.984808, 0, 0, 0.173648)),
    ("blue_1", RECT, (0.51, -0.135, 0.025), (0.953717, 0, 0, -0.300706)),
    ("red_2", RECT, (0.64, -0.125, 0.025), (0.866025, 0, 0, 0.5)),
    ("blue_2", SQUARE, (0.385, 0.0, 0.025), (0.996195, 0, 0, 0.087156)),
    ("red_3", SQUARE, (0.515, 0.005, 0.025), (0.991445, 0, 0, -0.130526)),
    ("blue_3", RECT, (0.635, -0.005, 0.025), (0.793353, 0, 0, 0.608761)),
    ("red_4", RECT, (0.38, 0.13, 0.025), (0.866025, 0, 0, -0.5)),
    ("blue_4", SQUARE, (0.51, 0.125, 0.025), (0.92388, 0, 0, 0.382683)),
]
VISION_MODULES = [
    {"type": "registry", "name": "devrel_shape-finder", "module_id": "devrel:shape-finder", "version": "0.2.1"},
    {"type": "registry", "name": "viam_detections-to-segments", "module_id": "viam:detections-to-segments", "version": "1.4.0"},
    {"type": "registry", "name": "viam_obstacles-pointcloud", "module_id": "viam:obstacles-pointcloud", "version": "0.2.1"},
    {"type": "registry", "name": "viam-labs_grasp-pose", "module_id": "viam-labs:grasp-pose", "version": "0.1.0"},
]
PARALLEL_2F85 = {
    "type": "parallel", "max_opening_mm": 85, "finger_depth_mm": 40, "finger_width_mm": 22,
    # MuJoCo's 2F-85 opens along the gripper frame's x; Isaac's opens along y (measured: a 40 x 80 block
    # grasped with the tracker's pose closed the jaw to 9.9 deg across its 80 mm side; turned 90 deg, 22.5 deg)
    "finger_thickness_mm": 8, "opening_axis": "y",
}


def tracker(name, vision, grip) -> dict:
    return {
        "name": name,
        "api": "rdk:component:pose_tracker",
        "model": "viam-labs:grasp-pose:top-down",
        "attributes": {"vision": vision, "camera": "wrist-cam", "support_z_mm": 5, "gripper": grip},
    }


def vision_pick() -> dict:
    blocks = [
        block(n, pos, 1, V_RED if n.startswith("red") else V_BLUE, 0.1, scale=s, yaw_wxyz=q) | {"static_friction": 1.5}
        for n, s, pos, q in VISION_BLOCKS
    ]
    wrist = {
        "name": "wrist-cam",
        "api": "rdk:component:camera",
        "model": "viam-labs:isaac-sim:camera",
        # rides the flange like MuJoCo's, 150 mm out rather than 100: at 100 the Isaac 2F-85's body is in
        # the bottom of the view and obstacles-pointcloud merges it with the block under it.
        # parent_prim makes Isaac carry the camera with the same link the frame names.
        "frame": {"parent": "pick-arm", "translation": {"x": 0, "y": 150, "z": 30}},
        "attributes": {
            "world": "sim-world", "parent_prim": "/World/pick_arm/wrist_3_link",
            "depth": True, "width": 640, "height": 480,
        },
    }
    services = [
        {"name": "shapes", "api": "rdk:service:vision", "model": "devrel:shape-finder:detector",
         "attributes": {"camera_name": "wrist-cam"}},
        {"name": "shape-segments", "api": "rdk:service:vision", "model": "viam:vision:detections-to-segments",
         "attributes": {"detector_name": "shapes", "camera_name": "wrist-cam", "mean_k": 10, "sigma": 1.25,
                        "confidence_threshold_pct": 0.5}},
        {"name": "objects", "api": "rdk:service:vision", "model": "viam:obstacles-pointcloud:obstacles-pointcloud",
         "attributes": {"camera_name": "wrist-cam", "max_dist_from_plane_mm": 10, "min_points_in_plane": 2000,
                        "min_points_in_segment": 100}},
    ]
    return assemble(
        blocks,
        [
            table("table", (500, 0, -5), (900, 1300, 20), (0.6, 0.6, 0.62)),
            bin_("red-bin", (380, -450, 5), (0.8, 0.3, 0.3), scale=(1.5, 1.5, 1)),
            bin_("blue-bin", (620, -450, 5), (0.3, 0.45, 0.8), scale=(1.5, 1.5, 1)),
            bin_("clear-bin", (500, 450, 5), (0.5, 0.5, 0.5), scale=(1.5, 1.5, 1)),
        ],
        [
            # MuJoCo runs this arm at 60/120. In Isaac the UR5e's 28 N·m wrist lags at 60 deg/s on descents
            # with the elbow folded (x < 400 mm), tilts the hand onto the table and stalls; 30/60 tracks.
            arm("ur5e", speed=30, accel=60, initial_joint_positions_deg=UR5E_HOME_DEG),
            gripper("robotiq_2f_85", 134),
            wrist,
            camera("scene-cam", (1700, -1300, 1300), (0.5, 0, 0.1)),
            tracker("shape-grasps", "shape-segments", PARALLEL_2F85),
            tracker("object-grasps", "objects", PARALLEL_2F85),
        ],
        services=services,
        modules=VISION_MODULES,
    )


# ---------------------------------------------------------------- gantry-sort

# Robot files the module must read from the machine's disk (its URDF importer reads local files only) ship
# from assets/<name>/ as archive packages. Every config names them through asset() and asset_path(), so moving
# them to another delivery (for example a public file registry item) is a change here only.
# scripts/upload_assets.py uploads a new version: bump it here after uploading.
DEFAULT_ASSET_ORG = "e497f37c-0f94-45d3-9ed8-abee2497fc07"  # Education
# ISAAC_EXAMPLES_ASSET_ORG=<org id> regenerates the configs to read the assets from your own organization's
# packages (see "Robot files (assets)" in the README). --check ignores it and compares against the default.
ASSET_ORG = os.environ.get("ISAAC_EXAMPLES_ASSET_ORG") or DEFAULT_ASSET_ORG
ASSETS = {"gantry": "0.0.3", "rail-ur5e": "0.0.1", "tiago": "0.0.4"}  # assets/<name>/ -> package isaac-example-<name> version


def asset(name: str) -> dict:
    """The packages entry that puts assets/<name>/ on the machine."""
    return {"name": f"isaac-example-{name}", "package": f"{ASSET_ORG}/isaac-example-{name}", "type": "archive",
            "version": ASSETS[name]}


def asset_path(name: str, file: str) -> str:
    # the archive type is required: a bare ${packages.NAME} means an ml_model package
    return "${packages.archive.isaac-example-%s}/%s" % (name, file)


# MuJoCo's gantry model and ePick have no counterpart in viam-labs:isaac-sim 0.0.7-rc4. The gantry here is
# assets/gantry/gantry.urdf loaded as an arm (three prismatic joints), with a two-finger hand in the same
# URDF standing in for the suction cup.
G_RED, G_BLUE = (0.8, 0.2, 0.2), (0.2, 0.35, 0.8)


def gantry_sort() -> dict:
    blocks = []
    for i, y in enumerate((-0.27, -0.09, 0.09, 0.27), start=1):
        blocks.append(block(f"red_{i}", (-0.075, y, 0.43), 0.06, G_RED, 0.3))
        blocks.append(block(f"blue_{i}", (0.075, y, 0.43), 0.06, G_BLUE, 0.3))
    gantry = {
        "name": "gantry",
        "api": "rdk:component:arm",
        "model": "viam-labs:isaac-sim:arm",
        # the corner the axes are measured from: MuJoCo's gantry frame, the tool point with every axis at 0
        "frame": {"parent": "world", "translation": {"x": -500, "y": -400, "z": 1050}},
        "attributes": {
            "world": "sim-world",
            "usd_path": asset_path("gantry", "gantry.urdf"),
            "urdf_fix_base": True,
            "joint_names": ["x_joint", "y_joint", "z_joint"],
            "end_effector_prim": "/World/gantry/tool0",
            "visual_models": True,
        },
    }
    hand = {
        "name": "hand",
        "api": "rdk:component:gripper",
        "model": "viam-labs:isaac-sim:gripper",
        "frame": {"parent": "gantry"},
        "attributes": {
            "world": "sim-world", "arm": "gantry",
            "joint_names": ["left_finger_joint", "right_finger_joint"],
            "open_position": 0.045, "closed_position": 0.0,
            # the default 2000/100 squeezes too softly to lift a 0.3 kg block: it stays on the table
            "drive_stiffness": 50000, "drive_damping": 1000,
        },
    }
    cfg = assemble(
        blocks,
        [
            table("table", (0, 0, 200), (1000, 800, 400), TABLE_BROWN),
            bin_("red-bin", (-350, 0, 400), (0.8, 0.3, 0.3), scale=(2, 2, 1.5)),
            bin_("blue-bin", (350, 0, 400), (0.3, 0.45, 0.8), scale=(2, 2, 1.5)),
        ],
        [gantry, hand, camera("scene-cam", (2000, -1800, 1800), (0, 0, 0.5))],
    )
    cfg["packages"] = [asset("gantry")]
    return cfg


# ---------------------------------------------------------------- depalletize

# MuJoCo's cartons are 190 x 150 x 150 mm, packed 8 mm apart, and its ePick lifts them by their tops.
# viam-labs:isaac-sim 0.0.7-rc4 has no suction gripper, so the UR5e carries its 2F-85, which opens to
# 85 mm: the cartons here are 60 mm across the grasp (world y), spaced so the fingers fit between them, and
# 100 mm tall and 0.3 kg so a finger grip holds them square and they stand when let go (190 x 70 x 150 mm,
# 1 kg cartons slipped and tipped over on the belt; 0.5 kg ones still turned in the grip).
CARTON_MM = (160, 60, 100)
CARTON_X_M, CARTON_Y_M = (0.41, 0.59), (-0.13, 0.0, 0.13)
CARTON_Z_M = (0.294, 0.194)  # layer centres: top, bottom (the pallet is 144 mm tall)
CARTON_COLORS = ((0.62, 0.47, 0.3), (0.78, 0.62, 0.42))


def cartons() -> list[dict]:
    out, i = [], 0
    for z in CARTON_Z_M:
        for x in CARTON_X_M:
            for y in CARTON_Y_M:
                i += 1
                out.append(block(f"carton_{i}", (x, y, z), 1, CARTON_COLORS[i % 2], 0.3, friction=2.0,
                                 scale=[v / 1000 for v in CARTON_MM]))
    return out


def depalletize() -> dict:
    ur5e = arm("ur5e", initial_joint_positions_deg=UR5E_HOME_DEG)
    ur5e["frame"]["translation"] = {"x": 0, "y": 0, "z": 400}  # on the pedestal, as in MuJoCo
    return assemble(
        cartons(),
        [
            table("pedestal", (0, 0, 200), (200, 200, 400), (0.35, 0.35, 0.38)),
            table("pallet", (500, 0, 72), (400, 600, 144), (0.5, 0.38, 0.25)),
            table("conveyor", (-550, 0, 230), (300, 1000, 460), (0.2, 0.22, 0.25)),
        ],
        [
            ur5e,
            gripper("robotiq_2f_85", 134),
            camera("scene-cam", (1900, -1600, 1600), (-0.1, 0.2, 0.4)),
        ],
    )


# ---------------------------------------------------------------- aloha-handover

# MuJoCo's ALOHA is one robot file with two ViperX 300 S limbs 938 mm apart. viam-labs:isaac-sim has no
# ALOHA asset, so two Lite6 arms with their grippers face each other across the table instead, 700 mm
# apart (a Lite6 reaches about 440 mm, so the hand-over spot in the middle is 350 mm from each).
ALOHA_BASE_X_MM = 350


def side_arm(side: str, x_mm: float, yaw_deg: float) -> list[dict]:
    name = f"{side}-arm"
    a = arm("lite6", end_effector_prim=f"/World/{side}_arm/gripper/uflite_gripper_link")
    a["name"] = name
    a["frame"] = {"parent": "world", "translation": {"x": x_mm, "y": 0, "z": 0}}
    if yaw_deg:
        a["frame"]["orientation"] = {"type": "ov_degrees", "value": {"x": 0, "y": 0, "z": 1, "th": yaw_deg}}
    g = gripper("lite6_gripper", 83.6, jaw_layout="wide", sensorless=True, grab_timeout_sec=20)
    g["name"] = f"{side}-gripper"
    g["frame"]["parent"] = name
    g["attributes"]["arm"] = name
    return [a, g]


def aloha_handover() -> dict:
    return assemble(
        [block("block", (-0.1, 0.05, 0.016), 0.03, RED, 0.03, friction=2.0)],
        [table("table", (0, 0, -10), (1400, 800, 20), TABLE_BROWN)],
        [
            *side_arm("left", -ALOHA_BASE_X_MM, 0),
            *side_arm("right", ALOHA_BASE_X_MM, 180),
            camera("scene-cam", (0, -1400, 900), (0, 0.05, 0.1)),
        ],
    )


# ---------------------------------------------------------------- mobile-pick

# MuJoCo's cell is a UR5e on a Clearpath Husky. viam-labs:isaac-sim has neither a Husky nor a way to
# mount a known arm on a moving base, but it drives Isaac's RidgebackFranka (a holonomic base with a
# Franka Panda, one USD from the Isaac asset server): one arm component loads the USD and owns the base's
# virtual x / y / yaw joints, the base drives those joints, and the Franka and its hand attach to the same
# articulation. The x / y / yaw arm serves ridgeback_planar.urdf as its kinematics, so the Franka's frame
# follows the base in the frame system and the 3D scene (MuJoCo's stays at the spawn pose).
ISAAC_ASSETS = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.0/Isaac"
RIDGEBACK_USD = ISAAC_ASSETS + "/Robots/Clearpath/RidgebackFranka/ridgeback_franka.usd"
RIDGEBACK_KINEMATICS = (
    "https://raw.githubusercontent.com/viam-modules/viam-isaac-sim/" + MODULE_VERSION + "/kinematics/ridgeback_planar.urdf"
)
RIDGEBACK_PRIM = "/World/ridgeback"
FRANKA_TCP_MM = 103.4  # panda_hand to the fingertips' centre
YAW_90 = {"type": "ov_degrees", "value": {"x": 0, "y": 0, "z": 1, "th": 90}}


def mobile_pick() -> dict:
    base_joints = {
        "name": "base-joints",
        "api": "rdk:component:arm",
        "model": "viam-labs:isaac-sim:arm",
        # spawned facing world +y, like MuJoCo's Husky
        "frame": {"parent": "world", "orientation": YAW_90},
        "attributes": {
            "world": "sim-world", "usd_path": RIDGEBACK_USD, "prim_path": RIDGEBACK_PRIM,
            "joint_names": ["dummy_base_prismatic_x_joint", "dummy_base_prismatic_y_joint", "dummy_base_revolute_z_joint"],
            "fixed_base_link": "world", "kinematics_url": RIDGEBACK_KINEMATICS,
            "end_effector_prim": RIDGEBACK_PRIM + "/base_link",
        },
    }
    base = {
        "name": "base",
        "api": "rdk:component:base",
        "model": "viam-labs:isaac-sim:base",
        "depends_on": ["base-joints"],
        "attributes": {
            "world": "sim-world", "prim_path": RIDGEBACK_PRIM,
            "planar_joints": ["dummy_base_prismatic_x_joint", "dummy_base_prismatic_y_joint", "dummy_base_revolute_z_joint"],
            "max_linear_mps": 0.5, "max_angular_rps": 1.0,
        },
    }
    franka = {
        "name": "arm",
        "api": "rdk:component:arm",
        "model": "viam-labs:isaac-sim:arm",
        "depends_on": ["base-joints"],
        # the Franka's base on the Ridgeback (ridgeback_planar.urdf: +0.30 m forward, +0.28 m up)
        "frame": {"parent": "base-joints", "translation": {"x": 300, "y": 0, "z": 280}},
        "attributes": {
            "world": "sim-world", "prim_path": RIDGEBACK_PRIM,
            "joint_names": [f"panda_joint{i}" for i in range(1, 8)],
            "end_effector_prim": RIDGEBACK_PRIM + "/panda_hand",
            "max_joint_deg_s": 30, "max_joint_deg_s2": 60, "visual_models": True,
        },
    }
    hand = {
        "name": "gripper",
        "api": "rdk:component:gripper",
        "model": "viam-labs:isaac-sim:gripper",
        "frame": {"parent": "arm", "translation": {"x": 0, "y": 0, "z": FRANKA_TCP_MM}},
        "attributes": {
            "world": "sim-world", "arm": "arm",
            "joint_names": ["panda_finger_joint1", "panda_finger_joint2"],
            "open_position": 0.04, "closed_position": 0.0,
        },
    }
    odometry = {
        "name": "odometry",
        "api": "rdk:component:movement_sensor",
        "model": "viam-labs:isaac-sim:movement_sensor",
        "attributes": {"world": "sim-world", "prim_path": RIDGEBACK_PRIM + "/base_link", "velocity_frame": "base"},
    }
    return assemble(
        [block("block", (0, 2.78, 0.4657), 0.0313, RED, 0.03, friction=2.0)],
        [
            table("table-a", (0, 2780, 225), (800, 500, 450), TABLE_BROWN),
            table("table-b", (-2780, 1600, 225), (500, 800, 450), (0.35, 0.45, 0.55)),
        ],
        [base_joints, base, franka, hand, odometry, camera("scene-cam", (1500, -1500, 3000), (-1.2, 1.6, 0.3))],
    )


# ---------------------------------------------------------------- mobile-nav

# MuJoCo's rover is a Viam Rover; viam-labs:isaac-sim's only wheeled base preset is NVIDIA's Jetbot, so the
# Jetbot drives the same 3 m pen. The walls and boxes are fixed props (the lidar's rays hit them) and
# obstacles (the 3D scene). nav-stack is the registry module MuJoCo's cell uses, pinned.
NAV_STACK = {"type": "registry", "name": "viam-labs_nav-stack", "module_id": "viam-labs:nav-stack", "version": "1.3.1"}
PEN = [  # name, centre, size (mm), colour: MuJoCo's rover-nav.json
    ("wall-n", (0, 1500, 200), (3000, 40, 400), (0.8, 0.8, 0.8)),
    ("wall-s", (0, -1500, 200), (3000, 40, 400), (0.7, 0.7, 0.8)),
    ("wall-e", (1500, 0, 200), (40, 3040, 400), (0.8, 0.7, 0.7)),
    ("wall-w", (-1500, 0, 200), (40, 3040, 400), (0.7, 0.8, 0.7)),
    ("box-a", (600, 700, 200), (300, 300, 400), (0.9, 0.3, 0.2)),
    ("box-b", (-800, -400, 200), (200, 500, 400), (0.2, 0.4, 0.9)),
]
ROVER_PRIM = "/World/rover"


def rover_cell(nav: bool) -> dict:
    rover = {
        "name": "rover",
        "api": "rdk:component:base",
        "model": "viam-labs:isaac-sim:base",
        "frame": {"parent": "world"},
        "attributes": {"world": "sim-world", "asset": "jetbot"},
    }
    lidar = {
        "name": "lidar",
        "api": "rdk:component:camera",
        "model": "viam-labs:isaac-sim:lidar",
        # parent_prim carries the lidar with the chassis in Isaac; the frame is relative to it
        "frame": {"parent": "rover", "translation": {"x": 0, "y": 0, "z": 150}},
        "attributes": {"world": "sim-world", "sensor": "rplidar_s2e", "parent_prim": ROVER_PRIM + "/chassis",
                       "max_range_m": 8, "rate_hz": 5},
    }
    odometry = {
        "name": "odometry",
        "api": "rdk:component:movement_sensor",
        "model": "viam-labs:isaac-sim:movement_sensor",
        # body-frame velocities, as nav-stack SLAM expects; a little noise so SLAM has something to correct
        "attributes": {"world": "sim-world", "prim_path": ROVER_PRIM + "/chassis", "velocity_frame": "base",
                       "velocity_noise_mps": 0.005, "heading_noise_deg": 0.5, "seed": 1},
    }
    cfg = assemble(
        [],
        [table(name, c, size, colour) for name, c, size, colour in PEN],
        [rover, lidar, odometry, camera("scene-cam", (0, -2600, 3200), (0, 0, 0))],
    )
    # SLAM and odometry integrate over the wall clock: hold the sim to real time
    cfg["components"][0]["attributes"]["real_time"] = True
    if nav:
        cfg["modules"].append(NAV_STACK)
        cfg["components"].append({"name": "nav-view", "api": "rdk:component:camera", "model": "viam-labs:nav-stack:nav-camera",
                                  "attributes": {"navigation": "nav"}})
        cfg["services"] += [
            {"name": "slam", "api": "rdk:service:slam", "model": "viam-labs:nav-stack:slam",
             "attributes": {"base": "rover", "movement_sensor": "odometry", "movement_sensor_yaw_deg": 0,
                            # Isaac's lidar reports x-forward points (measured), nav-stack's own convention; an
                            # explicit mount avoids depending on nav-stack's conversion from Viam's y-forward axes
                            "lidars": [{"name": "lidar", "mount": {"x": 0, "y": 0, "z": 0.15, "theta": 0}}],
                            "mode": "mapping", "maps_dir": "/tmp/nav-maps", "active_map": "rover-pen",
                            # map while moving, as MuJoCo's lap does: mapping only from full stops
                            # (map_when_still) drifted 5-9 degrees per stop-and-go turn here
                            "map_when_still": False,
                            # the Jetbot serves no geometry, so its size is given here
                            "footprint_length_m": 0.18, "footprint_width_m": 0.15}},
            {"name": "nav", "api": "rdk:service:navigation", "model": "viam-labs:nav-stack:navigation",
             "attributes": {"slam_service": "slam", "base": "rover", "clearance_m": 0.1,
                            "footprint_length_m": 0.18, "footprint_width_m": 0.15}},
        ]
    return cfg


# ---------------------------------------------------------------- rail-tending

# MuJoCo's rail is a gantry component carrying a UR5e. viam-labs:isaac-sim cannot mount a known arm on
# another articulation, so assets/rail-ur5e/rail_ur5e.urdf holds both: a 2.6 m prismatic rail and a UR5e
# built from its DH parameters out of primitive shapes. One arm component (`rail`) loads it and drives the
# rail joint; `arm` drives the six UR joints of the same articulation; the 2F-85 preset attaches to its
# wrist_3_link. The rail's API is arm (joint position in mm), not gantry.
RAIL_PRIM = "/World/rail"
UR_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
PART_GREY = (0.75, 0.75, 0.8)


def machine(name: str, x_mm: float):
    """A top-loading machine: a 400 x 400 x 450 base and four 180 mm, 20 mm thick walls (top at 630)."""
    return _boxes_to_parts(name, (x_mm, 650, 0), [
        ("base", (0, 0, 225), (400, 400, 450)),
        ("wall-l", (-190, 0, 540), (20, 400, 180)),
        ("wall-r", (190, 0, 540), (20, 400, 180)),
        ("wall-f", (0, -190, 540), (360, 20, 180)),
        ("wall-b", (0, 190, 540), (360, 20, 180)),
    ], (0.45, 0.5, 0.55))


def rail_tending() -> dict:
    rail = {
        "name": "rail",
        "api": "rdk:component:arm",
        "model": "viam-labs:isaac-sim:arm",
        # the rail's start on the floor; it runs along +x to x = 1300
        "frame": {"parent": "world", "translation": {"x": -1300, "y": 0, "z": 0}},
        "attributes": {
            "world": "sim-world", "usd_path": asset_path("rail-ur5e", "rail_ur5e.urdf"), "prim_path": RAIL_PRIM,
            "urdf_fix_base": True, "joint_names": ["rail_joint"], "end_effector_prim": RAIL_PRIM + "/carriage",
            "max_joint_deg_s": 30, "visual_models": True,
        },
    }
    ur5e = {
        "name": "arm",
        "api": "rdk:component:arm",
        "model": "viam-labs:isaac-sim:arm",
        "depends_on": ["rail"],
        "frame": {"parent": "rail"},
        "attributes": {
            "world": "sim-world", "prim_path": RAIL_PRIM, "joint_names": UR_JOINTS,
            "end_effector_prim": RAIL_PRIM + "/wrist_3_link",
            # the links' convex hulls, not a box fitted to each: the shoulder's and upper arm's boxes overlap in
            # most poses ("self-collision ... shoulder_link and upper_arm_link: 62%") and every plan timed out
            "planning_geometry": "mesh",
            "max_joint_deg_s": 30, "max_joint_deg_s2": 60, "visual_models": True,
            # spawn tool-down at the script's home pose (needs viam-isaac-sim#56; ignored before it)
            "initial_joint_positions_deg": [-90, -90, 90, -90, -90, 0],
        },
    }
    hand = {
        "name": "gripper",
        "api": "rdk:component:gripper",
        "model": "viam-labs:isaac-sim:gripper",
        "frame": {"parent": "arm", "translation": {"x": 0, "y": 0, "z": 134}},
        "attributes": {"world": "sim-world", "arm": "arm", "asset": "robotiq_2f_85", "parent_prim": RAIL_PRIM + "/wrist_3_link"},
    }
    parts = [block(f"part_{k}", (x, 0.56, 0.47), 0.04, PART_GREY, 0.1, friction=1.5)
             for k, x in enumerate((-1.28, -1.16, -1.04, -0.92), start=1)]
    cfg = assemble(
        parts,
        [
            table("parts-table", (-1100, 650, 225), (500, 400, 450), TABLE_BROWN),
            table("outfeed", (1150, 650, 225), (500, 400, 450), TABLE_BROWN),
            machine("machine-a", -350),
            machine("machine-b", 400),
        ],
        [rail, ur5e, hand, camera("scene-cam", (0, -2600, 2000), (0, 0.4, 0.4))],
    )
    cfg["packages"] = [asset("rail-ur5e")]
    return cfg


# ---------------------------------------------------------------- tiago-pick

# MuJoCo's cell is TIAGo++ (two 7-joint arms, a torso lift, a pan-tilt head) on PAL's base: a `robot`
# component whose limbs are arms. Here one URDF (assets/tiago, converted from the same mujoco_menagerie
# model, Apache-2.0) is one articulation, and each limb is an arm component driving its own joints, as in
# rail-tending. The base rides virtual x / y / yaw joints like the RidgebackFranka in mobile-pick (the
# base-joints arm loads the URDF and reads them). Unlike mobile-pick, the limbs hang off tiago-base, whose
# frame stays at the spawn pose as MuJoCo's does: chained to base-joints, the motion planner swung the base
# 66 degrees and backed it up 370 mm to reach the block, leaving the yaw joint near its +-360 degree limit.
# The script plans in the tiago-base frame with odometry, as MuJoCo's does. The robot is +X forward (the
# chassis axes); every limb's kinematics come from the stage.
TIAGO_PRIM = "/World/tiago"
TIAGO_PLANAR = ["base_x_joint", "base_y_joint", "base_yaw_joint"]
TIAGO_HOME_DEG = [-6.9, 81.4, 81.4, 126.6, -6.3, -54.4, 106.6]  # MuJoCo's home keyframe, each arm
TIAGO_GRASP_MM = 276.575  # arm_*_7_link to the grasp point between the fingertips (MuJoCo's grasp site)


def tiago_arm(name, joints, ee_link, parent, **attrs) -> dict:
    return {
        "name": name,
        "api": "rdk:component:arm",
        "model": "viam-labs:isaac-sim:arm",
        "depends_on": ["base-joints"],
        "frame": {"parent": parent},
        "attributes": {"world": "sim-world", "prim_path": TIAGO_PRIM, "joint_names": joints,
                       "end_effector_prim": f"{TIAGO_PRIM}/{ee_link}", **attrs},
    }


def tiago_pick() -> dict:
    base_joints = {
        "name": "base-joints",
        "api": "rdk:component:arm",
        "model": "viam-labs:isaac-sim:arm",
        # spawned facing world +y, like MuJoCo's TIAGo
        "frame": {"parent": "world", "orientation": YAW_90},
        "attributes": {
            "world": "sim-world", "usd_path": asset_path("tiago", "tiago.urdf"), "prim_path": TIAGO_PRIM,
            "urdf_fix_base": True, "joint_names": TIAGO_PLANAR,
            "end_effector_prim": TIAGO_PRIM + "/base_link", "visual_models": True,
        },
    }
    base = {
        "name": "tiago-base",
        "api": "rdk:component:base",
        "model": "viam-labs:isaac-sim:base",
        "depends_on": ["base-joints"],
        "frame": {"parent": "world", "orientation": YAW_90},
        "attributes": {"world": "sim-world", "prim_path": TIAGO_PRIM, "planar_joints": TIAGO_PLANAR,
                       "max_linear_mps": 0.5, "max_angular_rps": 1.0},
    }
    arm_attrs = {"max_joint_deg_s": 60, "planning_geometry": "mesh", "visual_models": True,
                 "initial_joint_positions_deg": TIAGO_HOME_DEG}
    torso = tiago_arm("torso", ["torso_lift_joint"], "torso_lift_link", "tiago-base", visual_models=True)
    left = tiago_arm("left-arm", [f"arm_left_{i}_joint" for i in range(1, 8)], "arm_left_7_link", "torso", **arm_attrs)
    right = tiago_arm("right-arm", [f"arm_right_{i}_joint" for i in range(1, 8)], "arm_right_7_link", "torso",
                      **arm_attrs)
    head = tiago_arm("head", ["head_1_joint", "head_2_joint"], "head_2_link", "torso", visual_models=True)

    def gripper(side, arm_name, frame) -> dict:
        return {
            "name": f"{side}-gripper",
            "api": "rdk:component:gripper",
            "model": "viam-labs:isaac-sim:gripper",
            "frame": {"parent": arm_name, **frame},
            "attributes": {
                "world": "sim-world", "arm": arm_name,
                "joint_names": [f"gripper_{side}_left_finger_joint", f"gripper_{side}_right_finger_joint"],
                "open_position": 0.045, "closed_position": 0.0,
            },
        }

    # the grasp point is along arm_left_7_link's -z and arm_right_7_link's +z (the arms are mirror images);
    # the gripper frame's +z points out of the fingers
    left_gripper = gripper("left", "left-arm", {
        "translation": {"x": 0, "y": 0, "z": -TIAGO_GRASP_MM},
        "orientation": {"type": "ov_degrees", "value": {"x": 0, "y": 0, "z": -1, "th": 0}},
    })
    right_gripper = gripper("right", "right-arm", {"translation": {"x": 0, "y": 0, "z": TIAGO_GRASP_MM}})
    head_cam = {
        "name": "head-cam",
        "api": "rdk:component:camera",
        "model": "viam-labs:isaac-sim:camera",
        # MuJoCo's head_camera site on head_2_link: +Z along the view, +Y down
        "frame": {"parent": "head", "translation": {"x": 112, "y": 90, "z": 0},
                  "orientation": {"type": "quaternion", "value": {"w": 0, "x": 0.7071068, "y": 0, "z": 0.7071068}}},
        "attributes": {"world": "sim-world", "parent_prim": TIAGO_PRIM + "/head_2_link", "width": 640, "height": 480},
    }
    odometry = {
        "name": "odometry",
        "api": "rdk:component:movement_sensor",
        "model": "viam-labs:isaac-sim:movement_sensor",
        "attributes": {"world": "sim-world", "prim_path": TIAGO_PRIM + "/base_link", "velocity_frame": "base"},
    }
    cfg = assemble(
        [block("block", (-0.2, 2.5, 0.47), 0.04, RED, 0.05, friction=1.5)],
        [
            table("table", (0, 2650, 225), (800, 500, 450), TABLE_BROWN),
            table("shelf", (-2650, 1300, 400), (500, 800, 800), (0.35, 0.45, 0.55)),
        ],
        [base_joints, base, torso, left, right, head, left_gripper, right_gripper, head_cam, odometry,
         camera("scene-cam", (1500, -1500, 3000), (-1.2, 1.6, 0.5))],
    )
    cfg["packages"] = [asset("tiago")]
    return cfg


CONFIGS = {
    "examples/pick/lite6-pick.json": lite6_pick,
    "examples/pick/ur5e-pick.json": ur5e_pick,
    "examples/vision-pick/vision-pick.json": vision_pick,
    "examples/gantry-sort/gantry-sort.json": gantry_sort,
    "examples/depalletize/depalletize.json": depalletize,
    "examples/aloha-handover/aloha-handover.json": aloha_handover,
    "examples/mobile-pick/ridgeback-franka.json": mobile_pick,
    "examples/rail-tending/rail-tending.json": rail_tending,
    "examples/tiago-pick/tiago-pick.json": tiago_pick,
    "examples/mobile-nav/rover-lidar.json": lambda: rover_cell(False),
    "examples/mobile-nav/rover-nav.json": lambda: rover_cell(True),
}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()
    global ASSET_ORG
    if args.check:
        ASSET_ORG = DEFAULT_ASSET_ORG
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
