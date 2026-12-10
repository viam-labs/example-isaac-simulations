"""Offline checks on the example configs. No network, no simulation."""

from __future__ import annotations

import json
import subprocess
import sys
from collections import Counter
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
CONFIGS = sorted(p for p in ROOT.glob("examples/**/*.json") if p.name != "machines.json")
MODULE_ID = "viam-labs:isaac-sim"
TOL_MM = 0.01


def load(path: Path) -> dict:
    return json.loads(path.read_text())


def ids(paths):
    return [str(p.relative_to(ROOT)) for p in paths]


def test_configs_exist():
    assert {p.name for p in CONFIGS} >= {"lite6-pick.json", "ur5e-pick.json", "vision-pick.json"}


@pytest.mark.parametrize("path", CONFIGS, ids=ids(CONFIGS))
def test_parses(path):
    cfg = load(path)
    assert {"modules", "components", "services"} <= cfg.keys()


def test_build_configs_check():
    result = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "build_configs.py"), "--check"],
        capture_output=True, text=True, cwd=ROOT,
    )
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.parametrize("path", CONFIGS, ids=ids(CONFIGS))
def test_module_version_pinned(path):
    entries = [m for m in load(path)["modules"] if m.get("module_id") == MODULE_ID]
    assert len(entries) == 1
    version = entries[0].get("version", "")
    assert version and version != "latest"
    assert version[0].isdigit(), version  # an exact version, not a range or tag


@pytest.mark.parametrize("path", CONFIGS, ids=ids(CONFIGS))
def test_isaac_components_name_the_world(path):
    for c in load(path)["components"]:
        if c["model"].startswith(MODULE_ID + ":") and c["model"] != MODULE_ID + ":world":
            assert c["attributes"].get("world") == "sim-world", c["name"]


# MuJoCo's component and service names per cell. Where a cell stands in for a part MuJoCo has, the stand-in
# gets its own name, listed in the cell README and docs/differences-from-mujoco.md.
MUJOCO_NAMES = {
    "pick": {"sim-world", "pick-arm", "pick-gripper", "scene-cam", "world-state"},
    "vision-pick": {"sim-world", "pick-arm", "pick-gripper", "scene-cam", "wrist-cam", "world-state"},
    "gantry-sort": {"sim-world", "gantry", "scene-cam", "world-state", "table", "red-bin", "blue-bin"},  # cup -> hand
    "depalletize": {"sim-world", "pick-arm", "pick-gripper", "scene-cam", "world-state", "pedestal", "pallet", "conveyor"},
    "aloha-handover": {"sim-world", "left-arm", "right-arm", "left-gripper", "right-gripper", "table", "world-state"},  # no "aloha" robot
    "mobile-pick": {"sim-world", "arm", "gripper", "odometry", "table-a", "table-b", "scene-cam"},  # husky -> base + base-joints
    # MuJoCo's machine-a-base and its four wall obstacles are one obstacle, machine-a, here (same for b)
    "rail-tending": {"sim-world", "rail", "arm", "gripper", "scene-cam", "world-state", "parts-table", "outfeed"},
    "mobile-nav": {"sim-world", "rover", "lidar", "wall-n", "wall-s", "wall-e", "wall-w", "box-a", "box-b"},
    # MuJoCo's "tiago" robot component is base-joints (an arm over the planar joints) here
    "tiago-pick": {
        "sim-world", "table", "shelf", "tiago-base", "torso", "left-arm", "right-arm", "head",
        "left-gripper", "right-gripper", "head-cam", "odometry", "scene-cam", "world-state",
    },
}
MUJOCO_NAV = {"odometry", "slam", "nav", "nav-view"}


@pytest.mark.parametrize("path", CONFIGS, ids=ids(CONFIGS))
def test_names_match_mujoco(path):
    cfg = load(path)
    names = {c["name"] for c in cfg["components"]} | {s["name"] for s in cfg["services"]}
    assert MUJOCO_NAMES[path.parent.name] <= names
    if path.name == "rover-nav.json":
        assert MUJOCO_NAV <= names
    if path.parent.name == "pick":
        assert "wrist-cam" not in names


def box_signature(center_mm, size_mm):
    return tuple(round(v, 2) for v in (*size_mm, *center_mm))


@pytest.mark.parametrize("path", CONFIGS, ids=ids(CONFIGS))
def test_fixed_props_match_obstacles(path):
    cfg = load(path)
    world = next(c for c in cfg["components"] if c["model"] == MODULE_ID + ":world")
    obstacles = {c["name"]: c for c in cfg["components"] if c["model"] == "rdk:builtin:obstacle"}

    fixed = [p for p in world["attributes"]["props"] if p.get("fixed") and p.get("world_state") is False]
    by_obstacle: dict[str, list[dict]] = {}
    for p in fixed:
        name = p["name"]
        owner = name if name in obstacles else name.split("_")[0]
        assert owner in obstacles, f"fixed prop {name} has no obstacle {owner!r}"
        by_obstacle.setdefault(owner, []).append(p)

    # every obstacle is backed by props, and the other way round
    assert set(by_obstacle) == set(obstacles)

    for name, props in by_obstacle.items():
        obstacle = obstacles[name]
        assert obstacle["frame"]["parent"] == "world"
        origin = obstacle["frame"]["translation"]
        boxes = obstacle["attributes"]["geometries"]
        assert all(g["type"] == "box" for g in boxes)
        assert len(boxes) == len(props), name

        from_obstacle = Counter(
            box_signature(
                (origin["x"] + g["translation"]["x"], origin["y"] + g["translation"]["y"], origin["z"] + g["translation"]["z"]),
                (g["x"], g["y"], g["z"]),
            )
            for g in boxes
        )
        # props are metres: size (cube edge) times scale; positions to 0.01 mm
        from_props = Counter(
            box_signature(
                [v * 1000 for v in p["position"]],
                [p["size"] * s * 1000 for s in p["scale"]],
            )
            for p in props
        )
        got, want = sorted(from_obstacle.elements()), sorted(from_props.elements())
        assert len(got) == len(want) and all(_close(g, w) for g, w in zip(got, want)), (
            f"{name}: obstacle {got} != props {want}"
        )


def _close(a, b):
    return all(abs(x - y) <= TOL_MM for x, y in zip(a, b))


def test_machines_manifest_names_real_configs():
    import json

    machines = json.loads((ROOT / "examples" / "machines.json").read_text())["machines"]
    for cell in machines.values():
        assert (ROOT / cell["config"]).is_file(), cell["config"]


def test_asset_org_env_var():
    code = "import build_configs as b; print(b.asset('gantry')['package'])"
    env = {**__import__("os").environ, "ISAAC_EXAMPLES_ASSET_ORG": "my-org-id"}
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=ROOT / "scripts", env=env)
    assert out.stdout.strip() == "my-org-id/isaac-gantry-urdf", out.stdout + out.stderr
    # --check ignores the variable and compares against the default organization
    check = subprocess.run([sys.executable, str(ROOT / "scripts" / "build_configs.py"), "--check"],
                           capture_output=True, text=True, cwd=ROOT, env=env)
    assert check.returncode == 0, check.stdout + check.stderr


def test_asset_file_names_are_not_the_old_scheme():
    sys.path.insert(0, str(ROOT / "scripts"))
    import build_configs
    for folder, (name, _version) in build_configs.ASSETS.items():
        assert not name.startswith("isaac-example-"), folder
        assert (ROOT / "assets" / folder).is_dir(), folder
