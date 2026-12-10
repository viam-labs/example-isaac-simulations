# Gantry sort

An XYZ gantry sorts eight 60 mm blocks from a 400 mm table into the bin of their colour. It is the Isaac counterpart
of the MuJoCo [gantry-sort](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples/gantry-sort) cell.

- [`gantry-sort.json`](gantry-sort.json): the cell.
- [`gantry_sort.py`](gantry_sort.py): the task script.

## Before you paste the config

`gantry-sort.json` names the gantry's URDF as version 0.0.3 of the File `isaac-gantry-urdf` in the Education
organization (`e497f37c-0f94-45d3-9ed8-abee2497fc07/isaac-gantry-urdf`), which other organizations cannot read. The
File holds `gantry.urdf` only. Outside that organization: upload your own copy (the Files page's "Create files" in
the app, selecting `gantry.urdf` itself, or the script below), regenerate with the env var, paste. The details are in the main README's
[Robot files (Files)](../../README.md#robot-files-files) section:

```sh
uv run python scripts/upload_assets.py gantry 0.0.3 --org-id <your org id>
ISAAC_EXAMPLES_ASSET_ORG=<your org id> uv run python scripts/build_configs.py
```

Paste the regenerated `examples/gantry-sort/gantry-sort.json`, then follow the [Quick start](../../README.md#quick-start).
If you skip the upload the gantry cannot be built.

## How this cell differs from MuJoCo's

`viam-labs:isaac-sim` has no gantry model, and this cell does not use its `suction` gripper (added in 0.0.7) yet, so:

- The gantry is [`assets/gantry/gantry.urdf`](../../assets/gantry/gantry.urdf), three prismatic joints (x 0–1000 mm,
  y 0–800 mm, z 0–500 mm down), loaded by the module's `arm` model. Its API is `arm`, not `gantry`: joint positions
  are the axis positions in mm. The frame is the same as MuJoCo's: the corner at (-500, -400, 1050) mm.
- The gripper is `hand`, two fingers in the same URDF, driven by the module's `joint_names` gripper. MuJoCo's is
  `cup`, an ePick. The hand grips a block's upper half (grip point 20 mm below its top).
- The URDF reaches the machine as the File `isaac-gantry-urdf` (the module's URDF importer reads local files
  only). The config names it in `packages` and points `usd_path` at
  `${packages.archive.isaac-gantry-urdf}/gantry.urdf` (the `archive` part is required: a bare
  `${packages.NAME}` means an ML model package).

## Run

```sh
uv run python examples/gantry-sort/gantry_sort.py <address> <api key id> <api key>           # motion service
uv run python examples/gantry-sort/gantry_sort.py <address> <api key id> <api key> --direct  # axis moves
```

For each block the script reads its pose (the world's `get_prop_pose`), goes over it at carry height, down, grabs and
checks the hand holds it, up, over a free quarter of its bin, down, lets go and goes up. Then it reports any block not
in its bin. Through the motion service the other blocks are obstacles and a held block rides on the hand as a
transform; the table and bins are obstacle components the planner already sees.

## What you should see

In the 3D scene: the x beam, the z mast and the hand (`visual_models: true` serves the URDF's shapes), the table and
both bins as grey obstacles, and the blocks moving into their bins.

## Verified runs

8/8 through the motion service in 29.6 s ([log](../../docs/runs/gantry-sort.log)) and 8/8 with `--direct` in 24.3 s
([log](../../docs/runs/gantry-sort-direct.log)). On 2026-12-10 the motion-service run again put 8 blocks in their bins, in 28.4 s ([summary](../../docs/runs/files-2026-12-10.md)). Isaac and the 3D scene after the `--direct` run:

| Isaac | 3D scene |
|---|---|
| ![Isaac Sim view of gantry-sort](../../docs/img/gantry-sort-isaac.jpg) | ![Viam 3D scene of gantry-sort](../../docs/img/gantry-sort-3d-scene.png) |

The 3D scene draws the x beam, the z mast and the hand (`visual_models: true`). The rails and posts are on the
gantry's base link, which the module serves no geometry for, so they appear only in Isaac.
