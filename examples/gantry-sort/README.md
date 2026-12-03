# Gantry sort

An XYZ gantry sorts eight 60 mm blocks from a 400 mm table into the bin of their colour. It is the Isaac counterpart
of the MuJoCo [gantry-sort](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples/gantry-sort) cell.

- [`gantry-sort.json`](gantry-sort.json): the cell.
- [`gantry_sort.py`](gantry_sort.py): the task script.

## How this cell differs from MuJoCo's

`viam-labs:isaac-sim` has no gantry model and no suction gripper, so:

- The gantry is [`assets/gantry/gantry.urdf`](../../assets/gantry/gantry.urdf), three prismatic joints (x 0–1000 mm,
  y 0–800 mm, z 0–500 mm down), loaded by the module's `arm` model. Its API is `arm`, not `gantry`: joint positions
  are the axis positions in mm. The frame is the same as MuJoCo's: the corner at (-500, -400, 1050) mm.
- The gripper is `hand`, two fingers in the same URDF, driven by the module's `joint_names` gripper. MuJoCo's is
  `cup`, an ePick. The hand grips a block's upper half (grip point 20 mm below its top).
- The URDF reaches the machine as the archive package `isaac-example-gantry` in the Education organization (the
  module's URDF importer reads local files only). The config names it in `packages` and points `usd_path` at
  `${packages.archive.isaac-example-gantry}/gantry.urdf`. Another organization uploads its own copy:

  ```sh
  tar czf gantry.tar.gz -C assets/gantry gantry.urdf
  viam packages upload --org-id <your org id> --name isaac-example-gantry --version 0.0.3 --type archive --path gantry.tar.gz
  ```

  and changes the `package` field in the config to `<your org id>/isaac-example-gantry`.

## Run

```sh
uv run python examples/gantry-sort/gantry_sort.py <address> <api key id> <api key>           # motion service
uv run python examples/gantry-sort/gantry_sort.py <address> <api key id> <api key> --direct  # axis moves (not yet run in Isaac)
```

For each block the script reads its pose (the world's `get_prop_pose`), goes over it at carry height, down, grabs and
checks the hand holds it, up, over a free quarter of its bin, down, lets go and goes up. Then it reports any block not
in its bin. Through the motion service the other blocks are obstacles and a held block rides on the hand as a
transform; the table and bins are obstacle components the planner already sees.

## What you should see

In the 3D scene: the x beam, the z mast and the hand (`visual_models: true` serves the URDF's shapes), the table and
both bins as grey obstacles, and the blocks moving into their bins. Verified: 8/8 blocks in their bins in about 30 s.
