# Pick

Single-arm pick cells: a block on a surface, a bin, and the arm and gripper that move one to the other.

- [`lite6-pick.json`](lite6-pick.json): a UFactory Lite6 with its gripper, a block and a bin. This is the
  smallest complete cell.
- [`ur5e-pick.json`](ur5e-pick.json): the same cell with a UR5e, a Robotiq 2F-85 and a table. The arm starts at
  the home joints `[-90, -90, 90, -90, -90, 0]`.

`pick_block` starts parked out of reach at x = 2.5 m, as in the MuJoCo cell. [`pick.py`](pick.py) moves it into
reach with the world's `set_prop_pose` DoCommand, picks it with the builtin motion service and drops it in the
bin.

## Run

Paste one config into a machine and start its simulation (see the [README](../../README.md#quick-start)), then:

```sh
uv run python examples/pick/pick.py <address> <api key id> <api key>               # lite6-pick.json
uv run python examples/pick/pick.py <address> <api key id> <api key> --cell ur5e   # ur5e-pick.json
```

The script prints each step and exits 0 if the block ends inside the bin, 1 if not.

## What you should see

In the 3D SCENE tab: the arm and gripper, the red block, the bin (and, for the UR5e, the table) as grey obstacles.
When the script runs, the block jumps from out of view to the table, the arm moves over it, closes the gripper,
carries the block to the bin and releases it. `scene-cam` shows the same from a fixed corner view in the CONTROL
tab.

Both cells set the gripper's TCP z to Isaac's grip point; see
[differences from MuJoCo](../../docs/differences-from-mujoco.md).

## Verified runs

Isaac's `scene-cam` (aimed into the bin for this picture) and the Viam 3D scene, at the same moment after
`pick.py`. In the 3D scene the arm draws as its planning capsules (orange), the gripper as its jaw box, the
table and bin as grey obstacles, and the block in its colour.

| | Isaac | 3D scene |
|---|---|---|
| `lite6-pick.json` | ![Isaac Sim view of lite6-pick](../../docs/img/lite6-pick-isaac.jpg) | ![Viam 3D scene of lite6-pick](../../docs/img/lite6-pick-3d-scene.png) |
| `ur5e-pick.json` | ![Isaac Sim view of ur5e-pick](../../docs/img/ur5e-pick-isaac.jpg) | ![Viam 3D scene of ur5e-pick](../../docs/img/ur5e-pick-3d-scene.png) |

Logs: [lite6](../../docs/runs/lite6-pick.log), [ur5e](../../docs/runs/ur5e-pick.log).
