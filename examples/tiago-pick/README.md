# TIAGo pick

PAL Robotics' TIAGo++ drives to a low table, looks at it with its head camera, picks up a block with its left
gripper, drives to a shelf and puts the block on it. It is the Isaac counterpart of the MuJoCo
[tiago-pick](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples/tiago-pick) cell.

<img src="../../docs/img/tiago-pick-isaac.jpg" width="480" alt="TIAGo++ standing between a blue box (the table) and a tan box (the shelf) on Isaac Sim's grid floor">

- [`tiago-pick.json`](tiago-pick.json): the cell.
- [`tiago_pick.py`](tiago_pick.py): the task script.
- [`assets/tiago`](../../assets/tiago/): the robot, one URDF converted from the same mujoco_menagerie model
  (Apache-2.0, PAL Robotics), shipped as the File `isaac-tiago-dual-urdf` (0.0.4). It holds everything in `assets/tiago/`: `tiago.urdf`, `meshes/`, `LICENSE`, `README.md` and `make_urdf.py`; the
  config's `usd_path` is `${packages.archive.isaac-tiago-dual-urdf}/tiago.urdf`. The File is public, so the config works from any
  organization. To use your own copy, upload it with `uv run python scripts/upload_assets.py tiago 0.0.4 --org-id <your org id>` (not the
  app's Create files: it keeps a dropped folder's top folder in the path) and regenerate the config with `ISAAC_EXAMPLES_ASSET_ORG`; see the main README's
  [Robot files (Files)](../../README.md#robot-files-files).

## How this cell differs from MuJoCo's

`viam-labs:isaac-sim` has no `robot` component, so the URDF is one articulation and each limb is an arm component
driving its own joints, as in rail-tending:

- `base-joints` (arm API) loads the URDF and reads the base's virtual x / y / yaw joints; `tiago-base` (base API)
  drives them (`planar_joints`), like the RidgebackFranka in mobile-pick. The wheels are visual.
- `torso` (the lift, in mm), `left-arm`, `right-arm` (7 joints each, starting at MuJoCo's `home` pose) and `head`
  (pan, tilt) take their kinematics from the stage. `left-gripper` and `right-gripper` drive their two finger
  joints; their frames sit at MuJoCo's grasp point between the fingertips. `head-cam` rides `head_2_link` at
  MuJoCo's `head_camera` site; `odometry` reads `base_link`.
- The robot is +X forward, +Y left (its chassis axes); MuJoCo's TIAGo is +Y forward.
- The limbs hang off `tiago-base`, whose frame stays at the spawn pose, as MuJoCo's does, so the script plans in
  the `tiago-base` frame with odometry, as MuJoCo's does. Chained to `base-joints` instead (as mobile-pick is), the
  planner swung the base 66 degrees and backed it up 370 mm to reach the block, leaving the yaw joint near its
  limit for the turn.
- The script pads the block's obstacle by 40 mm while the gripper swings over it, and the table's and shelf's
  sides by 40 mm except on the straight descents: without the margin the open fingertips knocked the block away
  on the approach and the arm clipped the shelf's front edge. Why the arm comes closer than its plan is not
  isolated (open questions: whether the planner keeps the fingers' closed geometry from boot, contact, or the
  limbs' moves running one after another rather than together); the margins gave 5 passes in a row. The descent, the lift and
  the put-down are straight lines (a linear constraint), the approach height is 120 mm (MuJoCo: 80), and the
  held block rides at the grasp point (MuJoCo's slips 25-35 mm).
- The torso starts at 0 mm, not MuJoCo's 175 (a prismatic starting pose needs viam-isaac-sim#62); the planner
  raises it as needed.
- A plan that RDK's IK ends a rounding error past a joint limit (-120.0007 against -120.00067 degrees) is refused
  before the arm moves; the script plans again, up to 3 times.

It needs `viam-labs:isaac-sim` 0.0.7-rc6 or later (the config pins 0.0.7-rc6). It relies on the module's
stage-kinematics fix (viam-isaac-sim#79, in rc6; see [docs/upstream-issues.md](../../docs/upstream-issues.md)): before
it, a joint frame pitched 90 degrees lost its yaw in the served URDF and the frame system put the left arm's end
350 mm from where Isaac had it. Runs: the block on the shelf 3 runs in a row on rc6
([summary](../../docs/runs/rc6-2026-12-09.md)), and once more on 2026-12-10 ([summary](../../docs/runs/files-2026-12-10.md)).

## Run

Paste the config into a machine, start its simulation (see the [Quick start](../../README.md#quick-start)), then:

```sh
uv run python examples/tiago-pick/tiago_pick.py <address> <api key id> <api key>
```

It saves the head camera's view of the table to `tiago-table.jpeg` and exits 0 if the block ends on the shelf.
`--debug` also prints the grasp point against the block and saves head-camera views around the grasp.
