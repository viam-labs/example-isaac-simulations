# Machine tending on a rail

A UR5e on a 2.6 m floor rail moves parts from a parts table through machine A, then machine B, to an outfeed. It is
the Isaac counterpart of the MuJoCo [rail-tending](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples/rail-tending)
cell.

- [`rail-tending.json`](rail-tending.json): the cell.
- [`rail_tending.py`](rail_tending.py): the task script.

**Status: not passing on the released module; passes with two open module PRs.** On a test build with
[viam-isaac-sim#66](https://github.com/viam-modules/viam-isaac-sim/pull/66) (a known `ur5e` mounted on a rail-only URDF,
[`assets/rail/rail.urdf`](../../assets/rail/rail.urdf), File `isaac-floor-rail-urdf` 0.0.1) and
[#68](https://github.com/viam-modules/viam-isaac-sim/pull/68) (UR5e drive damping), the task put 4 of 4 parts on the
outfeed twice, 540 s and 530 s ([log 1](../../docs/runs/rail-tending-mounted-damped-1.log),
[log 2](../../docs/runs/rail-tending-mounted-damped-2.log)). With #66 alone the UR5e's underdamped wrist stalled
mid-task every run (at best 2 of 4 parts). The config here is that setup.

On the released module (0.0.7-rc4), with an earlier combined rail-and-UR5e URDF (since replaced): the cell boots and draws in Isaac (3D scene not captured), and the arm reaches
the parts table's transit pose. The task script's first transfer then fails planning: the motion service reports
self-collision between the UR5e's shoulder, upper arm and forearm shapes from this URDF, and probe moves near the
parts table time out in the CBiRRT planner (see the main README's [terms](../../README.md#example-isaac-simulations)).

## How this cell differs from MuJoCo's

`viam-labs:isaac-sim` has no gantry model, so the rail is a URDF with one prismatic joint
([`assets/rail/rail.urdf`](../../assets/rail/rail.urdf), 0–2600 mm) and a UR5e is mounted on its carriage. (An
earlier version put a hand-built UR5e in the same URDF; `assets/rail-ur5e/` keeps it, but nothing uses it.)

- `rail` (arm API) loads the URDF and drives `rail_joint`, in mm. MuJoCo's `rail` is a gantry. The URDF is the File
  `isaac-floor-rail-urdf` (0.0.1), and `usd_path` is `${packages.archive.isaac-floor-rail-urdf}/rail.urdf`. It
  holds the rail only (no meshes), so it is the one file in the File.
- `arm` is the module's known `ur5e`, mounted on the rail's carriage and framed on `rail`, so RDK plans the rail and
  the arm as one chain, as in MuJoCo.
- `gripper` is the module's Robotiq 2F-85 on the UR5e's `wrist_3_link` (tool point 134 mm past the flange).
- Each machine is one obstacle (`machine-a`, `machine-b`): a base and four walls. MuJoCo has a separate obstacle for
  each.
- The config gives `arm` `initial_joint_positions_deg` (the tool-down home pose). On 0.0.7-rc4 the module ignores it
  for an arm that shares a robot, so the arm boots straight out and the script moves it home first;
  [viam-isaac-sim#56](https://github.com/viam-modules/viam-isaac-sim/pull/56) makes it boot there (tested with
  `viam module reload`).

## Run

Paste the config into a machine and start its simulation (see the [Quick start](../../README.md#quick-start)).
Outside the Education organization: upload your own copy of the File, regenerate with the env var, paste (version
0.0.1 of `isaac-floor-rail-urdf`; see the main README's [Robot files (Files)](../../README.md#robot-files-files)):

```sh
uv run python scripts/upload_assets.py rail 0.0.1 --org-id <your org id>
ISAAC_EXAMPLES_ASSET_ORG=<your org id> uv run python scripts/build_configs.py
```

Without the upload the rail cannot be built. Then:

```sh
uv run python examples/rail-tending/rail_tending.py <address> <api key id> <api key> [--parts N]
```

## Runs

[Log](../../docs/runs/rail-tending.log): the first transfer's plan timed out. Isaac with the arm at the home pose (the script's first move):

![](../../docs/img/rail-tending-isaac.jpg)

Probed one move at a time (from the home pose, tool down, gripper to world poses). These results are from probe
runs, not logged:

- The rail moves 300 mm in 0.3 s, and repeating the transit pose plans in 0.5 s. Neither speed nor a no-op goal is
  the problem.
- With the default box planning geometry, the move over part 1 fails at once: `self-collision constraint:
  violation between arm:shoulder_link and arm:upper_arm_link: 61.65%`. The box fitted around each link's
  primitive shapes is much bigger than the shapes, and the shoulder's and upper arm's boxes overlap in most poses.
- With `planning_geometry: "mesh"` (each shape's hull, now in the config), that error was gone for the probe moves,
  and one of four probe moves near the parts table planned (1.1 s). The other three timed out after 60 s.
- But the task script's first transfer still fails at once with the self-collision error (58% shoulder / upper
  arm, plus forearm / upper arm), on 0.0.7-rc4 ([log](../../docs/runs/rail-tending-rc4-2026-12-04.log)) and on the
  #55 + #56 + #58 build ([log](../../docs/runs/rail-tending-pr56.log)) alike.

MuJoCo's own cell lands about 88% of transfers, because RDK executes a combined rail-and-arm plan one component at a
time. Next: give the URDF fewer, smaller collision shapes near each joint and re-run the probe. Moving the
rail first and then planning the arm alone does not avoid this, since `arm` is framed on `rail` and the planner moves
every joint in the gripper's frame chain (as in mobile-pick).
