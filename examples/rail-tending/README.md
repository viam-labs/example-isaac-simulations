# Machine tending on a rail

A UR5e on a 2.6 m floor rail moves parts from a parts table through machine A, then machine B, to an outfeed. It is
the Isaac counterpart of the MuJoCo [rail-tending](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples/rail-tending)
cell.

- [`rail-tending.json`](rail-tending.json): the cell.
- [`rail_tending.py`](rail_tending.py): the task script.

**Status: experimental. On 0.0.7-rc6 (the same build as 0.0.7) it put 2 of 4 parts out twice, then 4 of 4 once.** With a known `ur5e` mounted on the
rail-only URDF ([`assets/rail/rail.urdf`](../../assets/rail/rail.urdf), File `isaac-floor-rail-urdf` 0.0.1;
[viam-isaac-sim#66](https://github.com/viam-modules/viam-isaac-sim/pull/66)) and its drive damping
([#68](https://github.com/viam-modules/viam-isaac-sim/pull/68)), both released, two runs put 2 of 4 parts on the
outfeed (267 s for [run 1](../../docs/runs/rc6/rail-tending-rc6-1.log); [run 2](../../docs/runs/rc6/rail-tending-rc6-2.log)).
Both stop at the same move, part 4 into machine A: the shoulder stalls about 2.5 degrees short at its 150 N m effort
limit. It is tracked in [issue #1](https://github.com/viam-labs/example-isaac-simulations/issues/1); details in
[rc6-2026-12-09.md](../../docs/runs/rc6-2026-12-09.md). A pre-release test build of #66 and #68 had put 4 of 4 parts
out twice ([log 1](../../docs/runs/rail-tending-mounted-damped-1.log),
[log 2](../../docs/runs/rail-tending-mounted-damped-2.log)). On 2026-12-10 the released build, with the same config, also put 4 of 4 parts on the
outfeed in 462 s ([log](../../docs/runs/files/rail-tending-files.log), [summary](../../docs/runs/files-2026-12-10.md)),
so the stall is not reproducible every run.

History: on 0.0.7-rc4, with an earlier combined rail-and-UR5e URDF (since replaced), the first transfer failed
planning with self-collision between the UR5e's shoulder, upper arm and forearm shapes
([log](../../docs/runs/rail-tending-rc4-2026-12-04.log)). The "Earlier runs" section below keeps those notes.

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
- The config gives `arm` `initial_joint_positions_deg` (the tool-down home pose). On 0.0.7-rc4 the module ignored it
  for an arm that shares a robot, so the arm booted straight out and the script moved it home first;
  [viam-isaac-sim#56](https://github.com/viam-modules/viam-isaac-sim/pull/56) made it boot there.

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

The 0.0.7-rc6 runs are under Status above. Isaac with the arm at the home pose (the script's first move, from the
earlier combined-URDF cell):

![Isaac Sim view of rail-tending](../../docs/img/rail-tending-isaac.jpg)

## Earlier runs (combined rail-and-UR5e URDF, 0.0.7-rc4)

History only: these used `assets/rail-ur5e/`, which no config uses now. The first transfer's plan timed out
([log](../../docs/runs/rail-tending.log)). Probed one move at a time (from the home pose, tool down, gripper to
world poses; not logged):

- The rail moves 300 mm in 0.3 s, and repeating the transit pose plans in 0.5 s.
- With the default box planning geometry, the move over part 1 failed at once: `self-collision constraint:
  violation between arm:shoulder_link and arm:upper_arm_link: 61.65%`.
- With `planning_geometry: "mesh"` that error was gone for the probe moves, and one of four probe moves near the
  parts table planned (1.1 s). The other three timed out after 60 s.
- The task script's first transfer still failed at once with the self-collision error, on 0.0.7-rc4
  ([log](../../docs/runs/rail-tending-rc4-2026-12-04.log)) and on the #55 + #56 + #58 build
  ([log](../../docs/runs/rail-tending-pr56.log)).

Moving the rail first and then planning the arm alone does not avoid a stall like the current one, since `arm` is
framed on `rail` and the planner moves every joint in the gripper's frame chain (as in mobile-pick).
