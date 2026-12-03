# Machine tending on a rail

A UR5e on a 2.6 m floor rail moves parts from a parts table through machine A, then machine B, to an outfeed. It is
the Isaac counterpart of the MuJoCo [rail-tending](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples/rail-tending)
cell.

- [`rail-tending.json`](rail-tending.json): the cell.
- [`rail_tending.py`](rail_tending.py): the task script.

**Status: built, not passing.** The cell boots and draws in Isaac and in the 3D scene, and the arm reaches the
parts table's transit pose. Then the next plan (rail and arm together, 7 joints) times out in the motion
service's CBiRRT planner after 120 s (`subgoal 0 failed ... cbirrt timeout`). The cause is not found yet.

## How this cell differs from MuJoCo's

`viam-labs:isaac-sim` cannot mount a known arm on a moving rail, so
[`assets/rail-ur5e/rail_ur5e.urdf`](../../assets/rail-ur5e/rail_ur5e.urdf) holds both: a prismatic rail
(0–2600 mm) and a UR5e. The UR5e is built from its published DH parameters out of primitive shapes, so no
third-party meshes are needed, and it looks simpler than the real one:

- `rail` (arm API) loads the URDF (archive package `isaac-example-rail-ur5e`, through `asset()` in
  `scripts/build_configs.py`) and drives `rail_joint`, in mm. MuJoCo's `rail` is a gantry.
- `arm` drives the six UR joints of the same articulation and is framed on `rail`, so RDK plans the rail and the
  arm as one chain, as in MuJoCo.
- `gripper` is the module's Robotiq 2F-85 on the URDF's `wrist_3_link` (tool point 134 mm past the flange).
- Each machine is one obstacle (`machine-a`, `machine-b`): a base and four walls. MuJoCo has a separate obstacle for
  each.
- The script moves the arm to a tool-down home pose first. The module's `initial_joint_positions_deg` is for its
  known arms only, and from the URDF's zero pose (arm straight out) the first plan timed out.

## Run

Paste the config into a machine and start its simulation (see the [Quick start](../../README.md#quick-start)).
Outside the Education organization, first upload the URDF to your organization (`scripts/upload_assets.py
rail-ur5e <version> --org-id <your org>`) and put your org ID in the config's `packages` entry. Then:

```sh
uv run python examples/rail-tending/rail_tending.py <address> <api key id> <api key> [--parts N]
```

## Runs

[Log](../../docs/runs/rail-tending.log): the first transfer's plan timed out. Isaac at boot:

![](../../docs/img/rail-tending-isaac.jpg)

MuJoCo's own cell lands about 88% of transfers, because RDK executes a combined rail-and-arm plan one component
at a time. Things to try next: plan the rail and the arm separately (`rail.move_to_joint_positions`, then
`motion.move` on the arm alone), and check the self-collision boxes the stage gives each link.
