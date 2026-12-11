# CLAUDE.md

Guidance for building or changing a simulated robot cell on Viam with the `viam-labs:isaac-sim` module. It is for a
hackathon participant or a contributor. The README is the user-facing tour; this file is the working notes.

The Viam Sim Jam deliverable is a module plus a machine JSON, sim only. Everything here runs in the simulation
sandbox. No real hardware.

## Building a new sim

1. Copy the closest config. `examples/pick/lite6-pick.json` is the smallest. `examples/mobile-pick/ridgeback-franka.json`
   is a mobile manipulator. `examples/depalletize/depalletize.json` shows a pedestal, a pallet, a conveyor and many props.
2. Edit it.
   - In this repo, add a generator function in `scripts/build_configs.py`, add it to `CONFIGS` there, and regenerate
     (see [Repo map](#repo-map)). Never hand-edit `examples/*/*.json`.
   - Outside this repo, hand-edited JSON is fine.
3. Apply it: paste it into the machine's CONFIGURE > JSON tab, or call the Viam MCP tool `set_machine_config`. Either
   replaces the whole config, so use a machine of your own.
4. Start it: `start_simulation`. Wait: `read_simulation` and `read_machine_status` until the machine is online.
   Boot takes 1 to 2 minutes. Check `read_machine_logs` for errors from `sim-world` or `isaac-sim`.
5. Test it with `run_docommand` on `sim-world`: `{"command": "status"}`, `{"command": "get_prop_pose", "prop": "<name>"}`, `set_prop_pose`, `park_props`, `reset`.
   Then run a script that uses the Viam SDK, or use the CONTROL tab.
6. Stop it: `stop_simulation`. Do this every time, including after a failure.

Starting from nothing, a config needs:

- One `viam-labs:isaac-sim:world` component named `sim-world`.
- Every other `viam-labs:isaac-sim` component has `"world": "sim-world"`.
- A world state store service (`"api": "rdk:service:world_state_store"`, `"model": "rdk:builtin:builtin"`), Without it, props do not show in the 3D
  scene. The world finds a store named `world_state_store` by default; set the world's `world_state_store` attribute
  only for another name (these configs use `world-state`).
- The module, pinned to an exact version (`viam-labs:isaac-sim`, as in `MODULE` in `scripts/build_configs.py`).

Known assets for the `asset` attribute: arms `lite6`, `ur3e`, `ur5e`, `ur10`, `ur10e`, `ur16e`, `ur20`, `franka`;
bases `jetbot`, `jackal`; grippers `lite6_gripper`, `robotiq_2f_85`, `suction`. The module README also shows an
`uf850_g2` arm with a `g2` gripper (the Gripper G2 built into that arm). Anything else: `usd_path` (a USD or a
URDF) or `prim_path`. Every attribute is in the module README,
<https://github.com/viam-modules/viam-isaac-sim#readme>. Check it before you rely on a name.

## Repo map

- `examples/<cell>/`: `<cell>.json` (generated), the task script, `README.md`. `examples/machines.json` maps cells
  to the Education machines (maintainers only).
- `scripts/build_configs.py`: the generator for every config. `--check` fails if a file is stale.
- `scripts/upload_assets.py`, `scripts/machines.py`: File upload and machine sync. See `docs/files.md` and
  `docs/maintainers.md`.
- `common/`: `connect()` (retries, then waits for every resource and for `sim-world` to answer `status`, so you can
  start a script right after starting the simulation), `World` (prop poses, reset), `down()` for a gripper-down
  pose, `parser()`.
- `assets/`: URDFs that ship as Files. `docs/`: sandbox, differences from MuJoCo, Files, runs.
- `tests/test_configs.py`: offline checks.

Run a script (the address, key ID and key are on the machine's CONNECT tab):

```sh
uv sync
uv run python examples/<cell>/<script>.py <address> <api key id> <api key>
```

## Checks a new cell must pass

Run `uv run --group dev pytest -q` and `uv run python scripts/build_configs.py --check`. The tests require, for every
config under `examples/`:

- The module is pinned to an exact version, not `latest`.
- Every isaac component except the world names `"world": "sim-world"`.
- Every fixed prop with `"world_state": false` matches an `rdk:builtin:obstacle` box, by name (or name prefix before
  the first `_`), to 0.01 mm. The obstacle and its props must be the same shape.
- The cell directory has an entry in `MUJOCO_NAMES` in `tests/test_configs.py`, listing the component and service
  names the cell must have. Add one when you add a cell directory.
- `build_configs.py --check` is clean.

## Facts that cost time

Restarts. Changing these needs a simulation restart: world attributes including `props`; an arm's `asset`,
`usd_path`, `initial_joint_positions_deg`; a camera's `prim_path`, `parent_prim`, `width`, `height`, `depth`; the
`mount_prim`; `joint_names`. These apply live: lighting, obstacles, a camera's frame, `target`, `fov_deg` and
`near_clip_m`, an arm's `drive_stiffness` and `drive_damping`. `docs/sandbox.md` and the module README disagree on
`max_joint_deg_s`. Restart when in doubt.

What each side sees. Props are in physics, in camera images and in the world state store (so the 3D scene), but not
in the frame system. The motion planner does not see them unless your script passes them as `WorldState` obstacles
(`common/world_state.py` builds that from the store; see the README's "Plan around moved props").
For example depalletize, gantry-sort, vision-pick, mobile-pick and tiago-pick do this. Obstacles: in this repo use the generator's mirrored pattern, an
`rdk:builtin:obstacle` plus a fixed prop with `"world_state": false`. For a standalone sim,
`viam-labs:isaac-sim:obstacle` does both from one definition (frame parent `world`; box, sphere or capsule; `color`;
live edits). That is per the module README and untested in this repo.

Arms that do not converge ("did not converge", "stuck joints"). The levers are:

- `drive_damping`. The module's default for `ur5e` applies only to the known asset, not to a `usd_path` arm.
- `max_joint_deg_s`: the single arms here use 30 and TIAGo's arms use 60.
- Effort limits in a URDF. TIAGo needs at least 100 N m.
- `path_tolerance_delta_deg`, an attribute that is in the source and not in the module README (default 0.5 degrees).
  Treat it as undocumented. A wall-mounted Lite 6 under gravity was reported to need 0.8; we have not measured that here.

Files. In a config, `${packages.archive.NAME}/file.urdf` points into a File. NAME is the `name` of the `packages`
entry, and that entry needs `"type": "archive"`. URDF meshes resolve relative to the URDF.

Units. Frames and obstacle geometry are in mm. Props, `set_prop_pose` and `get_prop_pose` (orientation as
`orientation_wxyz`), a camera's `near_clip_m` and an arm's `position` are in metres. A URDF arm with prismatic joints
reports mm through the arm API.

Other:

- A table flush with the floor z-fights in the renderer. Lift it 5 mm.
- Gripper TCP z: Robotiq 2F-85 134 mm, Lite 6 gripper 83.6 mm.
- To make the planner move a mobile base, put the base's joints in the gripper's frame chain.
- Set `real_time: true` on the world for SLAM or odometry. They integrate over the wall clock.
- Boot errors and world-config rejections show on the machine's LOGS tab; filter by `sim-world` or `isaac-sim`.

## Guardrails

- Run one simulation at a time. A second start in the same organization has returned "rate limit exceeded".
- Always stop what you start. The sandbox bills per minute. It stops a simulation after 60 minutes only if no arm
  moved, so do not rely on it.
- Never put API keys or machine secrets in the repo. `.env` is gitignored. `.env.example` lists names only.
- Commit with explicit pathspecs (`git add <paths>`, `git commit -- <paths>`), not `git add -A`.
- Do not state a cell works without a run: record it under `docs/runs/` and cite that file.

## Maintainer workflow

Change the generator, regenerate, run both checks, push to a machine (`scripts/machines.py push <cell>`, Education
machines only), start one simulation, run the script, stop the simulation, then record the run in `docs/runs/`.
Details: `docs/maintainers.md`.

## More

- Module attributes: <https://github.com/viam-modules/viam-isaac-sim#readme>
- MuJoCo naming and every deliberate difference: `docs/differences-from-mujoco.md`
- Start, stop, billing, restarts: `docs/sandbox.md`
- Files and URDFs: `docs/files.md`
