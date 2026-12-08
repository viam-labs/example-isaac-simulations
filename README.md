# example-isaac-simulations

Isaac Sim counterparts of the cells in
[viam-labs/viam-mujoco-sim/examples](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples).
Each cell is a machine config you paste into a Viam machine and, where it has one, a task script. They run in
the Viam simulation sandbox, which starts an Isaac Sim environment from the machine's saved config, using the
registry module [`viam-labs:isaac-sim`](https://app.viam.com/module/viam-labs/isaac-sim) (pinned to 0.0.7-rc4).
Component and service names match the MuJoCo cells except where a part differs, so the MuJoCo scripts port with
few changes. The differences: gantry-sort's `hand` is MuJoCo's `cup`; `ur5e-pick` has no `wrist-ft`;
aloha-handover has no `aloha` robot component (two separate arms) and no `builtin` motion service entry (the
builtin service is always present); mobile-pick has `base` and `base-joints` where MuJoCo has `husky`, no
`torso-imu`, and a `world-state` service; rail-tending has one obstacle per machine (`machine-a`, `machine-b`)
where MuJoCo has a base and four walls each.

Terms used below. The *stage* is Isaac Sim's scene, the 3D world its physics and cameras run in. A *prim* is one
object on that stage (an arm link, a block, a table). The *TCP* (tool centre point) is the point on the gripper
that is meant to touch the object; `tcp z` in a config is its offset from the flange. *CBiRRT* is the motion
service's default planner, a sampling planner that grows trees of arm poses from the start and the goal. The
*frame chain* of a component is the list of frames from the world to it; the planner moves every joint in that
chain.

| Cell | Configs | Script | Status |
|---|---|---|---|
| [pick](examples/pick/) | `lite6-pick.json`, `ur5e-pick.json` | `pick.py` | verified: block in the bin with both arms ([logs](docs/runs/)) |
| [vision-pick](examples/vision-pick/) | `vision-pick.json` | `vision_pick.py` | partly verified: 7/8 twice on the shipped config (one survey miss, one UR5e wrist stall); 8/8 twice with 5 mm bin walls. A pass is all 8 blocks in the right bin |
| [gantry-sort](examples/gantry-sort/) | `gantry-sort.json` | `gantry_sort.py` | verified: 8/8 blocks in their bins, motion service and `--direct`. The gantry is a URDF arm with a two-finger hand standing in for the ePick |
| [depalletize](examples/depalletize/) | `depalletize.json` | `depalletize.py` | verified: 12/12 cartons on the conveyor, twice. A 2F-85 stands in for the ePick, with narrower cartons |
| [aloha-handover](examples/aloha-handover/) | `aloha-handover.json` | `aloha_handover.py` | verified: the block made it across (1 logged run, 2 more not logged). Two Lite6 arms stand in for the ALOHA |
| [mobile-pick](examples/mobile-pick/) | `ridgeback-franka.json` | `mobile_pick.py` | verified: the block on table B, twice. Isaac's RidgebackFranka stands in for the Husky + UR5e |
| [mobile-nav](examples/mobile-nav/) | `rover-lidar.json`, `rover-nav.json` | `rover_nav.py` | partly verified, passes 1 run in 3: SLAM's heading after the mapping lap varies 13–76 degrees, and only small errors localize and reach the goal |
| [tiago-pick](examples/tiago-pick/) | `tiago-pick.json` | `tiago_pick.py` | verified on a test build with the module's stage-kinematics fix (not yet in a release): the block on the shelf, 5 runs in a row. Fails on 0.0.7-rc5 (see the cell README) |
| [rail-tending](examples/rail-tending/) | `rail-tending.json` | `rail_tending.py` | not passing on the released module (0.0.7-rc4): the combined rail + UR5e URDF fails planning. With two open module PRs ([#66](https://github.com/viam-modules/viam-isaac-sim/pull/66) mounts a real UR5e on the rail, [#68](https://github.com/viam-modules/viam-isaac-sim/pull/68) damps its drives) it passed 4/4 parts twice on a test build |

Not ported, because `viam-labs:isaac-sim` 0.0.7-rc4 has no conveyor belt, parcel spawner, photo-eye, scale or
suction gripper: `conveyor-pick` and `parcel-sort`. The module gaps are
drafted in [docs/upstream-issues.md](docs/upstream-issues.md).

How these differ from the MuJoCo cells: [docs/differences-from-mujoco.md](docs/differences-from-mujoco.md).
Starting, stopping and billing: [docs/sandbox.md](docs/sandbox.md).

## Before you start

- A Viam organization with the simulation sandbox enabled (the sandbox bills that organization per minute). If
  the machine page offers no way to simulate a machine, ask your Viam contact to enable the sandbox for your
  organization.
- To run the scripts: this repository cloned, Python 3.11 or later, and [uv](https://docs.astral.sh/uv/)
  (`curl -LsSf https://astral.sh/uv/install.sh | sh`).
- For gantry-sort and rail-tending outside the Education organization: upload each cell's URDF to your
  organization once and regenerate its config; see [Robot files (assets)](#robot-files-assets). The other cells
  need no upload.

## Quick start

1. Create a machine in the [Viam app](https://app.viam.com).
2. Get the cell's JSON: for example `examples/pick/lite6-pick.json`. For gantry-sort and rail-tending outside
   the Education organization, first do [Robot files (assets)](#robot-files-assets), which gives you a config that
   points at your organization's packages. Open the machine's CONFIGURE tab, click **JSON** at the top of the left
   sidebar, replace the contents with the cell's JSON and click Save.
3. Start the simulation. A new machine: in the setup wizard choose to simulate the machine, then use the
   simulation's start button. A machine that has run a simulation before: use the start button in the machine's
   header. While it starts the header shows **PROVISIONING**; while it runs, the header offers the simulation's
   stop button. The first boot takes about 1 to 2 minutes; vision-pick's takes longer because it also downloads
   four vision modules.
4. Open the 3D SCENE tab. The arm, the gripper, the tables and bins (drawn as obstacles) and the blocks (from the
   world state store) appear.
5. Control the cell from the CONTROL tab (arm joints, gripper, cameras), or run the cell's script. Each cell's
   README has its run command; the general form is:

   ```sh
   uv sync
   uv run python examples/<cell>/<script>.py <address> <api key id> <api key>
   ```

   On the machine's CONNECT tab, **SDK code sample** shows the machine address, and **API keys** lists the key
   ID and key (create one there if the list is empty). The script waits for the
   simulation to finish booting, so you can start it right after step 3.

If you edit `sim-world`'s attributes (its props) or change an arm's `asset` after the simulation has started, stop
and start the simulation: the module only builds the stage at boot.

## How a cell is built

- `sim-world` (`viam-labs:isaac-sim:world`) owns the Isaac stage. Its `props` list holds the blocks, the
  tables and the bins. Its `world_state_store` attribute names the `world-state` service.
- `pick-arm`, `pick-gripper`, `scene-cam` and `wrist-cam` use the module's `arm`, `gripper` and `camera` models.
  Each names the world with `"world": "sim-world"`. Arms are `lite6` or `ur5e`; grippers are `lite6_gripper` or
  `robotiq_2f_85`. `wrist-cam` is a depth camera that rides the arm's flange.
- Tables and bins are `rdk:builtin:obstacle` components, so the motion planner avoids them and the 3D scene draws
  them. The same shapes also exist as fixed props in `sim-world`, so that Isaac's physics and cameras see them.
  Props that an obstacle already draws have `"world_state": false` so they are not drawn twice.
- `world-state` is an `rdk:builtin:builtin` world state store. The world publishes prop poses to it, so the blocks
  move in the 3D scene when the simulation moves them.
- The scripts plan with the builtin motion service (`MotionClient.from_robot(robot, "builtin")`), as they would
  for a real arm.
- `vision-pick` adds four registry modules for perception: `devrel:shape-finder` 0.2.1,
  `viam:detections-to-segments` 1.4.0, `viam:obstacles-pointcloud` 0.2.1 and `viam-labs:grasp-pose` 0.1.0.

## Robot files (assets)

The gantry (gantry-sort) and the rail (rail-tending) are URDFs in [`assets/`](assets/). The module's URDF importer
reads local files only, so each reaches the machine as an archive package named in the config's `packages`. The
configs name these versions, in the Education organization (`e497f37c-0f94-45d3-9ed8-abee2497fc07`), which
other organizations cannot read:

| Asset folder | Package | Version | Used by |
|---|---|---|---|
| `assets/gantry` | `isaac-example-gantry` | 0.0.3 | gantry-sort |
| `assets/rail-ur5e` | `isaac-example-rail-ur5e` | 0.0.1 | rail-tending |

Outside the Education organization, once per asset:

1. Install the [`viam` CLI](https://docs.viam.com/dev/tools/cli/) and log in (`viam login`).
2. Find your organization ID: in the Viam app, the organization's settings page, or `viam organizations list`.
3. Upload the exact version from the table (this packs the folder and runs `viam packages upload`):

   ```sh
   uv run python scripts/upload_assets.py gantry 0.0.3 --org-id <your org id>
   uv run python scripts/upload_assets.py rail-ur5e 0.0.1 --org-id <your org id>
   ```

4. Regenerate the configs so they point at your organization, then paste the regenerated JSON:

   ```sh
   ISAAC_EXAMPLES_ASSET_ORG=<your org id> uv run python scripts/build_configs.py
   ```

   (`build_configs.py --check` ignores the variable and compares against the Education organization.)

If you skip this, the config's package cannot be downloaded: the module cannot find the URDF, and the gantry or
the rail-and-UR5e arm fails to build. The other cells are unaffected.

`asset()` and `asset_path()` in `scripts/build_configs.py` are the only places that name the packages.
Maintainers: after uploading a new version, set it in `ASSETS` there and regenerate.

## Keeping machines and the repo in step (maintainers)

For maintainers of the Education organization's machines. `examples/machines.json` lists those machines and which
config each runs. `uv run python scripts/machines.py check` compares each machine's saved config with its file
here (cells whose keys are missing are skipped with a note); `scripts/machines.py push <cell>` saves the repo's
config to the machine. API keys come from a gitignored `.env`; [`.env.example`](.env.example) lists the
`<ENV>_KEY_ID` / `<ENV>_KEY` names (no values).

## Editing configs

Every `examples/*/*.json` is generated by `scripts/build_configs.py`, so a table and the fixed props behind it
cannot drift apart. Edit the script, then regenerate:

```sh
uv run python scripts/build_configs.py          # write the configs
uv run python scripts/build_configs.py --check  # fail if a file is stale
```

Tests run offline: `uv run --group dev pytest -q`. They check that the configs parse and are up to date, that
the module version is pinned, that every fixed prop matches its obstacle, and that component names match
MuJoCo's. Run logs from the sandbox are in [docs/runs](docs/runs/).

## Limits

- Changing the world's attributes (props) or swapping an arm's asset needs a simulation restart.
- The idle stop and billing are in [docs/sandbox.md](docs/sandbox.md).
- There is no force-torque sensor, suction gripper, gantry, conveyor, spawner, photo-eye, scale, range sensor,
  Husky or ALOHA in `viam-labs:isaac-sim` yet (TIAGo++ ships as a URDF in this repo). Each cell's README says what stands in.
- Starting simulations can return "rate limit exceeded". On 2026-12-03 a second start in the same organization kept
  returning it until the running simulation was stopped; on 2026-12-02 about three ran at once before it appeared.
- Tables and bins draw as grey obstacles in the 3D scene.

The full list is in [docs/differences-from-mujoco.md](docs/differences-from-mujoco.md).

## License

Apache-2.0; see [LICENSE](LICENSE) and [NOTICE](NOTICE).
