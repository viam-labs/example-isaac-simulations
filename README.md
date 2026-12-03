# example-isaac-simulations

Isaac Sim counterparts of the cells in
[viam-labs/viam-mujoco-sim/examples](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples).
Each cell is a machine config you paste into a Viam machine and, where it has one, a task script. They run in
the Viam simulation sandbox, which starts an Isaac Sim environment from the machine's saved config, using the
registry module [`viam-labs:isaac-sim`](https://app.viam.com/module/viam-labs/isaac-sim) (pinned to 0.0.7-rc4).
Component names match the MuJoCo cells except where a part differs (gantry-sort's `hand` is MuJoCo's `cup`;
`ur5e-pick` has no `wrist-ft`), so the MuJoCo scripts port with few changes.

| Cell | Configs | Script | Status |
|---|---|---|---|
| [pick](examples/pick/) | `lite6-pick.json`, `ur5e-pick.json` | `pick.py` | verified: block in the bin with both arms ([logs](docs/runs/)) |
| [vision-pick](examples/vision-pick/) | `vision-pick.json` | `vision_pick.py` | verified: 7–8 of 8 blocks per run in both modes (4 runs; misses come from a survey miss and a UR5e wrist stall) |
| [gantry-sort](examples/gantry-sort/) | `gantry-sort.json` | `gantry_sort.py` | verified: 8/8 blocks in their bins, motion service and `--direct`. The gantry is a URDF arm with a two-finger hand standing in for the ePick |
| [depalletize](examples/depalletize/) | `depalletize.json` | `depalletize.py` | verified: 12/12 cartons on the conveyor, twice. A 2F-85 stands in for the ePick, with narrower cartons |
| [aloha-handover](examples/aloha-handover/) | `aloha-handover.json` | `aloha_handover.py` | verified: the block made it across, twice. Two Lite6 arms stand in for the ALOHA |
| [mobile-pick](examples/mobile-pick/) | `ridgeback-franka.json` | `mobile_pick.py` | verified: the block on table B, twice. Isaac's RidgebackFranka stands in for the Husky + UR5e |
| [mobile-nav](examples/mobile-nav/) | `rover-lidar.json`, `rover-nav.json` | `rover_nav.py` | partly verified: lidar, odometry, nav-stack mapping and navigation run; SLAM's heading drifts, so the rover ends 300–500 mm off the goal |
| [rail-tending](examples/rail-tending/) | `rail-tending.json` | `rail_tending.py` | built, not passing: most plans toward the parts table time out (self-collision in the URDF arm's planning shapes) |

Not ported, because `viam-labs:isaac-sim` 0.0.7-rc4 has no conveyor belt, parcel spawner, photo-eye, scale or
suction gripper: `conveyor-pick` and `parcel-sort`. Not ported, no TIAGo asset: `tiago-pick`. The module gaps are
drafted in [docs/upstream-issues.md](docs/upstream-issues.md).

How these differ from the MuJoCo cells: [docs/differences-from-mujoco.md](docs/differences-from-mujoco.md).
Starting, stopping and billing: [docs/sandbox.md](docs/sandbox.md).

## Before you start

- A Viam organization that can run simulations (the sandbox bills that organization per minute).
- To run the scripts: this repository cloned, Python 3.11 or later, and [uv](https://docs.astral.sh/uv/)
  (`curl -LsSf https://astral.sh/uv/install.sh | sh`).
- For gantry-sort and rail-tending outside the Education organization: the [`viam` CLI](https://docs.viam.com/dev/tools/cli/),
  logged in, to upload the cell's URDF to your organization once (`uv run python scripts/upload_assets.py <gantry|rail-ur5e> <version> --org-id <your org>`,
  see [examples/gantry-sort](examples/gantry-sort/README.md#before-you-paste-the-config)).

## Quick start

1. Create a machine in the [Viam app](https://app.viam.com).
2. Open the machine's CONFIGURE tab, click **JSON** at the top of the left sidebar, replace the contents with the
   cell's JSON (for example `examples/pick/lite6-pick.json`) and click Save.
3. Start the simulation. A new machine: in the setup wizard choose to simulate the machine, then click
   **Start simulation**. A machine that has run a simulation before: click **Restart sim** in the header. While
   it starts the header shows **PROVISIONING**; while it runs, a red **Stop sim** button. The first boot takes about 1 to 2
   minutes; vision-pick's takes longer because it also downloads four vision modules.
4. Open the 3D SCENE tab. The arm, the gripper, the tables and bins (drawn as obstacles) and the blocks (from the
   world state store) appear.
5. Control the cell from the CONTROL tab (arm joints, gripper, cameras), or run the cell's script:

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

The gantry and the rail are URDFs in [`assets/`](assets/). The module's URDF importer reads local files only, so each
reaches the machine as an archive package named in the config's `packages`. `asset()` and `asset_path()` in
`scripts/build_configs.py` are the only places that say so; `scripts/upload_assets.py` uploads a new version.

## Keeping machines and the repo in step

`examples/machines.json` lists which machine runs which config. `uv run python scripts/machines.py check` compares
each machine's saved config with its file here; `scripts/machines.py push <cell>` saves the repo's config to the
machine (API keys come from a gitignored `.env`).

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
- A simulation stops after at most 60 minutes with no arm moving.
- There is no force-torque sensor, suction gripper, gantry, conveyor, spawner, photo-eye, scale, range sensor,
  Husky, ALOHA or TIAGo in `viam-labs:isaac-sim` yet. Each cell's README says what stands in.
- Starting simulations can return "rate limit exceeded". On 2026-12-03 a second start in the same organization kept
  returning it until the running simulation was stopped; on 2026-12-02 about three ran at once before it appeared.
- Tables and bins draw as grey obstacles in the 3D scene.

The full list is in [docs/differences-from-mujoco.md](docs/differences-from-mujoco.md).

## License

Apache-2.0; see [LICENSE](LICENSE) and [NOTICE](NOTICE).
