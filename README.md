# example-isaac-simulations

Ready-to-run robot cells for NVIDIA Isaac Sim on Viam. You paste a machine config into a Viam machine, start its
simulation, and run a Python script that does the task. They use the registry module
[`viam-labs:isaac-sim`](https://app.viam.com/module/viam-labs/isaac-sim) and are the Isaac counterparts of the
[MuJoCo examples](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples).

New here? Pick a cell in the [gallery](#example-gallery), then follow the [Quick start](#quick-start). Want to make
your own? See [Build your own sim](#build-your-own-sim) and [CLAUDE.md](CLAUDE.md).

## Contents

- [Example gallery](#example-gallery): [pick](#pick), [gantry-sort](#gantry-sort), [depalletize](#depalletize),
  [mobile-pick](#mobile-pick), [tiago-pick](#tiago-pick), [aloha-handover](#aloha-handover),
  [vision-pick](#vision-pick)
- [Experimental cells](#experimental-cells): [rail-tending](#rail-tending), [mobile-nav](#mobile-nav)
- [Quick start](#quick-start)
- [Robot files (Files)](#robot-files-files)
- [Build your own sim](#build-your-own-sim)
- [Plan around moved props](#plan-around-moved-props)
- [Limits](#limits)
- [License](#license)

## Example gallery

These cells have a run that finished the task. Each status names the file under `docs/runs/` that records it. All
cells pin `viam-labs:isaac-sim` 0.0.7-rc6, which is the same build as 0.0.7.

| Cell | Robot | Needs | Config |
|---|---|---|---|
| [pick](#pick) | UFactory Lite 6, or UR5e with a Robotiq 2F-85 | nothing extra | [lite6](examples/pick/lite6-pick.json), [ur5e](examples/pick/ur5e-pick.json) |
| [gantry-sort](#gantry-sort) | XYZ gantry with a two-finger hand | a public File | [gantry-sort.json](examples/gantry-sort/gantry-sort.json) |
| [depalletize](#depalletize) | UR5e on a pedestal | nothing extra | [depalletize.json](examples/depalletize/depalletize.json) |
| [mobile-pick](#mobile-pick) | Ridgeback base with a Franka arm | nothing extra | [ridgeback-franka.json](examples/mobile-pick/ridgeback-franka.json) |
| [tiago-pick](#tiago-pick) | TIAGo++ | a public File | [tiago-pick.json](examples/tiago-pick/tiago-pick.json) |
| [aloha-handover](#aloha-handover) | two Lite 6 arms | nothing extra | [aloha-handover.json](examples/aloha-handover/aloha-handover.json) |
| [vision-pick](#vision-pick) | UR5e with a wrist camera | four registry modules | [vision-pick.json](examples/vision-pick/vision-pick.json) |

Every block below has two links to the config. **Config** opens the file on GitHub; use GitHub's **Copy raw file**
button there. **Raw** is the plain-text address, for `curl` or a browser's select-all. The Raw links point at the
`main` branch.

### pick

<img src="docs/img/ur5e-pick-isaac.jpg" width="480" alt="Isaac Sim view into a blue bin with a red block in it, a Robotiq two-finger gripper above it">

An arm picks up a red block and drops it in a bin. The Lite 6 version is the smallest complete cell in
the repo. The picture is the UR5e version at the end of a run.

- Config: [lite6-pick.json](examples/pick/lite6-pick.json) ([raw](https://raw.githubusercontent.com/viam-labs/example-isaac-simulations/main/examples/pick/lite6-pick.json)),
  [ur5e-pick.json](examples/pick/ur5e-pick.json) ([raw](https://raw.githubusercontent.com/viam-labs/example-isaac-simulations/main/examples/pick/ur5e-pick.json))
- Script: [pick.py](examples/pick/pick.py) (`--cell ur5e` for the UR5e)
- Walkthrough: [examples/pick](examples/pick/README.md)
- Status: both arms put the block in the bin on 0.0.7-rc6 ([rc6-2026-12-09.md](docs/runs/rc6-2026-12-09.md)).

### gantry-sort

<img src="docs/img/gantry-sort-isaac.jpg" width="480" alt="Isaac Sim view of a table with a red bin and a blue bin, under a gantry frame whose hand is over the blue bin">

An XYZ gantry sorts eight blocks from a table into the bin of their colour. The gantry is a URDF with three
sliding joints, loaded as an arm.

- Config: [gantry-sort.json](examples/gantry-sort/gantry-sort.json) ([raw](https://raw.githubusercontent.com/viam-labs/example-isaac-simulations/main/examples/gantry-sort/gantry-sort.json))
- Script: [gantry_sort.py](examples/gantry-sort/gantry_sort.py) (add `--direct` to skip the motion service)
- Planning: the hand's fingers have no planning geometry, so the planner cannot keep them off a block. See
  [Plan around moved props](#plan-around-moved-props).
- Walkthrough: [examples/gantry-sort](examples/gantry-sort/README.md)
- Status: 8 of 8 blocks in their bins on 0.0.7-rc6 ([rc6-2026-12-09.md](docs/runs/rc6-2026-12-09.md)), and again
  on 2026-12-10 ([files-2026-12-10.md](docs/runs/files-2026-12-10.md)).
- Needs: the public File `isaac-gantry-urdf` (downloaded automatically from Viam's Education organization).
  To use your own copy, see [Robot files (Files)](#robot-files-files).

### depalletize

<img src="docs/img/depalletize-isaac.jpg" width="480" alt="Isaac Sim view of a UR5e on a pedestal beside a pallet, with brown cartons lined up past the end of a conveyor">

A UR5e on a pedestal unloads twelve cartons from a pallet onto a conveyor. The conveyor does not move; the script
moves each carton off its far end.

- Config: [depalletize.json](examples/depalletize/depalletize.json) ([raw](https://raw.githubusercontent.com/viam-labs/example-isaac-simulations/main/examples/depalletize/depalletize.json))
- Script: [depalletize.py](examples/depalletize/depalletize.py)
- Walkthrough: [examples/depalletize](examples/depalletize/README.md)
- Status: 12 of 12 cartons on the conveyor on 0.0.7-rc6 ([rc6-2026-12-09.md](docs/runs/rc6-2026-12-09.md)).

### mobile-pick

<img src="docs/img/mobile-pick-isaac.jpg" width="480" alt="Isaac Sim view of a black mobile base with a white Franka arm, between two boxes that are table A and table B">

A mobile manipulator drives to table A, picks up a block, drives to table B and sets it down. The robot is Isaac's
RidgebackFranka, which the config loads from NVIDIA's asset server.

- Config: [ridgeback-franka.json](examples/mobile-pick/ridgeback-franka.json) ([raw](https://raw.githubusercontent.com/viam-labs/example-isaac-simulations/main/examples/mobile-pick/ridgeback-franka.json))
- Script: [mobile_pick.py](examples/mobile-pick/mobile_pick.py)
- Walkthrough: [examples/mobile-pick](examples/mobile-pick/README.md)
- Status: the block ended on table B on 0.0.7-rc6 ([rc6-2026-12-09.md](docs/runs/rc6-2026-12-09.md)).

### tiago-pick

<img src="docs/img/tiago-pick-isaac.jpg" width="480" alt="Isaac Sim view of the TIAGo++ robot standing between a blue box that is the table and a tan box that is the shelf">

PAL Robotics' TIAGo++ drives to a low table, looks at it with its head camera, picks up a block with its left
gripper, drives to a shelf and puts the block on it.

- Config: [tiago-pick.json](examples/tiago-pick/tiago-pick.json) ([raw](https://raw.githubusercontent.com/viam-labs/example-isaac-simulations/main/examples/tiago-pick/tiago-pick.json))
- Script: [tiago_pick.py](examples/tiago-pick/tiago_pick.py)
- Walkthrough: [examples/tiago-pick](examples/tiago-pick/README.md)
- Status: the block on the shelf, 3 runs in a row on 0.0.7-rc6 ([rc6-2026-12-09.md](docs/runs/rc6-2026-12-09.md)),
  and once more on 2026-12-10 ([files-2026-12-10.md](docs/runs/files-2026-12-10.md)). It needs 0.0.7-rc6 or later.
- Needs: the public File `isaac-tiago-dual-urdf` (downloaded automatically from Viam's Education organization).
  To use your own copy, see [Robot files (Files)](#robot-files-files).

### aloha-handover

<img src="docs/img/aloha-handover-isaac.jpg" width="480" alt="Isaac Sim view of two white Lite 6 arms standing on a wooden table, a red block between them">

Two arms pass a block across a table: the left arm sets it down in the middle, and the right arm picks it up from
there. Two Lite 6 arms stand in for the ALOHA.

- Config: [aloha-handover.json](examples/aloha-handover/aloha-handover.json) ([raw](https://raw.githubusercontent.com/viam-labs/example-isaac-simulations/main/examples/aloha-handover/aloha-handover.json))
- Script: [aloha_handover.py](examples/aloha-handover/aloha_handover.py)
- Walkthrough: [examples/aloha-handover](examples/aloha-handover/README.md)
- Status: the block made it across on 0.0.7-rc6 ([rc6-2026-12-09.md](docs/runs/rc6-2026-12-09.md)).

### vision-pick

A UR5e with a wrist camera sorts eight red and blue blocks into three bins. It finds the blocks with vision
services, not from known poses, and the script scores what it saw against the blocks' true poses. No picture yet.

- Config: [vision-pick.json](examples/vision-pick/vision-pick.json) ([raw](https://raw.githubusercontent.com/viam-labs/example-isaac-simulations/main/examples/vision-pick/vision-pick.json))
- Script: [vision_pick.py](examples/vision-pick/vision_pick.py) (`--vision shapes` is the default; `--vision pointcloud` is the other mode)
- Walkthrough: [examples/vision-pick](examples/vision-pick/README.md)
- Status: `--vision shapes` put 8 of 8 blocks in the right bin on 0.0.7-rc6 ([rc6-2026-12-09.md](docs/runs/rc6-2026-12-09.md)).
  `--vision pointcloud` is less reliable: 6 of 8, then 8 of 8, on 0.0.7-rc5 ([rc5-2026-12-07.md](docs/runs/rc5-2026-12-07.md)).
- Needs: four extra registry modules, which the config installs (`devrel:shape-finder`, `viam:detections-to-segments`,
  `viam:obstacles-pointcloud`, `viam-labs:grasp-pose`). The first boot is slower.

## Experimental cells

These cells run, but they do not finish the task every time.

### rail-tending

A UR5e on a 2.6 m floor rail moves parts from a parts table through machine A, then machine B, to an outfeed. No
picture: the one we have shows an older version of this cell.

- Config: [rail-tending.json](examples/rail-tending/rail-tending.json) ([raw](https://raw.githubusercontent.com/viam-labs/example-isaac-simulations/main/examples/rail-tending/rail-tending.json))
- Script: [rail_tending.py](examples/rail-tending/rail_tending.py)
- Walkthrough: [examples/rail-tending](examples/rail-tending/README.md)
- Status: 4 of 4 parts on 2026-12-10 ([files-2026-12-10.md](docs/runs/files-2026-12-10.md)). 2 of 4 twice on
  2026-12-09, same build ([rc6-2026-12-09.md](docs/runs/rc6-2026-12-09.md)). Tracked in
  [issue #1](https://github.com/viam-labs/example-isaac-simulations/issues/1).
- Needs: the public File `isaac-floor-rail-urdf` (downloaded automatically from Viam's Education organization).
  To use your own copy, see [Robot files (Files)](#robot-files-files).

### mobile-nav

<img src="docs/img/mobile-nav-isaac.jpg" width="480" alt="Isaac Sim view from above of a small wheeled robot in a walled pen with a blue box and a red box">

A small wheeled robot maps a walled pen with a lidar, then navigates to a goal. SLAM's heading after the mapping
lap varies from run to run, and the robot reaches the goal only when that error is small.

- Config: [rover-nav.json](examples/mobile-nav/rover-nav.json) ([raw](https://raw.githubusercontent.com/viam-labs/example-isaac-simulations/main/examples/mobile-nav/rover-nav.json)),
  and [rover-lidar.json](examples/mobile-nav/rover-lidar.json) without navigation
- Script: [rover_nav.py](examples/mobile-nav/rover_nav.py)
- Walkthrough: [examples/mobile-nav](examples/mobile-nav/README.md)
- Status: on the pinned build SLAM did not localize (0.0.7-rc5 and rc6, [rc6-2026-12-09.md](docs/runs/rc6-2026-12-09.md)).
  On 0.0.7-rc4 it passed 1 run in 3 ([rc5-2026-12-07.md](docs/runs/rc5-2026-12-07.md), baseline column).
- Needs: the registry module `viam-labs:nav-stack` 1.3.1, which the config installs.

## Quick start

Before you start: your Viam organization needs the simulation sandbox enabled (it bills that organization per
minute). If the machine page offers no way to simulate a machine, ask your Viam contact to enable it. To run the
scripts you also need this repository cloned, Python 3.11 or later and [uv](https://docs.astral.sh/uv/). The configs
need nothing else.

1. Create a machine in the [Viam app](https://app.viam.com). Use a new, empty machine: pasting a config replaces
   the machine's whole config.
2. Get the cell's JSON from its **Config** link in the gallery. On GitHub, click **Copy raw file**. Or fetch it:

   ```sh
   curl -L https://raw.githubusercontent.com/viam-labs/example-isaac-simulations/main/examples/pick/lite6-pick.json
   ```
3. Open the machine's CONFIGURE tab, click **JSON** at the top of the left sidebar, replace the contents with the
   cell's JSON and click Save.
4. Start the simulation. A new machine: in the setup banner choose to simulate the machine, then use the
   simulation's start button. A machine that has run a simulation before: use the start button in the machine's
   header. While it starts the header shows **PROVISIONING**. The first boot takes about 1 to 2 minutes;
   vision-pick takes longer because it also downloads four modules.
5. Open the 3D SCENE tab. You see the arm, the gripper, the tables and bins (drawn as grey obstacles) and the
   blocks. The CONTROL tab has the arm joints, the gripper and the cameras.
6. Run the cell's script:

   ```sh
   git clone https://github.com/viam-labs/example-isaac-simulations && cd example-isaac-simulations
   uv sync
   uv run python examples/<cell>/<script>.py <address> <api key id> <api key>
   ```

   On the machine's CONNECT tab, **SDK code sample** shows the machine address, and **API keys** lists the key ID
   and key (create one there if the list is empty). The script waits for the simulation to finish booting, so you
   can start it right after step 4. Each cell's walkthrough has its exact command.
7. Stop the simulation when you finish, with the stop button in the machine's header. It bills per minute while it
   runs. More in [docs/sandbox.md](docs/sandbox.md).

If you change the world's attributes (its props) or an arm's asset after the simulation has started, stop and start
the simulation. The module builds the stage at boot.

## Robot files (Files)

Three cells load their robot from a URDF in [`assets/`](assets/): the gantry, the floor rail and TIAGo. Isaac's URDF
importer reads local files only, so each URDF reaches the machine as a File, an archive package that you can see
under Fleet > Files in the Viam app. The three Files are public, in Viam's Education organization. The configs
download them automatically, so they work from any organization as they are.

| Asset folder | File | Version | Used by |
|---|---|---|---|
| `assets/gantry` | `isaac-gantry-urdf` | 0.0.3 | gantry-sort |
| `assets/rail` | `isaac-floor-rail-urdf` | 0.0.1 | rail-tending |
| `assets/tiago` | `isaac-tiago-dual-urdf` | 0.0.4 | tiago-pick |

To change the robot file or keep your own versions, upload your own copy and regenerate the config (needs the `viam` CLI, logged in):

```sh
uv run python scripts/upload_assets.py gantry 0.0.3 --org-id <your org id>
ISAAC_EXAMPLES_ASSET_ORG=<your org id> uv run python scripts/build_configs.py
```

Paste the regenerated JSON from `examples/<cell>/`. You do not need this to run the cells. The full procedure, the app route for single-file URDFs and how a
config names a File are in [docs/files.md](docs/files.md).

## Build your own sim

1. Copy the closest config. [lite6-pick.json](examples/pick/lite6-pick.json) is the smallest;
   [ridgeback-franka.json](examples/mobile-pick/ridgeback-franka.json) is a mobile manipulator.
2. Change the robot: set an arm's `asset` (`lite6`, `ur3e`, `ur5e`, `ur10`, `ur10e`, `ur16e`, `ur20`, `franka` or `uf850_g2`), or
   point `usd_path` at your own USD or URDF.
3. Add props (things that move) and obstacles (things that stay), and cameras.
4. Paste the config into a machine, start the simulation, and test it with a script or the CONTROL tab.
5. Stop the simulation.

How a cell is put together:

- `sim-world` (`viam-labs:isaac-sim:world`) owns the Isaac stage. Its `props` list holds the blocks, tables and
  bins. Its `world_state_store` attribute names the `world-state` service, which draws props in the 3D scene.
- Every other `viam-labs:isaac-sim` component has `"world": "sim-world"`.
- The scripts plan with the builtin motion service, as they would for a real arm.

Isaac's physics and Viam's motion planner each keep their own list of what is in the world:

| Thing | Isaac physics and cameras | 3D scene | Motion planner |
|---|---|---|---|
| Prop in `sim-world` | yes | yes, through the world state store | no, unless your script passes it as an obstacle ([how](#plan-around-moved-props)) |
| `rdk:builtin:obstacle` | no | yes | yes |
| Fixed prop with `"world_state": false` | yes | no | no |
| `viam-labs:isaac-sim:obstacle` (module README) | yes | yes | yes |

In this repo a table or bin is an obstacle plus a matching fixed prop, so physics and the planner both see it.
`scripts/build_configs.py` writes both from one description. The `viam-labs:isaac-sim:obstacle` model does both from
one definition, per the module's README; no cell here uses it yet.

Building with Claude? [CLAUDE.md](CLAUDE.md) holds the steps, the facts that cost time, and the checks a new cell
must pass. For the Viam Sim Jam you submit a module and a machine JSON, and everything runs in simulation.

More: [differences from the MuJoCo cells](docs/differences-from-mujoco.md) (also the glossary),
[the sandbox](docs/sandbox.md), [maintainers](docs/maintainers.md), and the
[module's README](https://github.com/viam-modules/viam-isaac-sim#readme) for every attribute.

## Plan around moved props

The motion planner does not read the world state store. A prop you move in the sim reaches the planner only if
you pass it in the `world_state` argument of `motion.move`. `common/world_state.py` reads the store and builds
that argument:

```python
from common.world_state import obstacles_from_store

# vision-pick: plan around every block except the one being picked
ws = await obstacles_from_store(robot, "world-state", exclude=("red_1",))
await motion.move(component_name="pick-gripper", destination=dest, world_state=ws)
```

Config the machine needs: a service with `"api": "rdk:service:world_state_store"` and
`"model": "rdk:builtin:builtin"` (viam-server 1.17 or newer), and the `viam-labs:isaac-sim` world publishing to it.
Every config in `examples/` has this, with the store named `world-state`. The module's own default name is
`world_state_store`; pass that name if your machine uses it. A machine with no store (a config of your own) must
add the service. Each prop must also be published: `"world_state": false` leaves it out.

Which cells have something to plan around: `pick` publishes only `pick_block`, so excluding it leaves an empty
`WorldState`. `vision-pick`, `gantry-sort`, `rail-tending` and `depalletize` publish several props.

- Live-tested on 2026-12-10 ([run log](docs/runs/obstacles-from-store-live-2026-12-10.log)). On `pick`, moving the
  gripper through `pick_block` with the helper's `WorldState` lifted the arm about 23 mm over the block and left it
  in place; without it the arm pushed the block about 95 mm. On `gantry-sort` the store read, exclusion and pose
  accuracy checks passed.
- On `gantry-sort` the hand's fingers have no planning geometry (the hand's `tool0` is a leaf link). In the live
  test, a `motion.move` that drove the hand through a 60 mm block at finger height pushed the block instead of
  routing around it, with or without the helper's `WorldState`. The gantry's own links were not checked.
- The helper takes every world-frame box, sphere and capsule in the store, including shapes another tool drew
  there. Meshes and transforms whose parent is not `world` are skipped with a warning.
- A store keeps its transforms after the sim stops, so props from an earlier run stay obstacles until removed.
  Poses lag the sim by up to one sync period (5 Hz by default); rebuild the `WorldState` after a prop settles.
- Props of type `usd` are published as bounding boxes unless they have a `collider`.
- Exclude the pick target, or the grasp move fails. Exclude a held prop too: its obstacle stays at the pose it had
  when you built the `WorldState`, while the prop moves with the gripper. `allows` (gripper frame, prop label) in a
  `CollisionSpecification` is an untested alternative for the approach only.
- Obstacle labels must be unique, and the planner rejects a label equal to a frame name that carries geometry,
  to `<name>_origin`, or to `<component>:<link>`. A bare geometry label such as `floor` is fine. The helper
  renames a store label that matches one of these (read from the resource names and the frame system config), with
  a warning; for example a prop named `table` becomes `table_store`. It cannot see labels of obstacles you add
  yourself: pass them as `extra_labels`.
- `exclude` takes a list or tuple. A bare string raises `TypeError`. A failed store read raises instead of
  returning fewer obstacles; use the optional `timeout=` (seconds) to bound each store call.

## Limits

- Changing the world's attributes or an arm's asset needs a simulation restart. When in doubt, restart.
- gantry-sort, rail-tending and tiago-pick download a public File from Viam's Education organization when the
  machine starts; see [Robot files (Files)](#robot-files-files).
- The module has no conveyor belt yet, so `conveyor-pick` and `parcel-sort` are in progress. Other module features
  that arrived in 0.0.7 (suction gripper, force-torque sensor, range sensor) are not used by these cells yet.
- Tables and bins draw grey in the 3D scene.

The gaps we found in the module are in [docs/upstream-issues.md](docs/upstream-issues.md).

## License

Apache-2.0; see [LICENSE](LICENSE) and [NOTICE](NOTICE).
