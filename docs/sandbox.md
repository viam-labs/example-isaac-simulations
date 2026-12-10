# The simulation sandbox

A machine's saved config can start an Isaac Sim environment in the cloud. The machine's viam-server and the
`viam-labs:isaac-sim` module run in that environment, and the machine page shows it as the machine's simulation.

## Start, stop, restart

- Start: on the machine page, use the setup banner (simulate the machine), then the simulation's start button. The
  first boot takes about 1 to 2 minutes; the machine goes online when Isaac has loaded the stage.
- Stop: use the simulation's stop button in the machine's header.
- Restart: stop, then start. The machine's config is kept.

## Billing and idle limit

The sandbox bills per minute while a simulation runs. The sandbox stops a simulation after 60 minutes unless an
arm moved in that time, so stop it when you finish rather than relying on the limit.

## Which changes need a restart

| Change | Takes effect |
|---|---|
| The world's attributes, including `props` | after a restart |
| An arm's `asset`, `usd_path` (including a new File version, such as the gantry's) or `initial_joint_positions_deg` | after a restart |
| A gripper's `drive_stiffness` / `drive_damping` | after a restart (a live save did not change grip force) |
| Camera frame or `target`, arm `max_joint_deg_s`, services, obstacles | live, within about 25 s of saving |

A world change on a running simulation is rejected: the module logs
`isaac sim is already running; world config changes require restarting the module`. Stop and start the
simulation to apply it (the simulation's stop button, then its start button, in the machine's header). When in doubt, restart.

## Scripts and boot

The example scripts call `common.connect`, which retries until the machine is reachable and then waits for every
configured resource to report READY and for `sim-world` to answer its `status` command. Start a script right
after starting the simulation and it waits for the boot.

## Logs

Open the machine's LOGS tab in the Viam app and filter by `sim-world` or `isaac-sim` to see the module's output.
Boot errors, world-config rejections and Isaac warnings appear there.
