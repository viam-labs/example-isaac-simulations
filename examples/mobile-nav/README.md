# Mobile navigation

A wheeled base in a 3 m walled pen with two boxes: a lidar, odometry, and
[`viam-labs:nav-stack`](https://github.com/viam-labs/nav-stack) SLAM and navigation. It is the Isaac counterpart of the
MuJoCo [mobile-nav](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples/mobile-nav) cell's `rover-lidar`
and `rover-nav` configs.

- [`rover-lidar.json`](rover-lidar.json): the pen, the rover, its lidar and odometry.
- [`rover-nav.json`](rover-nav.json): the same plus nav-stack (`slam`, `nav`, `nav-view`), pinned to 1.3.1.
- [`rover_nav.py`](rover_nav.py): the map run and the goal run.

**Status: partly verified.** The base, lidar and odometry work, and nav-stack builds a map and navigates in it. But
SLAM's heading drifts (see [Verified runs](#verified-runs)), so the rover ends 300–500 mm from the goal and the
script fails.

## How this cell differs from MuJoCo's

- The rover is NVIDIA's Jetbot, the module's only wheeled preset. It spawns facing world +x (MuJoCo's rover faces +y),
  so nav-stack's map frame is the world frame.
- The walls and boxes are fixed props (Isaac, which the lidar's rays hit) and obstacles (the 3D scene).
- `slam` gives the lidar's mount explicitly (`x`-forward, 150 mm up). Isaac's lidar reports x-forward points
  (measured: box-a's returns are at +45 degrees, where box-a is). Per nav-stack's docs, a mount left to the frame
  system is converted from Viam's y-forward base axes to nav-stack's x-forward ones; the explicit mount avoids
  depending on that conversion. Both ways the runs ended off the goal.
- `slam` maps from scans taken at full stops (`map_when_still`), so the lap stops every 400 mm and after every turn.
  MuJoCo's lap drives continuously and spins in place at each corner.
- The world runs at real time (`real_time: true`), since SLAM integrates the odometry over the wall clock.
- Not ported: `rover-avoid` (no range sensor for the bumpers in the module), `husky-lidar` (no Husky), `car-nav`
  (no ackermann drive).

## Run

Paste `rover-nav.json` into a machine and start its simulation (see the [Quick start](../../README.md#quick-start)).
The first boot also installs nav-stack. Then:

```sh
uv run python examples/mobile-nav/rover_nav.py <address> <api key id> <api key>               # map, then goal
uv run python examples/mobile-nav/rover_nav.py <address> <api key id> <api key> --run goal    # goal only, on the saved map
```

The map run drives a lap with `slam` in mapping mode, then saves the map. The goal run resets the world, localizes
SLAM at the spawn, and sends `navigate_to_point` to (0, 1100) mm. It passes if the rover ends within 300 mm of the
goal.

## What you should see

In Isaac, the Jetbot drives the pen. In the 3D SCENE tab, the walls and boxes are grey obstacles, and the lidar's
point cloud is under Point clouds. The Jetbot itself is not drawn: the module serves no geometry for a wheeled
base, and its frame stays at the spawn (the module documents both).

## Verified runs

- Lidar and odometry (probe script, not committed): box-a's nearest return is at +45 degrees, 0.71 m away, and box-b's
  is behind the rover on its right, both where they are in the world. Turning left reads +31 deg/s, and driving
  forward reads +0.106 m/s along y.
- Map lap: 106–132 s. At its end, SLAM's pose is 23–48 degrees off the true heading
  ([log](../../docs/runs/mobile-nav-rover-nav.log)).
- Goal runs before the spawn localization check was added: nav-stack reported `succeeded` both times, but the rover
  ended 318 mm and 518 mm from the goal ([log](../../docs/runs/mobile-nav-rover-nav-early.log)).
- With the check, SLAM does not localize at the spawn (pose about 200 mm and 18 degrees off), so the script stops
  there.
- Measured on a fresh map: each 90-degree turn adds 5–9 degrees to SLAM's heading, and nothing corrects it, since
  the square pen looks the same every quarter turn. The simulation ran at real time through every turn (sim time /
  wall time 1.000–1.004, read from the world's `perf_totals` around each turn), so a slow sim is not the cause, and
  removing the odometry's noise did not change it. Working out the cause (nav-stack's yaw integration or scan
  matching, or the Jetbot's turning) is still to do.

| Isaac | 3D scene |
|---|---|
| ![](../../docs/img/mobile-nav-isaac.jpg) | ![](../../docs/img/mobile-nav-3d-scene.jpg) |

The cell has no arm, so its simulation stops after 60 minutes however much the rover drives.
