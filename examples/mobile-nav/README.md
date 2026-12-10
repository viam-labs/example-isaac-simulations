# Mobile navigation

A wheeled base in a 3 m walled pen with two boxes: a lidar, odometry, and
[`viam-labs:nav-stack`](https://github.com/viam-labs/nav-stack) SLAM and navigation. It is the Isaac counterpart of the
MuJoCo [mobile-nav](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples/mobile-nav) cell's `rover-lidar`
and `rover-nav` configs.

- [`rover-lidar.json`](rover-lidar.json): the pen, the rover, its lidar and odometry.
- [`rover-nav.json`](rover-nav.json): the same plus nav-stack (`slam`, `nav`, `nav-view`), pinned to 1.3.1.
- [`rover_nav.py`](rover_nav.py): the map run and the goal run.

**Status: experimental. On the pinned build SLAM did not localize (0.0.7-rc5 and rc6); on 0.0.7-rc4 it passed 1 run in 3.** The base, lidar and odometry work, and nav-stack builds a map and
navigates in it. But SLAM's heading at the end of the mapping lap is off by 13–76 degrees from run to run (see
[Runs](#runs)). Only when it is small does SLAM localize at the spawn and the rover reach the goal.

## How this cell differs from MuJoCo's

- The rover is NVIDIA's Jetbot (the module's `jackal` base is also available since 0.0.7; this cell does not use it). It spawns facing world +x (MuJoCo's rover faces +y),
  so nav-stack's map frame is the world frame.
- The walls and boxes are fixed props (Isaac, which the lidar's rays hit) and obstacles (the 3D scene).
- `slam` gives the lidar's mount explicitly (`x`-forward, 150 mm up). Isaac's lidar reports x-forward points
  (measured: box-a's returns are at +45 degrees, where box-a is). Per nav-stack's docs, a mount left to the frame
  system is converted from Viam's y-forward base axes to nav-stack's x-forward ones; the explicit mount avoids
  depending on that conversion. Both ways the runs ended off the goal.
- The lap is MuJoCo's: drive each side without stopping, spin a full turn at each corner, and map while moving.
  An earlier version mapped only from full stops (nav-stack's `map_when_still`) and stopped every 400 mm; its heading
  drifted 5–9 degrees per turn and it never passed.
- The goal is (0, 1100) mm (MuJoCo: 1200).
- The world runs at real time (`real_time: true`), since SLAM integrates the odometry over the wall clock.
- Not ported: `rover-avoid` (the module's `range_sensor` arrived in 0.0.7; this cell does not use it yet), `husky-lidar`
  (the module has no Husky asset; its `jackal` base stands in) and `car-nav` (ackermann kinematics arrived in 0.0.7;
  this cell does not use them yet).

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

## Runs

Not passing reliably. With the current (continuous) lap, on one boot:

| Run | SLAM vs truth at the end of the lap | Result | Log |
|---|---|---|---|
| 1 | 13 degrees, 110 mm off | localized at the spawn; goal `succeeded`, rover 196 mm off: **pass** | [log](../../docs/runs/mobile-nav-continuous-1.log) |
| 2 | 76 degrees, 470 mm off | did not localize at the spawn: fail | [log](../../docs/runs/mobile-nav-continuous-2.log) |
| 3 | 28 degrees, 380 mm off | did not localize at the spawn: fail | [log](../../docs/runs/mobile-nav-continuous-3.log) |

With the earlier stop-and-go lap ([log](../../docs/runs/mobile-nav-rover-nav.log),
[earlier log](../../docs/runs/mobile-nav-rover-nav-early.log)), the end-of-lap heading was 22 degrees off, the spawn
check failed, and two goal runs from before that check ended 318 mm and (not logged) 518 mm from the goal. In probe
runs, not logged:
- the lidar's nearest return to box-a was at +45 degrees, 0.71 m away, where box-a is;
- the odometry read +31 deg/s turning left and +0.106 m/s forward;
- each stop-and-go 90-degree turn added 5–9 degrees to SLAM's heading;
- the sim ran at real time through the turns (sim time / wall time 1.000–1.004);
- removing the odometry's noise did not change the drift.

The cause of the run-to-run heading error (nav-stack's scan matching in a square pen that looks the same every
quarter turn, or the Jetbot's turning) is still open.

| Isaac | 3D scene |
|---|---|
| ![Isaac Sim view of mobile-nav](../../docs/img/mobile-nav-isaac.jpg) | ![Viam 3D scene of mobile-nav](../../docs/img/mobile-nav-3d-scene.jpg) |

The cell has no arm, so its simulation stops after 60 minutes however much the rover drives.
