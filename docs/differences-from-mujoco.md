# Differences from the MuJoCo cells

Each difference is deliberate. Component names are the same as MuJoCo's.

| Difference | Isaac | MuJoCo | Reason |
|---|---|---|---|
| Lite6 gripper TCP z | 83.6 mm | 81.1 mm | 83.6 mm is the Isaac Lite6 gripper's grip point |
| Robotiq 2F-85 TCP z | 134 mm | 155.8 mm | 134 mm is the Isaac 2F-85's grip point |
| UR5e starting joints | home, `[-90, -90, 90, -90, -90, 0]` deg | all zero | From zero joints the arm lies at table height and the planner's first IK answers swing it through the table |
| vision-pick arm speed | 30 deg/s, 60 deg/s^2 | 60 deg/s, 120 deg/s^2 | The Isaac UR5e's 28 N·m wrist lags at 60 deg/s on folded descents, tilts the hand onto the table and stalls; 30/60 tracks |
| `wrist-cam` offset | 150 mm out from the flange | 100 mm | At 100 mm the Isaac 2F-85's body is in view, and obstacles-pointcloud merges it with the block under it |
| grasp-pose `opening_axis` | `"y"` | `"x"` | Isaac's 2F-85 opens along the gripper's y axis. Measured: grasping a 40 x 80 block with `"x"` closed the jaw to 9.9 deg; turned 90 deg it closed to 22.5 deg |
| `pick.py` grasp height (ur5e) | at least 24 mm above the table | n/a (MuJoCo has no pick script) | The 2F-85's planning jaw box reaches 19 mm past the TCP, so the grasp stays 19 + 5 mm above the surface or the planner reports a collision |
| Bins | 5 fixed cube props plus an `rdk:builtin:obstacle` with 5 boxes | loads `bin.stl` | The module has no mesh props. Same size: 150 x 150 x 80 mm, 5 mm walls |
| Table and bin colour in the 3D scene | grey (TODO-COLOR) | coloured | `rdk:builtin:obstacle` has no colour attribute |
| Force-torque sensor | none | `wrist-ft` in ur5e-pick | `viam-labs:isaac-sim` has no force-torque model |
| Textures, skybox, directional light | none | present | The module has a dome light only |
| `scene-pick.json` | not ported | MJCF workbench scene | It is specific to MJCF |
| `vision-pick-suction.json` | not ported | present | The module has no suction gripper yet |
| `gantry-sort` | not ported | present | Needs a suction gripper and a gantry model |
| Module version | pinned to 0.0.7-rc4 | local module | Registry module, pinned rather than `latest` |
