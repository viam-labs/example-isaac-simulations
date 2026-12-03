# Differences from the MuJoCo cells

Each difference is deliberate. Component names are the same as MuJoCo's, except gantry-sort's gripper (`hand`, not
`cup`) and `ur5e-pick`'s missing `wrist-ft`.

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
| Table and bin colour in the 3D scene | grey | coloured | `rdk:builtin:obstacle` has no colour attribute. Publishing the coloured props to the world state store as well does not help: the coincident grey obstacle hides them. Kept grey so the motion planner sees tables and bins |
| Force-torque sensor | none | `wrist-ft` in ur5e-pick | `viam-labs:isaac-sim` has no force-torque model |
| Textures, skybox, directional light | none | present | The module has a dome light only |
| `scene-pick.json` | not ported | MJCF workbench scene | It is specific to MJCF |
| `vision-pick-suction.json` | not ported | present | The module has no suction gripper yet |
| `gantry-sort` gantry | `assets/gantry/gantry.urdf` loaded as an `arm` (3 prismatic joints), delivered as the Education archive package `isaac-example-gantry` | `gantry` component | No gantry model in the module; scripts use `arm.move_to_joint_positions` (mm) where MuJoCo's `--direct` uses `Gantry.move_to_position` |
| `gantry-sort` gripper | two-finger `hand` (URDF finger joints, `joint_names` gripper) grips the block's upper half | ePick `cup` stops on the block's top | No suction gripper in the module |
| Module version | pinned to 0.0.7-rc4 | local module | Registry module, pinned rather than `latest` |
| Robotiq 2F-85 `sensorless` | not set (contact sensing) | `true` | Isaac's 2F-85 reports holding from contact and jaw position, which the scripts use |
| Lite6 gripper extras | `jaw_layout: "wide"`, `grab_timeout_sec: 20` | none | The module's documented Lite6 settings |
| `first_run_timeout` | `2h0m0s` on the module | none | Isaac's first download outside the sandbox can take long |
| gantry-sort held block | a 56 mm box on the hand | 60 mm | 4 mm smaller so the planner does not see the held block touching the fingers |
