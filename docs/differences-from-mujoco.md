# Differences from the MuJoCo cells

Each difference is deliberate. Component and service names are the same as MuJoCo's except for these (checked by
diffing each config's names against MuJoCo's): gantry-sort's `hand` replaces `cup`; `ur5e-pick` has no `wrist-ft`;
aloha-handover has no `aloha` robot component (two separate arms) and no `builtin` motion service entry (the
builtin service is always present); mobile-pick has `base` and `base-joints` where MuJoCo has `husky`, no
`torso-imu`, and adds a `world-state` service; rail-tending has `machine-a` and `machine-b`, one obstacle each,
where MuJoCo has a base and four walls per machine (`machine-a-base`, `machine-a-back` and so on). Cells not ported: `conveyor-pick` and `parcel-sort` (see the end).

## Terms

The *stage* is Isaac Sim's scene, the 3D world its physics and cameras run in. A *prim* is one object on that stage (an arm link, a block, a table). The *TCP* (tool centre point) is the point on the gripper that is meant to touch the object; `tcp z` in a config is its offset from the flange. *CBiRRT* is the motion service's default planner, a sampling planner that grows trees of arm poses from the start and the goal. The *frame chain* of a component is the list of frames from the world to it; the planner moves every joint in that chain.

## The differences

| Difference | Isaac | MuJoCo | Reason |
|---|---|---|---|
| Lite6 gripper TCP z | 83.6 mm | 81.1 mm | 83.6 mm is the Isaac Lite6 gripper's grip point |
| Robotiq 2F-85 TCP z | 134 mm | 155.8 mm | 134 mm is the Isaac 2F-85's grip point |
| UR5e starting joints | home, `[-90, -90, 90, -90, -90, 0]` deg | all zero | From zero joints the arm lies at table height and the planner's first IK answers swing it through the table |
| aloha-handover and rail-tending arm speed | 30 deg/s, 60 deg/s^2 | 60 deg/s | The Isaac configs use 30 deg/s for every arm (vision-pick's row gives the measured reason for the UR5e; no measurement is recorded for the Lite6 and rail cells). depalletize and pick use 30 deg/s in MuJoCo too, so they do not differ |
| vision-pick arm speed | 30 deg/s, 60 deg/s^2 | 60 deg/s, 120 deg/s^2 | The Isaac UR5e's 28 N·m wrist lags at 60 deg/s on folded descents, tilts the hand onto the table and stalls; 30/60 tracks |
| `wrist-cam` offset | 150 mm out from the flange | 100 mm | At 100 mm the Isaac 2F-85's body is in view, and obstacles-pointcloud merges it with the block under it |
| grasp-pose `opening_axis` | `"y"` | `"x"` | Isaac's 2F-85 opens along the gripper's y axis. Measured: grasping a 40 x 80 block with `"x"` closed the jaw to 9.9 deg; turned 90 deg it closed to 22.5 deg |
| `pick.py` grasp height (ur5e) | at least 24 mm above the table | n/a (MuJoCo has no pick script) | The 2F-85's planning jaw box reaches 19 mm past the TCP, so the grasp stays 19 + 5 mm above the surface or the planner reports a collision |
| Bins | 5 fixed cube props plus an `rdk:builtin:obstacle` with 5 boxes | loads `bin.stl` | These cells build the bin from box props. (The module has `usd` props, which could load a mesh; not tried here.) MuJoCo's mesh is 150 x 150 x 80 mm with 5 mm walls; the boxes scale with each cell's bin (vision-pick: 1.5 x 1.5 x 1, so 225 x 225 x 80 mm with 7.5 mm walls and a 5 mm floor) |
| Table and bin colour in the 3D scene | grey | coloured | `rdk:builtin:obstacle` has no colour attribute. Publishing the coloured props to the world state store as well does not help: the coincident grey obstacle hides them. Kept grey so the motion planner sees tables and bins |
| Force-torque sensor | none | `wrist-ft` in ur5e-pick | The module has a `force_torque` sensor (0.0.7); this cell does not use it yet |
| Textures, skybox, directional light | none | present | The module has `lighting` (the same config as MuJoCo's) and a `visual_material` attribute (`wood`, `brushed_metal`) for props and obstacles; these cells use neither yet and keep Isaac's default lights |
| `scene-pick.json` | not ported | MJCF workbench scene | It is specific to MJCF |
| `vision-pick-suction.json` | not ported | present | The module has a `suction` gripper (0.0.7); no cell uses it yet |
| `gantry-sort` gantry | `assets/gantry/gantry.urdf` loaded as an `arm` (3 prismatic joints), delivered as the Education File `isaac-gantry-urdf` | `gantry` component | No gantry model in the module; scripts use `arm.move_to_joint_positions` (mm) where MuJoCo's `--direct` uses `Gantry.move_to_position` |
| `gantry-sort` gripper | two-finger `hand` (URDF finger joints, `joint_names` gripper) grips the block's upper half | ePick `cup` stops on the block's top | The module has a `suction` gripper (0.0.7); this cell does not use it yet |
| Module version | pinned to 0.0.7-rc6 (the same build as 0.0.7) | local module | Registry module, pinned rather than `latest` |
| Robotiq 2F-85 `sensorless` | not set (contact sensing) | `true` | Isaac's 2F-85 reports holding from contact and jaw position, which the scripts use |
| Lite6 gripper extras | `jaw_layout: "wide"`, `grab_timeout_sec: 20`; `sensorless: true` (as in MuJoCo's lite6-pick; aloha-handover's Lite6 grippers set it too, where MuJoCo's ViperX grippers do not) | none | The module's documented Lite6 settings |
| `first_run_timeout` | `2h0m0s` on the module | none | Isaac's first download outside the sandbox can take long |
| gantry-sort held block | a 56 mm box on the hand | 60 mm | 4 mm smaller so the planner does not see the held block touching the fingers |
| depalletize gripper | Robotiq 2F-85, grips each carton 35 mm below its top; turned 180 deg over the conveyor | ePick on the carton's top | The module has a `suction` gripper (0.0.7); this cell does not use it yet. The 2F-85 is what the runs in [docs/runs](runs/) used |
| depalletize cartons | 160 x 60 x 100 mm, 0.3 kg, 70 mm apart across the grasp | 190 x 150 x 150 mm, 1 kg, 8 mm apart | The 2F-85 opens to 85 mm and its fingers need room between cartons; 190 x 70 x 150 mm 1 kg and then 0.5 kg cartons slipped or turned in the grip and tipped over on the belt |
| aloha-handover arms | two Lite6 arms with their grippers, 700 mm apart, separate components | one ALOHA robot file, two ViperX 300 S limbs 938 mm apart | No ALOHA asset in the module; a Lite6 reaches about 440 mm |
| aloha-handover targets | block from -100 to 0 to +100 mm; the left gripper waits at (-200, 150, 250) | -200, 0, +200 mm; waits over its start | Lite6 reach; the Lite6 grippers' wide planning boxes collide at 100 mm |
| mobile-pick robot | Isaac's RidgebackFranka (holonomic base, Franka Panda, two-finger hand) | Husky with a UR5e and a 2F-85 | No Husky asset, and the RidgebackFranka is one robot USD with its own Franka (since viam-isaac-sim#66 a known arm can be mounted on a link of another articulation with `mount_prim`, as on the rail, but this cell does not mount one on the base). The RidgebackFranka's base pose is in the frame system (`base-joints`), so the script plans in the world frame |
| mobile-nav rover | NVIDIA Jetbot, spawns facing +x; walls and boxes are fixed props and obstacles | Viam Rover facing +y | The Jetbot was used; the module's `jackal` base is also available (0.0.7), but this cell does not use it yet |
| mobile-nav runs | `rover-lidar.json`, `rover-nav.json`: map lap (MuJoCo's continuous lap) and goal run to (0, 1100) mm (MuJoCo: 1200); explicit lidar mount | also rover-avoid (bumpers, depth, surprise), husky-lidar, car-nav | The module has the `range_sensor` (bumpers) and an ackermann `base` kinematics (0.0.7); these cells do not use them yet. It has no Husky asset (the `jackal` base stands in for it) |
| rail-tending robot | `assets/rail/rail.urdf` (File `isaac-floor-rail-urdf`): a rail alone, loaded as an `arm` (`rail`, mm); the module's known `ur5e` is mounted on its carriage (`arm`, framed on `rail`) | `rail` gantry carrying the UR5e asset | The module has no gantry model, so the rail is an `arm`; mounting a known arm on it uses `mount_prim` (viam-isaac-sim#66, in 0.0.7-rc6) |
| `conveyor-pick`, `parcel-sort` | not ported | belt, spawner, photo-eye, scale, ePick | The module has the spawner, photo-eye, scale and suction gripper (0.0.7), but no conveyor belt (gaps in [upstream-issues.md](upstream-issues.md)) |
| tiago-pick robot | `assets/tiago/tiago.urdf` (File `isaac-tiago-dual-urdf`; converted from the same mujoco_menagerie model), one articulation; each limb an arm component on its joints; the base on virtual x / y / yaw joints; +X forward | a `robot` component with arm limbs on a diff-drive base; +Y forward | The module has no `robot` component. Arm efforts are raised to at least 100 N m and both finger joints get the gripper's force (see `assets/tiago/README.md`). The torso starts at 0 mm, not 175 (a prismatic starting pose needs viam-isaac-sim#62) |
| tiago-pick script | the block and the table / shelf padded 40 mm on approach, straight descents, 120 mm approach height, replans a plan ending a rounding error past a joint limit | bare obstacles, 80 mm | Without the margins the fingertips knocked the block and the arm clipped the shelf (cause not isolated); RDK's IK can overshoot a limit by 0.0004 degrees |
