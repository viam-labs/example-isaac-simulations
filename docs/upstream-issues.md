# Gaps and bugs in viam-modules/viam-isaac-sim

The PRs [#55](https://github.com/viam-modules/viam-isaac-sim/pull/55) (item 4),
[#56](https://github.com/viam-modules/viam-isaac-sim/pull/56) (starting pose for an arm that shares a robot),
[#57](https://github.com/viam-modules/viam-isaac-sim/pull/57) (item 3),
[#58](https://github.com/viam-modules/viam-isaac-sim/pull/58) (suction gripper) and
[#79](https://github.com/viam-modules/viam-isaac-sim/pull/79) (the stage-kinematics fix below) are merged. Item 1: main now warns
that the prim stays until a restart. Items 2 and 5 and the other gaps have no PR or issue. Item 6 below was written
against 0.0.7-rc4: 0.0.7 has since added the suction gripper, force-torque sensor, range sensor, photo-eye, scale,
spawner, jackal base, ackermann kinematics and `mount_prim`. The conveyor belt is the one gap left.

Found while building these examples on `viam-labs:isaac-sim` 0.0.7-rc4 in the simulation sandbox.

## 1. Swapping an arm's `asset` under the same name keeps the old prim

Change `pick-arm` from `"asset": "lite6"` to `"asset": "ur5e"` on a running machine. The arm fails to build:
`arm joints ['shoulder_pan_joint', …] not found in articulation dof_names: ['joint1', …]`. `/World/pick_arm` still
holds the Lite6. Only a module (sim) restart clears it. Expected: respawn, or the same "requires restarting the
module" warning the world logs for world changes.

## 2. UR5e + Robotiq 2F-85 stalls on folded descents at 60 deg/s

Repro (no motion service, no props in the way), `max_joint_deg_s: 60`, `max_joint_deg_s2: 120`:

```
MoveToJointPositions [-200.3, -98.6, 132.5, -124.0, -90, 239.7]
MoveToJointPositions [-200.3, -84.8, 140.05, -145.2, -90, 239.7]
→ TimeoutError … stuck joints: j3: at -105.9 want -145.2, j4: at -93.5 want -90.0
```

wrist_1 is driven the wrong way while the shoulder lowers, the hand tilts about 36 deg and the fingertips land on
a table 5 mm above the floor. At 30/60 the same two commands reach the target to 0.01 deg. `dynamics_metadata`:
wrist max_effort 28 N·m, drive_damping wrist_2 3.5 and wrist_3 0.25 against stiffness 225781/57300. After a
stall, wrist joints have been read at 43.9 rad and 5630 deg (wound up), and every later plan is refused for joint
limits.

## 3. The 2F-85 opens along the gripper frame's y

`GetGeometries` serves the jaw box as 36 x 146 x 153 mm (146 along y). Consumers that assume x (for example
`viam-labs:grasp-pose` with `opening_axis: "x"`, which is what the MuJoCo examples use) grasp 40 x 80 blocks
across the 80 mm side. Worth a line in the module's README next to the TCP offset.

## 4. Lite6 `IsHoldingSomething` errors with `sensorless: true`

`IsHoldingSomething` on a `lite6_gripper` with `sensorless: true` (as the README recommends) fails with
`Exception - Failed to get contact force matrix from backend` (omni.physics.tensors `get_contact_force_matrix`).
The README says sensorless mode reports the latched grip state, which should not need contact forces.

## 5. `joint_names` gripper default gains are too soft to lift

With the default `drive_stiffness` / `drive_damping` (2000 / 100) a two-finger URDF hand closes on a 0.3 kg, 60 mm
block (jaw stops at the block, `is_holding_something` true) but the block stays on the table when the arm lifts.
50000 / 1000 carries it. A higher default, or a note in the README, would save the next user the search.

## 6. Feature gaps for the remaining MuJoCo examples

- A suction gripper (Robotiq ePick): `vision-pick-suction`, MuJoCo `gantry-sort`, `conveyor-pick`, `depalletize`.
- A `gantry` API model. A URDF with prismatic joints loaded as an `arm` already works (see
  `assets/gantry/gantry.urdf` here), but scripts that use `Gantry.move_to_position` cannot.
- A `force_torque` sensor (`ur5e-pick`'s `wrist-ft`).
- Conveyor belts: a fixed prop (or a `motor`) with a surface velocity that carries dynamic props
  (`conveyor-pick`, `parcel-sort`). Today a belt can only be faked by teleporting props with `set_prop_pose`.
- Spawning and removing props at runtime: a spawner with size / mass classes, a pool and despawn zones
  (`conveyor-pick`, `parcel-sort`). Props exist only from boot; `add_usd` adds non-prop prims that cannot be
  moved or removed.
- Sensors: a photo-eye (beam break count), a scale (weight, stable), range sensors (bumpers), wrist
  force-torque (`parcel-sort`, `mobile-nav` rover-avoid, `ur5e-pick`, mobile-pick `sensor_check.py`).
- Bases: an ackermann (car-like) drive (`car-nav.json`), a Husky preset, and a base's pose in the frame
  system for wheeled bases (only the holonomic `planar_joints` base moves its frame today), and base
  geometry from `GetGeometries` (nav-stack reads the footprint from it; the Jetbot serves none).
- Mounting a known arm asset on another articulation or moving prim (a UR5e on a rail, a UR5e on a
  Husky); today that needs one URDF / USD holding both.
- A starting pose for URDF arms: `initial_joint_positions_deg` is for known assets only, so a URDF arm spawns at
  zero joints (rail-tending's UR5e lies straight out, and the first plan from there times out).
- Robot presets for the multi-limb cells: ALOHA (two ViperX 300 S). TIAGo++ is ported from a URDF in this repo
  (`assets/tiago`), one arm component per limb.
- Stage kinematics lose the yaw of a joint frame pitched 90 degrees: `stage_geometry._rpy` tests `|r20| < 1 - 1e-9`,
  but float32 stage transforms give `1 - 1e-7`, so `asin` reads the pitch 0.03 degrees off and the yaw comes from
  `atan2` of rounding noise. TIAGo++'s `arm_left_4/5/6` were served as `0 -89.97 0` (URDF `0 -90 +-90`), putting the
  left arm's end 350 mm from Isaac's. Fixed by viam-isaac-sim#79 (released in 0.0.7-rc6; found on branch `fix/stage-rpy-gimbal`): pitch from `atan2(-r20, hypot(r00, r10))`, gimbal branch below a 1e-6 cosine; tiago-pick passes with it.
- Coloured obstacles in the 3D scene: fixed props published to the store are drawn under the grey of a coincident
  `rdk:builtin:obstacle`.
