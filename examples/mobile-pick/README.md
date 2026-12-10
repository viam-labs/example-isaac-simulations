# Mobile pick

A mobile manipulator drives to table A, picks up a block, turns and drives to table B, and sets the block down there.
It is the Isaac counterpart of the MuJoCo [mobile-pick](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples/mobile-pick)
cell.

- [`ridgeback-franka.json`](ridgeback-franka.json): the cell.
- [`mobile_pick.py`](mobile_pick.py): the task script.

## How this cell differs from MuJoCo's

`viam-labs:isaac-sim` has no Husky asset, and this cell does not mount a known arm on the base (`mount_prim`, added in 0.0.7, can), so the robot is Isaac's
RidgebackFranka (a holonomic Clearpath Ridgeback with a Franka Panda and its two-finger hand), loaded from the
Isaac asset server:

- `base-joints` (arm API) loads the robot's USD and owns its virtual x / y / yaw joints. It serves the module's
  `ridgeback_planar.urdf` as its kinematics, so the base's pose is in the frame system.
- `base` (base API) drives those joints: `SetVelocity`, `MoveStraight` and `Spin` work as on any base, and it can
  strafe.
- `arm` is the Franka (seven joints of the same articulation), framed on `base-joints`, so it moves with the base
  in the frame system and the 3D scene. MuJoCo's arm frame stays at the spawn pose, so its script converts
  every target into the Husky's frame first; this script plans in the world frame.
- `gripper` is the Franka hand (its two finger joints); `odometry` reads the base link's pose and velocity.
- No `torso-imu` and no `sensor_check.py` (the module's `force_torque` sensor arrived in 0.0.7; this cell does not use it yet).

Because the base's joints are in the gripper's frame chain, the motion planner moves the base too when it reaches
for the block (in the verified runs, by about 540 mm and 36 degrees). So instead of MuJoCo's relative legs
(`move_straight`, `spin`), the script drives each leg to its end pose closed loop on the odometry with the base's
`SetVelocity`: the same route, forward 2000 mm, back 400 mm, 90 degrees left, forward 2000 mm.

## Run

Paste the config into a machine, start its simulation (see the [Quick start](../../README.md#quick-start)), then:

```sh
uv run python examples/mobile-pick/mobile_pick.py <address> <api key id> <api key>
```

It exits 0 if the block ends on table B.

## Verified runs

Passed twice in a row on one boot ([run 1](../../docs/runs/mobile-pick-1.log), [run 2](../../docs/runs/mobile-pick-2.log)).
The `wall time 23 s` line at the end of run 2's log is the measured wall time, appended by hand (run 1's was not recorded). Isaac and the 3D scene after run 2: the base at table B (the 3D scene draws the base as its planning box in
orange and the Franka from its visual models), table A on the right:

| Isaac | 3D scene |
|---|---|
| ![Isaac Sim view of mobile-pick](../../docs/img/mobile-pick-isaac.jpg) | ![Viam 3D scene of mobile-pick](../../docs/img/mobile-pick-3d-scene.jpg) |
