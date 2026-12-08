# tiago

`tiago.urdf` is PAL Robotics' TIAGo++ (two 7-joint arms, a torso lift and a pan-tilt head) on its
base, for import into Isaac Sim (viam-labs:isaac-sim, `urdf_fix_base: true`). It is converted from
[mujoco_menagerie's `pal_tiago_dual`](https://github.com/google-deepmind/mujoco_menagerie/tree/main/pal_tiago_dual)
at `370c439`, as viam-mujoco-sim splits it into `tiago_base.xml` and `tiago_upper.xml`.
Apache-2.0, PAL Robotics; see [LICENSE](LICENSE).

Regenerate it rather than editing it:

```sh
uv run python assets/tiago/make_urdf.py <viam-mujoco-sim>/assets/pal_tiago_dual
```

Changes from the source:

- **Axes:** +X forward, +Y left, +Z up (the base's own axes). viam-mujoco-sim turned the upper body
  +90 degrees about z so +Y was forward; that turn is undone, so `torso_fixed`'s axes are
  `base_link`'s.
- **Planar drive:** the root `odom` is fixed to the world. `base_x_joint`, `base_y_joint` (prismatic,
  +-50 m) and `base_yaw_joint` (revolute, +-360 degrees) carry `base_link`, so the module's `planar_joints` base
  drives it like the RidgebackFranka. The four wheels are visual and fixed. Nothing of the base
  touches the floor. It collides with obstacles as a 600 x 500 x 180 mm box centred 200 mm up.
- **Meshes:** one STL per MJCF mesh under `meshes/`, with the MJCF scale applied. The mirrored arm,
  finger and wheel meshes have their winding flipped back, so the URDF has no negative scales.
- **Collision:** as in the source, the arms (class `arm`) collide with their meshes (the importer
  makes convex hulls), each finger with a box at its pad. The torso collides as viam-mujoco-sim's
  planning boxes do: a column on `torso_fixed`, and a shell on `torso_lift_link` narrowed side to side
  to clear the arms' shoulders (a box fitted to the shell mesh takes them in, and every plan fails).
  The head and base meshes are visual only.
- **Joints:** limits, damping and efforts (the actuators' force ranges) from the source, except that
  every arm joint gets at least 100 N m (at the source's 43 down to 3 N m the cell's moves stalled 1-5
  degrees short on the shoulder and wrist; the same targets set directly were held exactly, so the cause,
  saturation or contact, is not isolated), and both finger joints of a
  gripper get the source's one gripper actuator force (10.4 N).  The
  fingers' equality coupling is not carried over; the gripper drives both finger joints.

`make_urdf.py` is checked against MuJoCo by comparing every body's pose in `base_link` at the
`home` keyframe and at 20 random joint configurations (worst error 1.3e-8 m).
