# rail-ur5e

`rail_ur5e.urdf` is a UR5e on a 2.6 m floor rail, for import into Isaac Sim (viam-labs:isaac-sim, `urdf_fix_base: true`).

- All visual and collision geometry is URDF primitives (box, cylinder). No meshes and no third-party assets.
- The arm approximates a UR5e silhouette. Kinematics come from the published UR5e DH parameters (d1=0.1625, a2=-0.425, a3=-0.3922, d4=0.1333, d5=0.0997, d6=0.0996) using the ur_description joint-origin convention; masses are the ur_description link masses.
- The ur_description `base_link` -> `base_link_inertia` pi rotation is omitted: `ur_base_link` is aligned with the carriage (x along the rail), so at zero joints the arm points toward -x.
- Joints: `rail_joint` (prismatic, +x, travel 0-2600 mm), `shoulder_pan_joint`, `shoulder_lift_joint`, `elbow_joint`, `wrist_1_joint`, `wrist_2_joint`, `wrist_3_joint`; fixed frame `tool0` at the flange.
- Arm mount height is 400 mm above the floor (`base_link` origin is the rail start on the floor).
- Check: `uv run python scripts/check_rail_urdf.py` prints the zero-pose forward kinematics.
