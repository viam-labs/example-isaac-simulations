# tiago-pick, 2026-12-08

Sandbox machine: the mobile-pick machine (`a653b555…`) with `examples/tiago-pick/tiago-pick.json` pushed, and
viam-isaac-sim `fix/stage-rpy-gimbal` (6c8b537, main + the stage-kinematics fix) loaded with `reload-local`.
Assets: `isaac-example-tiago` 0.0.1 to 0.0.4.

| Step | Finding | Change | Log |
|---|---|---|---|
| Spike | Every limb loads, moves and resets; gripper, head camera, odometry and the planar base work. The frame system put the left arm's end 350 mm from Isaac's | — | `tiago-spike-rc5-2026-12-07.log` |
| Kinematics | The served URDF had `arm_left_4/5/6` at `0 -89.97 0` (URDF `0 -90 +-90`): float32 near gimbal lock | Module fix (`stage_geometry._rpy`); frame system then matched Isaac (-408, 200, 531) mm | `tiago-kin.log`, `tiago-kin-*.urdf` |
| Turn | The planner moved the base yaw 294 degrees to reach; the turn then wound the yaw joint into its limit | Limbs hang off the spawn-fixed `tiago-base`; script plans in that frame (MuJoCo's design) | — |
| Torso | Every plan failed on `arm_left_2` vs a box fitted to the torso shell mesh | Torso column and narrowed shell boxes from MuJoCo's planning shapes | — |
| Stalls | Arms stalled 1-5 degrees short (efforts 43 down to 3 N m); the same targets set directly were held exactly, so saturation vs contact is not isolated | Arm effort floor 100 N m | `tiago-pick-v4-run*.log` (no stalls) |
| Grasp | The finger efforts differed (right 100 N, left 10.4 N); the open fingertips knocked the block 60-130 mm on the approach, though the planner had the block as an obstacle and its finger geometry is served live (cause not isolated) | Both fingers 10.4 N; block obstacle padded 40 mm; straight descents; 120 mm approach | `tiago-pick-v4-run*.log`, `tiago-pick-v5-run*.log` |
| Shelf | Swinging over the shelf's front edge, the arm clipped it (2 of 3) | Table and shelf sides padded 40 mm except on straight descents | `tiago-pick-v5-run*.log` |
| Final | The block on the shelf, 5 runs in a row | — | `tiago-pick-v6-run1..5.log` |

Head camera views: `tiago-head-cam.jpeg` (spawn, tilted down), `tiago-table.jpeg` (at the table).
Not run: the cell end to end on a released module (0.0.7-rc5 lacks the stage-kinematics fix; the spike on rc5 put
the planner's arm 350 mm off). Not checked: the right arm's served kinematics against the URDF.

Open: why the arm comes closer to the block and the shelf than its plan (whether the planner keeps the fingers'
closed boot geometry, contact, or the limbs' moves running one after another); the 40 mm margins gave 5/5.
