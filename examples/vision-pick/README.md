# Vision pick

[`vision-pick.json`](vision-pick.json) is a UR5e with a Robotiq 2F-85 and a wrist camera over a grey table of
eight 40 mm tall blocks, red and blue, 50 mm squares and 40 x 80 mm rectangles at assorted turns, 130 mm apart.
A red, a blue and a "clear" bin stand at the table's ends, out of the camera's view. The table top sits 5 mm over
the floor plane, because a table flush with it z-fights in the renderer.

The config adds four registry modules and two perception pipelines on `wrist-cam`, each with a grasp tracker:

- `shapes`, [`devrel:shape-finder:detector`](https://app.viam.com/module/devrel/shape-finder) (0.2.1): coloured
  squares and rectangles in the image, labelled `<shape>-<colour>`. `shape-segments`,
  [`viam:vision:detections-to-segments`](https://app.viam.com/module/viam/detections-to-segments) (1.4.0) over it,
  gives each detection's points from the camera's point cloud.
- `objects`, [`viam:obstacles-pointcloud:obstacles-pointcloud`](https://app.viam.com/module/viam/obstacles-pointcloud)
  (0.2.1): the point cloud's clusters above the table, unlabelled. `max_dist_from_plane_mm` is 10; at the default
  100 mm the 40 mm blocks would count as table.
- `shape-grasps` over `shape-segments`, and `object-grasps` over `objects`:
  [`viam-labs:grasp-pose:top-down`](https://github.com/viam-labs/grasp-pose) (0.1.0) pose trackers. Their
  `grasps` DoCommand returns each object as a fitted box (centre, yaw, size, label) and its ranked grasp poses, in
  the world frame. They need vision services that serve GetDetections3D.

## Run

```sh
uv run python examples/vision-pick/vision_pick.py <address> <api key id> <api key> [--vision shapes|pointcloud]
```

- `--vision shapes` (default) uses `shape-grasps`. Each object is labelled `<shape>-<colour>`, and a block goes in
  the bin of its colour. Only the colour is used: shape-finder sizes its boxes upright, so a turned rectangle can
  read as a square.
- `--vision pointcloud` uses `object-grasps`. Objects carry no label, so every block goes in the clear bin.

Each round, the arm moves to fixed survey joints that put the camera 450 mm straight above the blocks with the arm
out of view, and the script asks the tracker for grasps. It tries the best grasp of the nearest object that has
grasps, then that object's next grasp, then the next object. While it picks one block, the other objects' boxes
go to the motion planner as obstacles. After each survey it scores the objects against the blocks' true poses
(the world's `get_prop_pose`): position and yaw error, missed and spurious objects, and colour in shapes mode. At
the end it reports where every block landed.

## What you should see

In the 3D SCENE tab: the arm and gripper, the eight blocks, and the table and three bins as grey obstacles. The
arm lifts to the survey pose, then reaches down to the block nearest the camera, grasps it, carries it to its bin
and returns to survey again, until the table is empty. In `scene-cam` the blocks leave the table one at a time.
`wrist-cam` shows the table from above at each survey. The script prints a score line per survey and the final
tally of blocks in the right bin.

This cell runs the arm at 30 deg/s rather than MuJoCo's 60, and places `wrist-cam` and the grasp trackers
differently; see [differences from MuJoCo](../../docs/differences-from-mujoco.md).

## Verified runs

Status by mode: `--vision shapes` put 8 of 8 blocks in the right bin on 0.0.7-rc6 ([summary](../../docs/runs/rc6-2026-12-09.md),
log `vision-pick-shapes-rc6.log` there) and on rc5 ([summary](../../docs/runs/rc5-2026-12-07.md)). `--vision pointcloud`
is less reliable: 6 of 8 and then 8 of 8 on rc5, and 7 of 8 on the shipped config in the runs below. The first four
runs below came before rc5.

The 8/8 runs (the first two) used 5 mm bin walls. The shipped config scales the walls with the bin (7.5 mm), as
MuJoCo's mesh does, and got 7/8 on both of its runs: 7/8 twice on the shipped config.

| Run | Config | Result | Log |
|---|---|---|---|
| `--vision shapes` | 5 mm walls | 8/8 in the right bin, 241 s | [shapes-1](../../docs/runs/vision-pick-shapes-1.log) |
| `--vision pointcloud` | 5 mm walls | 8/8 in the clear bin, 236 s | [pointcloud-1](../../docs/runs/vision-pick-pointcloud-1.log) |
| `--vision shapes` | shipped | 7/8: the last survey missed `red_2` (untouched on the table) and the run ended | [shapes-2](../../docs/runs/vision-pick-shapes-2.log) |
| `--vision pointcloud` | shipped | 7/8: one descent stalled (the UR5e wrist, see [docs/upstream-issues.md](../../docs/upstream-issues.md) #2) and `blue_3` was dropped beside the clear bin | [pointcloud-2](../../docs/runs/vision-pick-pointcloud-2.log) |

`vision_pick.py` passes (exit 0) only when all 8 blocks end in the right bin, and exits non-zero with a message
otherwise. Both pre-rc5 runs on the shipped config would have failed that check. The two
failures differ (a survey that missed a block, a stalled UR5e wrist descent), so a run can end at 7/8 for either. Isaac and the 3D scene at the end of pointcloud-2 (blocks colour-coded in both):

| Isaac | 3D scene |
|---|---|
| ![Isaac Sim view of vision-pick](../../docs/img/vision-pick-isaac.jpg) | ![Viam 3D scene of vision-pick](../../docs/img/vision-pick-3d-scene.png) |

Before running: paste `vision-pick.json` and start the simulation as in the [Quick start](../../README.md#quick-start).
