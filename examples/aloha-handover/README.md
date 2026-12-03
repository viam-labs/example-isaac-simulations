# Hand-over

Two arms pass a block across a table: the left arm picks it up and sets it down in the middle, the right arm picks it
up from there and sets it down on its own side. It is the Isaac counterpart of the MuJoCo
[aloha-handover](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples/aloha-handover) cell.

- [`aloha-handover.json`](aloha-handover.json): the cell.
- [`aloha_handover.py`](aloha_handover.py): the task script.

## How this cell differs from MuJoCo's

`viam-labs:isaac-sim` has no ALOHA, so two UFactory Lite6 arms with their grippers stand in for its two
ViperX 300 S limbs:

- They are separate arm components (`left-arm`, `right-arm`), not limbs of one `robot` component. The right arm
  is turned 180 degrees about z to face the left one.
- They stand 700 mm apart (MuJoCo: 938), since a Lite6 reaches about 440 mm. The block starts 100 mm left of the
  middle and ends 100 mm right of it (MuJoCo: 200).
- While the right arm works, the left gripper waits further back than MuJoCo's, at (-200, 150, 250) mm: the Lite6
  grippers' planning boxes are wide, and 100 mm apart the planner reports them colliding.
- The Lite6 gripper's `IsHoldingSomething` errors in 0.0.7-rc4, so the script checks each grasp by the block's
  height after the lift.

## Run

Paste the config into a machine, start its simulation (see the [Quick start](../../README.md#quick-start)), then:

```sh
uv run python examples/aloha-handover/aloha_handover.py <address> <api key id> <api key>
```

Each arm plans with the builtin motion service, gripper pointing straight down, in the world frame. The script exits
0 if the block ends within 10 mm of (100, 50) mm, on the table.

## What you should see

In the 3D SCENE tab: both arms, the table as a grey obstacle and the red block moving left to middle to right.

## Verified runs

The [log](../../docs/runs/aloha-handover.log) holds one run, which passed: the left arm set the block down at
(2, 50) mm, 2 mm from the middle, and the right arm set it down at (101, 50) mm, 1 mm from the target. Two more runs
also passed (a second on the same boot, a third on a fresh boot) but were not logged. Isaac and the 3D scene after
the third run (arms as planning capsules, grippers as jaw boxes, the table as a grey obstacle, the red block):

| Isaac | 3D scene |
|---|---|
| ![](../../docs/img/aloha-handover-isaac.jpg) | ![](../../docs/img/aloha-handover-3d-scene.jpg) |
