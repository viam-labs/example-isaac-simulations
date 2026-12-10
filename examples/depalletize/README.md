# De-palletize

A UR5e on a 400 mm pedestal unloads twelve 0.3 kg cartons (160 x 60 x 100 mm), two layers of 3 x 2 on a pallet, onto a conveyor. It is
the Isaac counterpart of the MuJoCo [depalletize](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples/depalletize)
cell.

- [`depalletize.json`](depalletize.json): the cell.
- [`depalletize.py`](depalletize.py): the task script.

## How this cell differs from MuJoCo's

This cell does not use the module's `suction` gripper (added in 0.0.7) yet, so the UR5e carries its Robotiq 2F-85 instead of an ePick:

- The 2F-85 opens to 85 mm, so the cartons are 160 x 60 x 100 mm, 0.3 kg (MuJoCo: 190 x 150 x 150 mm, 1 kg) and the
  hand grips each one across its 60 mm side, 35 mm below its top. Larger, heavier cartons (190 x 70 x 150 mm at
  1 kg, then 0.5 kg) slipped or turned in the grip and tipped over on the belt.
- The cartons stand 70 mm apart along the grasp (MuJoCo's are packed 8 mm apart, since a cup only touches the
  top), so the fingers fit between them. The stack is not tight.
- The script turns the hand so it opens along world y (`THETA_DEG = 0`, measured).

The pedestal, pallet and conveyor are obstacles (grey in the 3D scene) and fixed props (Isaac). The conveyor does not
move, as in MuJoCo: the script moves each carton off its far end with `set_prop_pose`.

## Run

Paste the config into a machine, start its simulation (see the [Quick start](../../README.md#quick-start)), then:

```sh
uv run python examples/depalletize/depalletize.py <address> <api key id> <api key>
```

It restacks the cartons (`park_props`), then for each one, top layer first, moves over it, grips, lifts, carries
it over the conveyor, lowers and lets go, and checks it landed on the belt. Every `motion.move` passes the cartons
still on the pallet as obstacles and, while one is held, carries it as the `held_carton` transform on the gripper.
It exits 0 if every carton landed, 1 if not.

## What you should see

In the 3D SCENE tab: the arm on its pedestal, the pallet and the conveyor as grey obstacles, and the cartons in
brown, leaving the pallet one by one, landing on the conveyor and lining up past its far end.

## Verified runs

12 of 12 cartons upright on the conveyor in two runs back to back on one boot
([run 1](../../docs/runs/depalletize-1.log), [run 2](../../docs/runs/depalletize-2.log)). The `wall time 275 s` line at the end of run 2's log is the measured wall time, appended by hand (run 1's was not recorded). Isaac after
run 2, with the cartons lined up past the conveyor's end, and the Viam 3D scene at the same time (the arm as its
planning capsules, the gripper's jaw box in blue, the pedestal, pallet and conveyor as grey obstacles):

| Isaac | 3D scene |
|---|---|
| ![Isaac Sim view of depalletize](../../docs/img/depalletize-isaac.jpg) | ![Viam 3D scene of depalletize](../../docs/img/depalletize-3d-scene.jpg) |

Over the conveyor the hand turns half a turn (`CONVEYOR_THETA_DEG = 180`): with the hand's twist held at 0 the
shoulder's 180 degree swing made the planner unwind the wrist by up to 310 degrees, and the wrist stalled.
