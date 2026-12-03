# example-isaac-simulations — plan

> The sections before "Phase 2 status" are the original plan and historical: they describe what was intended
> when the work started, and parts of it (machine names, scope, the module version) have since changed. The
> status tables and the READMEs hold the current state.

Isaac Sim counterparts of the MuJoCo cells in
[viam-labs/viam-mujoco-sim/examples](https://github.com/viam-labs/viam-mujoco-sim/tree/main/examples),
run in the Viam simulation sandbox (cloud Isaac environments started from a machine's saved config),
built on the upstream module `viam-labs:isaac-sim` (source: viam-modules/viam-isaac-sim).
Not the education/course modules (rl-sorter, viam-103 mailbox).

Repo: `viam-labs/example-isaac-simulations`, private for now. Machines: Education org.

## Scope

Phase 1 (this round): the first three MuJoCo cells, in table order.

| # | Cell | MuJoCo configs | Isaac configs |
|---|---|---|---|
| 1 | pick | lite6-pick, ur5e-pick | `lite6-pick.json`, `ur5e-pick.json` (scene-pick is MJCF-specific, skipped) |
| 2 | vision-pick | vision-pick, vision-pick-suction | `vision-pick.json` (+ suction variant once suction exists) |
| 3 | gantry-sort | gantry-sort | `gantry-sort.json` |

Later: conveyor-pick, parcel-sort, depalletize, rail-tending, mobile-nav, mobile-pick, aloha, tiago.

## Feature mapping (from gap analysis)

| Need | Isaac today | Plan |
|---|---|---|
| world + cube props, colour, mass, friction, yaw | yes (`world.props`) | use as-is |
| get/set_prop_pose, reset | yes (world DoCommand) | use as-is |
| Lite6 + lite6 gripper | yes | use as-is |
| UR5e + Robotiq 2F-85 | yes (TCP ~134 mm vs MuJoCo 155.8) | measure TCP in sim, set frame z |
| Props in the 3D scene | yes: world publishes to `rdk:builtin:builtin` world_state_store | add the store to every config |
| Tables / bins: physics | `fixed: true` cube props (bin = 5 thin cubes) | per-config |
| Tables / bins: planner + 3D scene | none in module | `rdk:builtin:obstacle` components mirroring the props (needs viam-server >= 1.12) |
| Depth wrist camera + point cloud | yes (`depth`, `parent_prim`) | use as-is; verify vision modules accept it |
| force_torque sensor (ur5e-pick) | no | omit; note in README |
| Suction gripper (ePick) | no | **upstream PR** (vision-pick-suction, gantry-sort) |
| XYZ gantry | no | **upstream PR**: `gantry` model (prismatic articulation built from `lengths_mm`), gripper `mount` on a gantry |
| Textures / skybox / directional light | partial | cosmetic, skip |

Rule: anything a second user of the module would want (gantry, suction) goes upstream as a PR to
viam-modules/viam-isaac-sim. The example repo holds configs, scripts, docs and tests only; no
companion module unless upstream review blocks us (then a public-unlisted Education-namespace module,
`viam-education:isaac-sim-examples`, holding only the missing models).

## Module version

Registry latest is `0.0.7-rc1` (2026-10-30). main is ~21 commits ahead (Lite6 dynamics, URDF import,
shared articulations, kinematics from stage, idle cameras). Releases publish on a git tag push
(deploy.yml). Plan: test against the newest registry version first; if a needed fix is only on main,
ask the maintainers for (or, with Brandon's ok, push) a prerelease tag `v0.0.8-rc1`. Configs pin a
version, never `latest`.

## Repo layout

```
example-isaac-simulations/
  README.md                  quick start: create machine, paste config, start sim, open 3D scene, run script
  docs/
    sandbox.md               start/stop, the 1-hour idle timeout, cost, logs
    differences-from-mujoco.md
    upstream-issues.md       drafts for viam-isaac-sim (not filed)
    runs/                    sandbox run logs; img/ Isaac + 3D scene captures
  examples/
    pick/        README.md  lite6-pick.json  ur5e-pick.json  pick.py
    vision-pick/ README.md  vision-pick.json vision_pick.py
    gantry-sort/ README.md  gantry-sort.json gantry_sort.py
  common/                    shared python: connect(), world helpers, obstacle lists, bin checks
  scripts/
    build_configs.py         generates every examples/*/*.json
  assets/gantry/gantry.urdf  the gantry-sort gantry + hand
  tests/                     offline: config schema / obstacle-prop agreement / json lint
  pyproject.toml (uv)
```

Scripts take `<machine address> <api key id> <api key>`, like the MuJoCo examples. pick gets a small
script (MuJoCo's has none) since Isaac's block starts out of reach the same way.

## Machine / config organisation

- One machine per cell in Education, new location `isaac-examples`:
  `isaac-example-pick`, `isaac-example-vision-pick`, `isaac-example-gantry-sort`. Configs are pasted whole (Raw JSON) —
  that is the README's instruction to users too.
- Names match MuJoCo exactly (`sim-world`, `pick-arm`, `pick-gripper`, `scene-cam`, `wrist-cam`,
  `world-state`, `table`, `*-bin`) so the MuJoCo scripts port with minimal change.
- Module entry: `{"type":"registry","module_id":"viam-labs:isaac-sim","version":"<pinned>"}`.

## Test plan

Per cell, in the sandbox:
1. Boot: `start_simulation`; part online; no error logs from the module; `world status` ok.
2. Config: every resource healthy (`read_machine_api` / resource status).
3. 3D scene (Chrome): arm, gripper, props, table, bins all visible at the right places; screenshot
   to `docs/img/<cell>.png`. Props move in the scene when the sim moves them.
4. Control: MoveToJointPositions round-trip; gripper open/grab; camera GetImages from each camera.
5. Task: run the cell script end-to-end; pass criterion = same as MuJoCo's (blocks in correct bins;
   for pick, block in bin).
6. Idle limit: scripts keep moving, and the README tells users the 1-hour idle stop.

Offline (CI-able, no GPU): JSON parse, every prop-backed obstacle agrees with its prop, names match
MuJoCo, version pinned.

Resource guardrails: all Isaac runs in the sandbox, not on this laptop (12 GB GPU, 30 GB RAM); free -g
checked before anything heavy locally; one sim at a time per cell; stop sims when done.

## Milestones (advisor review at each)

M0 plan reviewed → M1 sandbox boots stock `viam-labs:isaac-sim` with lite6-pick, visible in 3D scene
→ M2 pick done (both arms) → M3 vision-pick done → M4 gantry + suction PR upstream → M5 gantry-sort done
→ M6 docs + private repo pushed.

---

## Status and findings (2026-12-02, after the first build)

| Cell | Machine (Education / viam-education) | Result |
|---|---|---|
| pick / lite6-pick | isaac-example-pick | pick.py: block in bin. 3D scene matches the Isaac render |
| pick / ur5e-pick | isaac-example-pick | pick.py --cell ur5e: block in bin. 3D scene matches |
| vision-pick (shapes) | isaac-example-vision-pick | 8/8 in the right bin with 5 mm bin walls, 241 s, 9 picks; colour right 31/31 detections |
| vision-pick (pointcloud) | isaac-example-vision-pick | 8/8 in the clear bin with 5 mm bin walls, 236 s, 9 picks |
| vision-pick reruns | isaac-example-vision-pick | 7/8 twice on the shipped config (7.5 mm bin walls); see examples/vision-pick/README.md (Verified runs) |
| gantry-sort | isaac-example-gantry-sort | 8/8 via motion service (29.6 s) and --direct (24.3 s). URDF gantry as an arm + two-finger hand; ePick pending upstream |

Changes from the plan, all measured:
- Version: registry latest is 0.0.7-rc4 (not rc1). Pinned.
- World prop changes do NOT hot-reload: the module logs "world config changes require restarting the module"; and swapping an arm asset under the same name keeps the old prim. Stop + start the sim.
- UR5e from zero joints: the planner's first IK swings through the table and the wrist winds up (5630°). Home pose [-90,-90,90,-90,-90,0] fixes it.
- UR5e at 60 deg/s with a 2F-85 stalls on folded descents (28 N·m wrist lags, hand tilts onto the table; reproduced with plain MoveToJointPositions, absent at 30 deg/s on the same joints). Vision cell runs at 30/60.
- Isaac 2F-85 opens along gripper y (MuJoCo: x): opening_axis "y" (jaw 9.9° vs 22.5° on a 40x80 block).
- Wrist cam at 100 mm sees the 2F-85 body; obstacles-pointcloud merged it with a block. 150 mm.
- Coloured props under a coincident rdk:builtin:obstacle are hidden by the obstacle's grey; colour vs planner-visible is Brandon's call.
- Gantry: URDF reaches the sandbox as an Education archive package; placeholder must be ${packages.archive.NAME} (bare ${packages.NAME} means ml_model). tool0 must point down; visual-only links plan as their visual hull (mast vs beam self-collision) so the mast carries a small collision box.
- Module gaps (suction gripper, gantry API model, force_torque) — upstream PR only, per Brandon; not opened yet.

---

## Phase 2 (2026-12-03): the other eight cells

Brandon: "do the rest"; configs stay tracked in `examples/` (`scripts/machines.py check` diffs each machine's
saved config against its file, `examples/machines.json` maps cell → machine). Robot files ship through
`asset()` / `asset_path()` in `scripts/build_configs.py` (archive packages today, one place to switch to the
coming public file-registry type). Module stays `viam-labs:isaac-sim` 0.0.7-rc4; gaps are worked around in
config/URDF or listed as blocked (PR-only rule).

| Cell | rc4 can do | Plan | Stand-ins |
|---|---|---|---|
| depalletize | UR5e + 2F-85, cube props, park/set/get_prop_pose | port | 2F-85 for the ePick; cartons narrowed to fit the 85 mm jaw (grasp across the short side); static conveyor obstacle as in MuJoCo |
| aloha-handover | two independent arms, joint grippers | port | two Lite6 + lite6_gripper facing across the table for the one-file ALOHA (no vx300s asset) |
| mobile-nav | jetbot base, rplidar_s2e, movement_sensor (`velocity_frame: base`), nav-stack verified upstream with these | port rover-lidar + rover-nav (+ rover-avoid with depth cam, no bumpers) | Jetbot for viam_rover; walls/boxes as fixed props (lidar sees them) + obstacles; no range_sensor bumpers; husky-lidar / car-nav (ackermann) not ported |
| mobile-pick | RidgebackFranka (Nucleus), planar_joints holonomic base, ridgeback_planar.urdf kinematics, joint_names Franka hand | port | Ridgeback+Franka for Husky+UR5e; frames follow the base via the planar kinematics (better than MuJoCo's static frame) |
| rail-tending | shared-articulation arms (joint_names), URDF import | try: one URDF = prismatic rail + UR5e (ur_description meshes, BSD-3) as asset `rail-ur5e`; `rail` arm (1 joint) + `arm` (6 joints) on one prim; 2F-85 on wrist_3_link | rail is an arm API, not gantry |
| conveyor-pick | no belt, spawner, suction | blocked | upstream drafts: conveyor (surface velocity), spawner, suction |
| parcel-sort | no belt, spawner, photo-eye, scale | blocked | upstream drafts |
| tiago-pick | no TIAGo asset | blocked/deferred | needs PAL URDF + meshes as an asset; mobile-pick covers mobile manipulation |

Order: depalletize → aloha-handover → mobile-pick → mobile-nav → rail-tending. One machine per cell
(`isaac-example-<cell>`, Education / viam-education), one sim at a time (≤2 concurrent), stop each when done.
Test plan per cell = phase 1's (boot, health, 3D scene vs Isaac capture, control, task script with log in
docs/runs/, image pair in the cell README). Fable advisor review after the plan and before the final push.

### Phase 2 status (2026-12-03)

| Cell | Machine (Education / viam-education) | Result |
|---|---|---|
| depalletize | isaac-example-depalletize | 12/12 twice (run 2 wall time 275 s, appended to its log by hand). 2F-85 + 160x60x100 0.3 kg cartons; hand turned 180 deg over the conveyor (else a 310 deg wrist unwind stalls) |
| aloha-handover | isaac-example-aloha-handover | passed (1 logged run; 2 more not logged). Two Lite6 700 mm apart; left gripper waits further back (wide Lite6 planning boxes) |
| mobile-pick | isaac-example-mobile-pick | passed twice (run 2 wall time 23 s, appended to its log by hand). RidgebackFranka; the planner moves the base joints during the pick, so legs are closed loop on odometry |
| mobile-nav | isaac-example-mobile-nav | partly: sensors verified, nav-stack maps and navigates; SLAM heading +5-9 deg per quarter turn, ends 300-500 mm off |
| rail-tending | isaac-example-rail-tending | built, not passing: box planning geometry self-collides (shoulder vs upper arm); plans time out near the parts table (with mesh planning geometry; cause open; 1 of 4 probe moves planned, from probe runs, not logged) |
| conveyor-pick, parcel-sort, tiago-pick | none | not ported: module gaps (upstream-issues.md) |

Measured along the way: a second sandbox start returned "rate limit exceeded"
until the first stopped; the mobile-nav config gives nav-stack an explicit lidar mount (Isaac's lidar is x-forward, measured); the sim held real time through turns (sim/wall 1.000-1.004), so SLAM's turn error is not a slow sim.
