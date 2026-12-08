# viam-isaac-sim: merge plan and next PRs (2026-12-04)

## 1. Abe's review of #55–#58 (all approved)

| PR | Comment | Response |
|---|---|---|
| #55 | Rename to the root cause | Done: "fix: gripper contact forces work again after world.reset()" |
| #56 | Startup reorganization ideas (bundle init of resources sharing an articulation; drop `world.reset()` from constructors) | Agree; not for this PR. Clarify one point in a reply: on main the *attaching* arm's pose was ignored (the loader's held), not "last wins"; and the pose is revolute-only, so a prismatic rail can't take one. Candidate follow-up: section 3, item 7 |
| #57 | "check … against it": does it mean don't? | Reworded: configure the planner for y, or turn its grasps 90° about tool z |
| #58 | Use native Isaac (`raycast_all`) instead of a custom `find_prop` | Isaac 5 ships `isaacsim.robot.surface_gripper` (a SurfaceGripper prim with attachment-point joints, `max_grip_distance`, force limits, `GripperView`). Merge #58 as-is (Abe OK'd that); follow-up PR moves suction onto it (section 3, item 1) |

GitHub replies on #56 and #58 are drafted, not posted.

## 2. Merge and test

Brandon merges; Claude doesn't.

1. Merge order: #57 (docs), #55, #56, then #58. #58 conflicts with #55 in `tests/test_gripper.py` (both append tests; `src` merged clean on the combined test branch), so rebase #58 after #55 lands and re-run CI. #57 had a wording commit after Abe's approval; the approval still stands and CI passes.
2. Before each merge, the PR's CI must pass on its rebased head.
3. After all four are on main, regression-test main in the sandbox with `viam module reload`, one sim at a time:
   - every cell script: pick, vision-pick, gantry-sort, depalletize (fingers), aloha-handover, mobile-pick, mobile-nav (map and goal), rail-tending;
   - plus the suction depalletize variant and the PR probes (#55 contact forces after reset, #56 boot pose and reset).
   Pass criterion: the same results as on 0.0.7-rc4, recorded in `docs/runs/`. Baseline checked on 2026-12-04: rail-tending's self-collision failure is identical on rc4 and on the PR build, so it is not a regression. Before each test, confirm the reload took: a new "Starting module" log line after the reload.
4. Version bump (Brandon, or Claude on his say-so): the module deploys from a tag through `.github/workflows/deploy.yml`. Tag `0.0.7` (or `0.0.8-rc1` if more PRs follow soon). Then confirm the registry shows the version.
5. Examples repo: pin `ISAAC_SIM` to the new version and regenerate the configs.
   - depalletize and gantry-sort switch to suction, as MuJoCo has them.
   - aloha keeps its block-height check: sensorless `IsHoldingSomething` reports the latched command (true on an empty grab), so it can't verify a grasp.
   - rail-tending's README already documents the `initial_joint_positions_deg` it sets; check it boots at home on the pinned version.
   - Re-run each changed cell and update its status.
6. The machines go back to the registry module afterwards. `machines.py check` must report all 8 matching.
7. Cleanup list for Brandon: the reload module packages (`isaac-sim` `reload-*` versions in the Education org).

## 3. New PRs

Rules for every PR:
- one PR per item, a branch off main in its own worktree;
- attributes, readings and DoCommands mirror the MuJoCo module's model (its `docs/models/<model>.md`), so the MuJoCo cell scripts port unchanged;
- offline tests and `make lint`;
- before opening, a `viam module reload` test in the sandbox on a cell that uses it, with the logs in the PR body;
- an adversarial review by a second agent, then mark it ready.

| # | PR | Model or attributes (mirrored from MuJoCo) | Sandbox test | Unblocks | Size |
|---|---|---|---|---|---|
| 1 | Suction on Isaac's surface gripper (#58 follow-up; stacked on #58's branch until it merges) | Same `asset: "suction"` attributes, on a SurfaceGripper prim + `GripperView`; drop the custom search and weld. The module pins Isaac 5.0.0; the API was read in a 5.1 install, so spike it with one reload first. If the surface gripper won't load or behave on 5.0, fall back to Abe's literal ask: a PhysX `raycast_all` in the Isaac path only. The mock keeps its own search. | depalletize suction variant, 12 cartons | Abe's review | M |
| 2 | Sensors: `range_sensor`, `photo_eye`, `scale`, `force_torque` | `range_sensor`: `cone_deg`, `rings`, `rays_per_ring`, `range_min_m`, `range_max_m` → `distance` (PhysX `raycast_closest`). `photo_eye`: `range_m` → blocked + count. `scale`: `size_m` → weight, stable (contact forces on a fixed pad). `force_torque`: `filter_s`, noise, `seed` → `force`, `torque`, `tare`/`untare` (articulation joint forces at the flange). Range rays start at a `parent_prim` (wheeled-base frames stay at the spawn, like the lidar's) and skip the sensor's own body. The scale's contact view gets the same reset rebuild as #55. Acceptance for force_torque: a hanging gripper reads its weight along +Z. One model per PR if the diff gets large. | range: mobile-nav rover with bumpers (rover-avoid); force_torque: ur5e-pick `wrist-ft`; photo_eye/scale: a test cell dropping props on a pad | rover-avoid, ur5e-pick sensor checks, half of parcel-sort | M each |
| 3 | Prop spawner (after item 5; read Avery's belt branches first, since the `conveyor` attribute depends on their belt) | `spawner` sensor: `classes`, `pool_size`, `interval_s`, `seed`, `despawn` zones, `conveyor` (optional until belts exist). Pool props are authored at boot and hidden or parked, so no live stage edits. | a spawner feeding a table, despawn zone, readings | conveyor-pick, parcel-sort (with belts) | M |
| 4 | Wheeled bases | 4a: footprint from `GetGeometries` (nav-stack reads it). Frame pose following odometry is a design question to raise, not a port blocker: MuJoCo's frames don't follow the base either. 4b: Husky preset (after confirming the asset exists on the Isaac 5.0 asset server). 4c: ackermann `drive` (check for a car asset first) | mobile-nav: nav-stack reads the footprint; the 3D scene shows the rover moving; husky-lidar config | mobile-nav, husky-lidar, car-nav | S / S / M |
| 5 | Mount a known arm on another prim (follow how the 2F-85 joins the arm's articulation; an excluded fixed joint may wobble. Can fix rail-tending, so it goes before the spawner) | arm `mount_prim` (a link of another articulation or moving prim): spawn the asset, then join its root with a fixed joint, excluded from the articulation | rail-tending with `asset: "ur5e"` on a rail-only URDF; mobile-pick with UR5e on a base | rail-tending, mobile-pick (Husky) | L |
| 6 | ALOHA / TIAGo++ presets | MuJoCo's `robot` model (generic, limbs referenced by arms/grippers) | aloha-handover, tiago-pick | those two cells | L; **blocked on robot-file licenses** (Interbotix ViperX descriptions, PAL TIAGo++ URDF) and meshes; check first |
| 7 | (Abe's #56 note) initial pose for prismatic joints | linear drive target + joint state for prismatic `joint_names` | rail-tending boots with the rail at a position | rail-tending | S |
| — | Conveyor belts | `conveyor` motor (`length_m`, `width_m`, `max_speed_mps`) | — | conveyor-pick, parcel-sort | **Ask Avery first**: `feat/named-belts` / `feat/in-module-belt` are theirs (Nov 12, 9 behind main, conflicting) |

Start now: 2 (sensors, starting with `range_sensor` and `force_torque`), then 1 after its 5.0 spike. Then 5, 7, 4 and 3. 6 waits on the license check, and belts wait on Avery. Each new model goes in its own file (`models/<name>.py` plus a handle module) to keep parallel PRs from colliding in `sim_manager.py`, `meta.json` and the README.

**Tokens and resources:**
- Implementation goes to Sonnet agents, one worktree each, at most two at a time.
- Sandbox tests run one sim at a time (the org's start rate limit), from the main session.
- No local Isaac runs.

## Status (2026-12-04)

- Opened and tested in Isaac (sandbox, `viam module reload-local`), adversarial review fixed, CI green:
  - #59 range_sensor: https://github.com/viam-modules/viam-isaac-sim/pull/59
  - #60 force_torque: https://github.com/viam-modules/viam-isaac-sim/pull/60
  - #61 native surface-gripper suction, stacked on #58: https://github.com/viam-modules/viam-isaac-sim/pull/61
- Cloud `viam module reload` hung on 12-04. Use `git archive` → `make module.tar.gz` → `viam module reload-local --no-build`.
- Next, in order: photo_eye + scale (item 2), arm mounting (5), prismatic initial pose (7), bases (4), spawner (3). ALOHA waits on its license (BSD-3); TIAGo is ported in this repo (Apache-2.0, 2026-12-08); belts wait on Avery.

## Status (2026-12-04, later)

All tested in Isaac through `viam module reload-local`, adversarial review fixed, CI green:

| PR | What | Isaac result |
|---|---|---|
| #62 (on #56) | prismatic initial pose | rail boots at 1300 mm, returns after reset |
| #63 | shared world-reset hook (before/after, user vs internal) | used by #64/#65 tests |
| #64 | scale | 0.03 kg block reads 0.030; stable; tare; survives reconfigure |
| #65 (on #59) | photo_eye | world beam counts fast passes; beam on a moving prop tracks it |
| #66 | mount a known arm (mount_prim) | rail + UR5e: up to 7 transfers, 2/4 parts out; wheeled-base mount refused (broke the base) |
| #67 | wheeled bases: wheels per side, jackal, closed loop, ackermann, footprint | Jackal Spin(90)=89.1°, MoveStraight(300)=301 mm, ackermann clamp |

In progress: spawner (stacked on #63). Still blocked: ALOHA (robot files are BSD-3; Brandon OK'd Apache-2.0 only, 2026-12-08). TIAGo++ ported as examples/tiago-pick (needs the stage-kinematics fix), belts (Avery). Known module issue seen in every UR5e cell: wrist joints stall at 30 deg/s.
