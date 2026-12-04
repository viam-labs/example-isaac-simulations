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

1. Merge order: #57 (docs), #55, #56, then #58. #58 conflicts with #55 in `models/gripper.py` (`is_holding_something`), so rebase #58 on main after #55 lands, keep `held_prop` outside the try, and re-run CI.
2. Before each merge, the PR's CI must pass on its rebased head.
3. After all four are on main, regression-test main in the sandbox with `viam module reload`, one sim at a time:
   - every cell script: pick, vision-pick, gantry-sort, depalletize (fingers), aloha-handover, mobile-pick, mobile-nav (map and goal), rail-tending;
   - plus the suction depalletize variant and the PR probes (#55 contact forces after reset, #56 boot pose and reset).
   Pass criterion: the same results as on 0.0.7-rc4, recorded in `docs/runs/`.
4. Version bump (Brandon, or Claude on his say-so): the module deploys from a tag through `.github/workflows/deploy.yml`. Tag `0.0.7` (or `0.0.8-rc1` if more PRs follow soon). Then confirm the registry shows the version.
5. Examples repo: pin `ISAAC_SIM` to the new version and regenerate the configs.
   - depalletize and gantry-sort switch to suction, as MuJoCo has them.
   - aloha drops its block-height check for `IsHoldingSomething`.
   - Re-run each changed cell and update its status.
6. The machines go back to the registry module afterwards. `machines.py check` must report all 8 matching.

## 3. New PRs

Rules for every PR:
- one PR per item, a branch off main in its own worktree;
- attributes, readings and DoCommands mirror the MuJoCo module's model (its `docs/models/<model>.md`), so the MuJoCo cell scripts port unchanged;
- offline tests and `make lint`;
- before opening, a `viam module reload` test in the sandbox on a cell that uses it, with the logs in the PR body;
- an adversarial review by a second agent, then mark it ready.

| # | PR | Model or attributes (mirrored from MuJoCo) | Sandbox test | Unblocks | Size |
|---|---|---|---|---|---|
| 1 | Suction on Isaac's surface gripper (#58 follow-up) | Same `asset: "suction"` attributes, on a SurfaceGripper prim + `GripperView`; drop the custom search and weld | depalletize suction variant, 12 cartons | Abe's review | M |
| 2 | Sensors: `range_sensor`, `photo_eye`, `scale`, `force_torque` | `range_sensor`: `cone_deg`, `rings`, `rays_per_ring`, `range_min_m`, `range_max_m` → `distance` (PhysX `raycast_closest`). `photo_eye`: `range_m` → blocked + count. `scale`: `size_m` → weight, stable (contact forces on a fixed pad). `force_torque`: `filter_s`, noise, `seed` → `force`, `torque`, `tare`/`untare` (articulation joint forces at the flange). One model per PR if the diff gets large. | range: mobile-nav rover with bumpers (rover-avoid); force_torque: ur5e-pick `wrist-ft`; photo_eye/scale: a test cell dropping props on a pad | rover-avoid, ur5e-pick sensor checks, half of parcel-sort | M each |
| 3 | Prop spawner | `spawner` sensor: `classes`, `pool_size`, `interval_s`, `seed`, `despawn` zones, `conveyor` (optional until belts exist). Pool props are authored at boot and hidden or parked, so no live stage edits. | a spawner feeding a table, despawn zone, readings | conveyor-pick, parcel-sort (with belts) | M |
| 4 | Wheeled bases | 4a: a wheeled base's pose in the frame system (its frame follows odometry) and footprint from `GetGeometries`. 4b: Husky preset (after confirming the asset exists on the Isaac 5.0 asset server). 4c: ackermann `drive` | mobile-nav: nav-stack reads the footprint; the 3D scene shows the rover moving; husky-lidar config | mobile-nav, husky-lidar, car-nav | S / S / M |
| 5 | Mount a known arm on another prim | arm `mount_prim` (a link of another articulation or moving prim): spawn the asset, then join its root with a fixed joint, excluded from the articulation | rail-tending with `asset: "ur5e"` on a rail-only URDF; mobile-pick with UR5e on a base | rail-tending, mobile-pick (Husky) | L |
| 6 | ALOHA / TIAGo++ presets | MuJoCo's `robot` model (generic, limbs referenced by arms/grippers) | aloha-handover, tiago-pick | those two cells | L; **blocked on robot-file licenses** (Interbotix ViperX descriptions, PAL TIAGo++ URDF) and meshes; check first |
| 7 | (Abe's #56 note) initial pose for prismatic joints | linear drive target + joint state for prismatic `joint_names` | rail-tending boots with the rail at a position | rail-tending | S |
| — | Conveyor belts | `conveyor` motor (`length_m`, `width_m`, `max_speed_mps`) | — | conveyor-pick, parcel-sort | **Ask Avery first**: `feat/named-belts` / `feat/in-module-belt` are theirs (Nov 12, 9 behind main, conflicting) |

Start now: 1 (surface gripper) and 2 (sensors, starting with `range_sensor` and `force_torque`). Then 3, 4, 7 and 5. 6 waits on the license check, and belts wait on Avery.

**Tokens and resources:**
- Implementation goes to Sonnet agents, one worktree each, at most two at a time.
- Sandbox tests run one sim at a time (the org's start rate limit), from the main session.
- No local Isaac runs.
