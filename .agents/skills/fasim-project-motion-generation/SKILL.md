---
name: fasim-project-motion-generation
description: >-
  Author, debug, and closed-loop verify self-contained fa-project-usd
  motion-generation tasks across multiple robots (FiveAges W2, Galbot S1, etc.).
  Covers project-local env/task_configs layout without lerobot_ros2/examples
  coupling, mobile-base WBC (world vs base_link, BODY_RELATIVE posture stability,
  run_on: not_first base re-centering) and fixed-base full_body WBC (HEAD_GAZE
  reset on MoveJ, BODY_CUSTOM_LOCK waist/reverse-chassis reach), HOLD
  transitions before Nav2, marker-based dual_arm.carry / rigid-body aligned
  dual_arm.place / parallel_place, 2-end natural resting pitches, RG75 20-box
  object-USD grasp-marker authoring, P0/P1/P2 motion-preflight & motion-verify
  (isolated ROS_DOMAIN_ID), directional flow-rack PhysxSurfaceVelocityAPI, MoveJ
  head/limit/URDF symmetry triage, and Nav2 via_offsets safe turnarounds.
---

# FaSim Project Motion Generation (`fa-project-usd`)

End-to-end authoring and debugging playbook for `environment/fa-project-usd/<Client>/<Project>` scenes driven by `motion-generation` (`robot_action_composer`) with in-process `ros2_control` + `Nav2`.

Companion skills (do not duplicate):
- `fasim-ros2-control-launch` — `ROS2ControlLaunch`, `StateMoveJ` `head_coupling`, `/clock`, dynamic TF, passive EE / suction boundaries, `NavigationLaunch`.
- `USDA-OCS2-PhysX-Mujoco` — articulation, Robot Assembler, Physics variants.

---

## 1. Self-Contained Project Layout & Multi-Robot Rules

- **No external `lerobot_ros2/examples` coupling:** every `fa-project-usd` project is self-contained. Never point `extends:` or `motion-generation` discovery at `lerobot_ros2/examples/IsaacSim/robots`; purge legacy `v1` scenes and standalone `robots/` duplicates.
- **Canonical directory layout:**
  - `env/<Brand>/default.usda` + `env/<Brand>/robot.yaml` (one `robot.yaml` per robot variant in the project, e.g. `env/Anigon/robot.yaml`, `env/Galbot/robot.yaml`).
  - `task_configs/<robot_key>/*.yaml` (grouped cleanly by `robot_key`, never mixed into root alongside other robots).
  - `task_configs/.meta/objects/*.yaml` for shared USD rigid-body & grasp-marker registries (`boxes.yaml`, `shelves.yaml`).
- **Passive EE / suction:** do not wire `hook` or `suction` into `ros2_control` as fake joints (`joint_state_broadcaster` fails); keep suction control outside `ros2_control` (`suction_controller` naming) and detect actual actuated joints from USD.
- **Project `README.md`:** document project scenes, robot options, and task keys concisely with images; strip boilerplate framework explanations.

---

## 2. Mobile-Base WBC (`ocs2_wbc_controller`) Frames & Mode Rules

On mobile-base WBC (`hasMobileBase() == true`, e.g. Galbot S1):
- `WbcCtrlComponent` runs internally in `world` (`ref_ctx.base_frame = "world"`, `/left_current_pose` and `/right_current_pose` publish in `world`).
- `PoseBasedReferenceManager::parsePoseStampedToState()` transforms any incoming target with `frame_id != "world"` via **live** `world → frame_id` TF at stage arrival time.

| Stage / Skill | Frame (`motion_frame_id`) | Why & Mode Requirement |
|---|---|---|
| Global project default (`runtime_defaults.frame_id`) | `world` | Keeps `ctx.base_world_pos == (0,0,0)` so `/get_entity_state` returns direct world coordinates with zero Isaac-vs-TF round-trip. |
| Multi-stage object skills (`dual_arm.carry`, `dual_arm.parallel_place`) | `"world"` | Precomputed stages stamped in `base_link` drift by `Δbase` on every stage once `BASE_UNLOCK` moves the chassis. Anchoring in `world` freezes all stages to the stationary box/shelf. |
| Single-stage chest align (`dual_arm.bimanual_align`) | `"base_link"` | Must run **after** confirmed `BASE_LOCK` (`require_confirmed: true`). Use `square_yaw: true`, explicit `align_position` Z (`level_z` auto-on), and reachable chest X (e.g. `0.62 m`). |
| Before `nav.navigate_to_object` / `nav.navigate_relative` | `map` / `direct` | Always run `robot.fsm_command` → `HOLD` (`require_confirmed: true`) first; otherwise world-frame OCS2 fights Nav2 `/cmd_vel`. |

- **RigidBody `base_link_entity_path`:** must point to the PhysX RigidBody prim that actually moves (Galbot S1: `/World/Galbot_S1/SteeringChassis/base_link`, **not** static nested `omni_chassis_base_link`; FiveAges W2: `.../Linkhou_S2/base_footprint`).
- **Grasp TF consistency:** always account for robot spawn `(x, y)` offset and URDF `base_footprint → base_link` Z offset (Galbot S1 `+0.0292 m`, W2 `+0.04 m`); do not assume origin spawn or flat overlap.
- **Posture stability (`BODY_RELATIVE`, never `BODY_FREE ↔ BODY_RELATIVE` toggling):** at a workbench under `BASE_LOCK`, switching `place` to `BODY_FREE` leans the torso backward (`body_x < -0.05 m`) on retreat, then switching back to `BODY_RELATIVE` on the next pick violently snaps the torso forward (and can jolt shallow grasps loose). Keep **`BODY_RELATIVE` consistently** across all workbench blocks:
  - Lock base (`BASE_LOCK`) during `dual_arm.carry` so the chassis does not sprint forward while closing fingers.
  - Unlock base (`BASE_UNLOCK`) during coupled rotation + `place` + retreat so the chassis glides smoothly instead of leaning the torso back.
  - Because `PlaceObj-5-Retreat` steps the base back ~8–12 cm per cycle, add a `run_on: not_first` `dual_arm.bimanual_align` (e.g. `reposition_over_blade` in `world` with `orientation_delta_rpy: [+π/2, 0, 0]`, `level_z: true`, gripper omitted so jaws stay open) **before** `BASE_LOCK` + `dual_arm.carry`; while still in `BASE_UNLOCK + BODY_RELATIVE`, it tilts hands back downward above the part and smoothly pulls the base back to nominal workbench distance without Nav2/MoveJ.

### Fixed-Base Full-Body WBC (e.g. FiveAges W2 `fixed_base.info`)
- **Frames & transitions:** use `motion_frame_id: "base_footprint"` + `ee_command_frame: "{arm}_eef"`. Never set `skip_fsm_change: true` on MoveJ blocks that rotate or fold the waist (explicit `FSM_MOVEJ` prevents base/WBC snapping). Before waist MoveJ/navigation, split `dual_arm.bimanual_align` (`body_upright: true`, matching `body_orientation_xyzw` `[0,0,0,1]` or `[0,0,1,0]`) out of any `parallel` Nav2 block so `BODY_TRACKING` straightens the torso first.
- **`HEAD_GAZE` reset on `FSM_MOVEJ`:** exiting `FSM_OCS2` into `FSM_MOVEJ` reverts `headMode` to `.info` default (`HEAD_DISABLE`). Send `HEAD_GAZE` before pick (`enable_head_gaze`) **and** re-send `commands: [BODY_CUSTOM_LOCK, HEAD_GAZE]` after transit MoveJ before place (`restore_body_custom_lock`). Because `fixed_base.info` has `muAlignmentHorizontal=1.0, muAlignmentVertical=0.0`, `HEAD_GAZE` tracks horizontal pan automatically while vertical pitch comes from MoveJ `head_positions` (`[0, 0.18]` pre-pick, `[0, 0.15]`/`[0, 0.0]` per shelf height, `[0, 0.0]` nav/reset).
- **`BODY_CUSTOM_LOCK` waist & reverse-chassis (`yaw = π`) reach:** with `body_joint1/2` locked during OCS2 pick and upright `phi = q1 - q2 + q3` (`body_joint2` limit `[-2.6601, 1.6050]`, never `-2.7`), `poc_pick_start_movej` fixes shoulder height `z_j3` (e.g., `q2 = -2.0` sits `+9.1 cm` higher than `-2.35`, starving lower-row picks). In `rev` (`yaw = π`, `q4 = -π`), lowering `q2` to `-2.35` shifts `body_link2` backward along world `-X` (`-8.4 cm`), so compensate by moving `nav_to_pick.approach_offset_x` closer (`-1.1 → -1.02`) to match forward `z_j3`/`x_j3` reach, and set `max_stage_duration >= 4.0` so lower-row reaches do not close grippers early.

---

## 3. Bimanual Box Carry & Hook-Gripper Recipes

- **Pick single box with both arms → use `dual_arm.carry` (handle mode), NOT `dual_arm.parallel_pick`:** `parallel_pick` is for two independent objects; `carry` provides synchronized `Forward → CloseIn → PregraspLift → Grasp → Retreat` for one box via `left_grasp_id: handle_01`, `right_grasp_id: handle_02` + `ee_tip`.
- **Prefer relative USD markers over fixed offsets:** bind `handle_01` / `handle_02` / `bottom` / `place_level*` with calibrated `pad_tcp` prim & TCP orientation fine-tuning in `default.usda` + `robot.yaml` (`ee_tip` → `ee_command_frame`).
- **Hook-gripper pick (`Ge103In`):** keep `ee_pregrasp_lift_offset: [0.0, 0.0, 0.05]` so hooks engage upward under handles **before** closing grippers (closing before lifting misses/collides).
- **Single-object rigid-body aligned `dual_arm.place` vs `dual_arm.parallel_place`:** never use legacy stop-pose `dual_arm.place` (translating frozen `l0`/`r0` midpoints by magic offsets drifts whenever pick lean, grip slip, or arm height changes). Choose the live-aligned skill that matches the task:
  - **One rigid body placed/flipped onto a workbench or fixture (no per-arm shelf markers) → object-aligned `dual_arm.place`:** pass `held_object_key`, `reference_object_key`, `object_position_offset`, `target_orientation_rpy`, and `align_orientation: full`. It performs one shared live held-object query (`allow_replay=False`) with quaternion hemisphere alignment, preserves exact rigid inter-hand invariants, holds current pose during `PlaceObj-3-Release`, then executes horizontal `retreat_xyz` followed by straight-up `retreat_lift_xyz` (never forward toward the part).
  - **Tapered / asymmetric rigid bodies:** always compute the exact **2-end natural resting pitch** (`target_orientation_rpy`) so both ends sit `+6..10 mm` above the tabletop simultaneously at `PlaceObj-2-Seat`. Releasing flat (`pitch = 0°`) leaves the narrower end elevated; when jaws open, it drops onto the open RG75 finger and gets hooked up during `RetreatLift`.
  - **Box-to-shelf / marker-to-marker placement → `dual_arm.parallel_place`:** author `bottom` on box USD prims + `place_level*` Xforms on shelf USDs (unified convention: `+X` robot-left when facing shelf, `+Y` out toward robot, `+Z` level surface normal), register them in `.meta/objects/{boxes,shelves}.yaml`, and mate live held `bottom` to target marker ($T_{\text{ee,seat}} = T_{\text{seat}} T_{\text{held}}^{-1} T_{\text{ee,cur}}$).
  - Supports `align_orientation: full | level | none`, `place_clearance`, `prepare_offset`, `spread_offset`, and `retreat_offset` (target marker frame, making forward & `rev` YAMLs identical) or `retreat_xyz` (`motion_frame`), plus `max_held_distance` and `body_tracking`.
  - Shares one live held-object query snapshot across both arms when placing a single shared box (`port7`), preserving two-hand spacing; `block_params.py` deep-merges `left_place` / `right_place` across `skill_defaults` and `scene_presets`.
  - Exit & reset continuity (`run_on`): use block/sub-block `run_on` (`first`, `last`, `not_first`, `not_last`, `first_of_task`, `last_of_task`, `middle`, `always`) so multi-round/chained tasks skip intermediate nav resets (e.g., `navigate_gesture (run_on: last)`, `exit_port* (run_on: last_of_task)`, `reposition_over_blade (run_on: not_first)`) and overlap start approach with `parallel: [nav_to_carry, pre_ocs2_carry_pose (start_delay_s: 1.0)]`. On tight-clearance Galbot S1, keep `parallel_place` → `HOLD` → `nav.navigate_relative` → `navigate_gesture (run_on: last)` sequential.
- **Object-USD grasp-marker authoring (`RG75`):** when flipping/carrying drops or slips, fix the grasp marker on the **object USD** itself (`objects/<part>.usdc`), not via scene overrides. Audit every marker against **all 20 RG75 finger collision boxes** (especially the thin rear `Cube_back_rib` extending `+34.8 mm` from the closed pad face = `+72.3 mm` when open!) and verify **symmetric parallel-wall contact (`>= 18 mm` on both fingers, `|center| <= 4 mm`)** — never pinch a 45° bevel or flared shoulder where one finger only touches `< 2 mm` (PhysX wedges/pops the part out during rotation even at high closing effort).
- **Directional flow-rack physics (`shelf2`):** never set zero isotropic friction on roller shelves (boxes drift sideways during placement). Keep friction `~0.5` and apply `PhysxSurfaceVelocityAPI` along the rack's inward roll axis on each level collider.

---

## 4. MoveJ, Joint Limits & Upstream URDF Symmetry Triage

- **Always include `head_positions` in MoveJ on full-body controllers:** `ocs2_wbc_controller` owns all 17 joints (`[body | head×2 | left×7 | right×7]`). During `HEAD_GAZE`, head joints can rest near/beyond MoveJ limits; omitting `head_positions` copies raw measured head angles and causes `StateMoveJ::validatePositionRequest()` to reject the **entire** MoveJ command until timeout.
- **Strictly interior joint targets:** keep `navigate_gesture` waist strictly inside URDF limits (Galbot S1: `body_positions: [0.74]` inside `[0, 0.75]`). Check initial joint config against tables/racks to avoid spawn/start collisions.
- **Keep arms raised during navigation:** run `parallel: [navigate_gesture, nav_to_carry]` before `pre_ocs2_carry_pose` (with `head_positions: [0.0, 0.0]`) so arms clear obstacles in transit.
- **MoveJ `Head feedback outside measured tolerance`:** disable FiveAges W2's hardcoded `-23°` `head_coupling` envelope in `ros2_controllers.yaml` (`head_coupling: { enabled: false }`) for robots with larger pitch limits like Galbot S1 (`±35°`). See `fasim-ros2-control-launch` §6.
- **Asymmetric left/right failure on symmetric Cartesian targets:** when logged EE targets are level/symmetric yet one arm fails with large error (e.g. `206 mm` vs `7 mm`), inspect upstream xacro/URDF joint limits, axes, and mounting signs (e.g. `galbot_s1_description`) against official upstream specs before tuning task YAML.

---

## 5. Nav2 Anti-Stall & Safe Box Turnaround

- **Pre-goal repulsion stalls:** match `local/global_costmap` `inflation_radius` below the robot-to-pallet/shelf clearance (`0.42 / 0.40 m` for `0.47 m` clearance at `port7`), lower `CostCritic.near_goal_distance` (`0.35`), enable BT `FollowPathPrecise` switch (`tolerance="0.55"`), relax `stopped_goal_checker` (`0.07 / 0.08`, stopped vel `0.08 / 0.10`), and align MPPI accel limits with `SwerveController`. See `fasim-ros2-control-launch` §8.
- **Never spin 180° next to a shelf while holding a box:** `Omni` MPPI approaches XY before spinning (`GoalAngleCritic`), and `NavigateThroughPoses` `<RemovePassedGoals radius="0.60"/>` ignores intermediate `yaw`. Use `nav.navigate_to_object` with:
  ```yaml
  via_offsets:
    - [ 1.95, 0.0, 3.1415 ]   # center of aisle, clear of pallet & shelf
  via_mode: waypoints         # stops and converges yaw via NavigateToPose before straight-in approach
  ```

---

## 5.1 P0/P1/P2 Closed-Loop Verification (`motion-preflight` → `motion-verify`)

Before asking a human to watch GUI Isaac Sim, close the loop automatically in two tiers:

1. **P0/P1 Offline Kinematic, Collision & Grasp Preflight (`motion-preflight`, ~15 s, no Isaac Sim):**
   ```bash
   motion-preflight --task-key <task_or_chain_key> --emit-states
   ```
   - Checks whole-body IK reachability, wrist `j6/j7` octagon margin, `BIMANUAL_STRETCH`, `GRASP_SHALLOW` (`< 15 mm`) / `GRASP_OFF_CENTER`, `GRIPPER_HITS_OBJECT`, `OBJECT_COLLISION`, `BODY_BACK_LEAN` (`body_x < -0.06 m`), `BODY_POSTURE_SNAP` (`|Δbody_x| > 0.16 m`), and offline Judge rules across all chain segments, emitting per-segment `world_state` JSON snapshots under `.diag/preflight/states/`.
2. **P2 Headless Real-Physics Multi-Trial Verification (`motion-verify`):**
   ```bash
   # Fast mid-chain iteration (~60s/trial) restoring directly from a prior live report.json or preflight state:
   ROS_DOMAIN_ID=42 motion-verify \
     --task-key rotate_blade --scene angle180 \
     --restore-state .diag/runs/<prev_seg>/report.json \
     --trials 3 --perturb-xy 0.008 --perturb-yaw 2.5 \
     --sim isaac-headless --no-keep-sim --timeout 300

   # Full end-to-end chain acceptance:
   ROS_DOMAIN_ID=42 motion-verify \
     --task-key transfer_and_rotate_blade \
     --trials 3 --sim isaac-headless --no-keep-sim --timeout 600
   ```
   - **Always isolate `ROS_DOMAIN_ID`** (e.g. `42`) when running `--sim isaac-headless`: otherwise `probe_isaac_sim()` on domain `0` attaches to any already-running GUI Isaac Sim (potentially a different scene) and pollutes the shared ROS graph.
   - **Prefer `--no-keep-sim` for multi-trial runs:** repeated `/reset_simulation` cycles on a single `ROS=fiveages` + `NavigationLaunch` process accumulate reset latency (`67 s → 105 s → 155 s → 269 s`), whereas cold-booting headless Isaac Sim takes ~30 s and auto-cleans GPU processes after every trial.
   - **Check `verify_report.json` metrics:** require `pass_rate = 100%`, small in-hand slip (`max_slip_pos_mm < 10 mm`), positive `min_j67_margin_deg`, `body_back_lean_blocks == []` (`body_x` reported in `base_footprint`, not `world`), and zero `ROTATION_GRIP_LOST`.

---

## 6. Symptom → Root Cause → Fix

| Symptom | Root Cause | Fix |
|---|---|---|
| Second run MoveJ hangs 60s on `body_joint` or head | `HEAD_GAZE` left head near limit or beyond W2 `head_coupling` `-23°` bound; MoveJ rejects full command | Add `head_positions: [0.0, 0.0]` + interior `body_positions`; set `head_coupling.enabled: false` in `ros2_controllers.yaml` |
| Multi-stage `carry` / `place` drifts mid-sequence or `bimanual_align` ends skewed | `motion_frame_id: base_link` re-projected every stage after `BASE_UNLOCK` moved the chassis | Use `frame_id: world` + `motion_frame_id: "world"` on `carry`/`parallel_place`; keep `align` in `base_link` after `BASE_LOCK` with `square_yaw: true` |
| Robot fights Nav2 or doesn't move cleanly into Nav2 | OCS2 still active in world frame instead of `HOLD` | Add `robot.fsm_command: HOLD (require_confirmed: true)` before every Nav2 call |
| One arm misses or hangs `200mm` off symmetric `align` target | `align_position` X too close to chest (`0.46`) or asymmetric upstream URDF joint limits | Push chest X out (`0.62 m`), check `left/right` URDF limits against official xacro |
| Hook grippers miss handle on pick or snag box on shelf release | Closing before hook lift, seating too deep, or spreading before dropping below handle | Tune `ee_pregrasp_lift_offset`; use `place_offset` + `post_release_offset` + `spread_offset` + full `retreat_offset` |
| Second-row/lower-row `dual_arm.place` drifts or hooks box edge | `dual_arm.place` translates frozen `l0`/`r0` stop pose after pick lean / `body_upright` + MoveJ | Migrate to `dual_arm.parallel_place` mating live box `bottom` to USD shelf `place_level*` markers |
| `rev` (`yaw = π`) lower-row pick misses or closes grippers early | Locked `body_joint2` too high (`-2.0` vs `-2.35`), backward `j3` shift not compensated, short `max_stage_duration` | Match lower crouch `body_positions` (`[-1.35,-2.35,-1.0,-π]`), move `approach_offset_x` closer (`-1.02`), set `max_stage_duration >= 4.0` |
| `HEAD_GAZE` stops tracking after waist MoveJ | Exiting `FSM_OCS2` into `FSM_MOVEJ` resets `headMode` to `.info` default (`HEAD_DISABLE`) | Re-send `commands: [BODY_CUSTOM_LOCK, HEAD_GAZE]` before place and set MoveJ `head_positions` per row |
| Box slides sideways on sloped flow-rack shelf | Isotropic friction set to `0.0` on rack colliders | Keep friction `~0.5` and set directional `PhysxSurfaceVelocityAPI` along rack inflow axis |
| Box/arm hits shelf during 180° approach turn | Direct `NavigateToPose` or `NavigateThroughPoses` turns at final pose near rack | Set `nav.navigate_to_object` `via_offsets` in open aisle + `via_mode: waypoints` |
| Project fails with `no robot profile ... under lerobot_ros2/examples` | `robot.yaml` still uses external `extends:` | Make `env/<Brand>/robot.yaml` self-contained without `lerobot_ros2/examples` refs |
| Torso leans far back on retreat then violently snaps upright on next pick | Toggling `BODY_FREE` (place) ↔ `BODY_RELATIVE` (pick) under `BASE_LOCK` | Keep `BODY_RELATIVE` throughout; use `BASE_LOCK` on `carry`, `BASE_UNLOCK` on rotate/place, and `run_on: not_first` `bimanual_align` to re-center the base |
| Tapered object gets hooked upward by open RG75 finger on `RetreatLift` | Placed flat (`pitch = 0°`), leaving narrower end elevated; it drops onto open finger on release | Set exact 2-end natural resting `target_orientation_rpy` (`+6..10 mm` at both ends), `hold_current_pose=True` on release, and straight-up `retreat_lift_xyz` |
| Coupled 90° rotation loses grip (`ROTATION_GRIP_LOST`, `L_grip → 0.00`, `slip ~21 mm`) despite high effort | Object-USD grasp marker pinches a 45° bevel/shoulder (`< 2 mm` contact on one finger) or collides with RG75 `Cube_back_rib` | Move marker on the **object USD** to flat parallel walls (`>= 18 mm` on both fingers, `|center| <= 4 mm`, `+3 mm` clearance to all 20 RG75 boxes) and verify 3/3 perturbed PASS with `motion-verify` |
| `motion-verify --sim isaac-headless` fails with `Entity '...' does not exist` or hangs on 3rd+ reset | Attached to another scene's GUI Isaac Sim on domain `0`, or repeated `/reset_simulation` accumulated reset lag | Run with isolated `ROS_DOMAIN_ID=42` and `--no-keep-sim` so each trial runs in a clean headless instance and auto-exits |

---

## Related

- `fasim-ros2-control-launch` — `OgnROS2ControlLaunch`, `OgnNavigationLaunch`, `StateMoveJ`, `/clock`, TF
- `USDA-OCS2-PhysX-Mujoco` — robot USD/URDF/variant setup
