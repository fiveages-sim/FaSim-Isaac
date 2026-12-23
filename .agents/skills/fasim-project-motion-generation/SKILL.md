---
name: fasim-project-motion-generation
description: >-
  Author, debug, and closed-loop verify self-contained fa-project-usd
  motion-generation tasks across multiple robots (FiveAges W2, Galbot S1, etc.).
  Covers project-local env/task_configs layout (brand-accurate env/W2 vs
  env/Anigon) without lerobot_ros2/examples coupling, articulated fixture
  operability & proxy-collider pre-audit (USD DriveAPI deg-unit damping,
  PrismaticJoint DriveAPI:linear, multi-box contact-feature & open-window
  colliders, visibility=invisible+purpose=guide), empty-background surrounding
  SphereLights & industrial PBR / OmniSurface frosted-glass materials with
  headless RTX preview, mobile-base WBC (world vs base_link, BODY_RELATIVE
  posture stability, run_on: not_first base re-centering), single-arm waist-yaw
  WBC (LEFT/RIGHT_ARM_DISABLE, single_arm.pick close_gripper & pose_tol_pos
  persistence, ee_tip xformOp:orient, RG75 load_type3 under-support cradle
  grasp, flipped 160deg hook, dual-latch door close & 2-leg L-path lock, OCS2
  body_link4 selfCollision avoidance), fixed-base full_body WBC (HEAD_GAZE
  reset on MoveJ, BODY_CUSTOM_LOCK waist/reverse-chassis reach), HOLD
  transitions before Nav2, marker-based dual_arm.carry / rigid-body aligned
  dual_arm.place / parallel_place, 2-end natural resting pitches, RG75 20-box
  object-USD grasp-marker authoring, P0/P1/P2 motion-preflight & motion-verify
  (isolated unused ROS_DOMAIN_ID), directional flow-rack PhysxSurfaceVelocityAPI,
  MoveJ head/limit/URDF symmetry & long-EE wrist-tuck triage (knee-safe RG75
  load_type3 tuck & low-crouch pick), Nav2 via_offsets safe turnarounds, and
  two-stage offline cinematography (motion-generation --record-video ->
  cinema_render.sh with standalone OVRTX + OVStage backend --backend ovrtx,
  zero-cut arc transitions, headless Pass 2 warehouse variant & simready-cn CDN
  payload mounting, RTPT hd 6-subframe vs low-SPP PathTracing denoiser-boiling
  trade-off, USD metersPerUnit focalLength/horizontalAperture 0.01/mpu scaling
  fixing thin-lens s_o==f transition flashes and cabinet-edge jaggies, and Kit
  6.2 PathTracing FFT lensFlares / OptiX denoiser traps).
---

# FaSim Project Motion Generation (`fa-project-usd`)

End-to-end authoring and debugging playbook for `environment/fa-project-usd/<Client>/<Project>` scenes driven by `motion-generation` (`robot_action_composer`) with in-process `ros2_control` + `Nav2`.

> **Mandatory ROS Isolation Rule (Background / Headless Physics):** Whenever launching **any** headless or background physics / simulation process (`motion-verify --sim isaac-headless`, headless Pass 1 `motion-generation --record-video`, `launch_scene.py --headless`, or standalone `ROS=fiveages` / `Nav2` checks), **always** set an isolated, unused `ROS_DOMAIN_ID` (e.g. check `/proc/*/environ` on the host and pick an unused non-zero ID such as `73`–`99`; never run on default `0` or blindly reuse another session's ID). Otherwise `/clock`, `/tf`, `ros2_control`, `Nav2`, and `probe_isaac_sim()` will collide with the user's default GUI Isaac Sim / ROS 2 environment. (By contrast, Pass 2 `cinema_render.sh --backend ovrtx` runs pure offline rendering with zero ROS/physics.)

Companion skills (do not duplicate):
- `fasim-ros2-control-launch` — `ROS2ControlLaunch`, `StateMoveJ` `head_coupling`, `/clock`, dynamic TF, passive EE / suction boundaries, `NavigationLaunch`.
- `USDA-OCS2-PhysX-Mujoco` — articulation, Robot Assembler, Physics variants.

---

## 1. Self-Contained Project Layout & Multi-Robot Rules

- **No external `lerobot_ros2/examples` coupling:** every `fa-project-usd` project is self-contained. Never point `extends:` or `motion-generation` discovery at `lerobot_ros2/examples/IsaacSim/robots`; purge legacy `v1` scenes and standalone `robots/` duplicates.
- **Canonical directory layout:**
  - `env/<Brand>/default.usda` + `env/<Brand>/robot.yaml` (one `robot.yaml` per robot variant in the project; use `env/W2/` for standard FiveAges W2 and reserve `env/Anigon/` strictly for scenes with Anigon skinning).
  - `maps/<project>/map.{png,yaml}` generated from actual USD world-space obstacle footprints (never ship placeholder `maps/open/`).
  - `task_configs/<robot_key>/*.yaml` (grouped cleanly by `robot_key`, never mixed into root alongside other robots).
  - `task_configs/.meta/objects/*.yaml` for shared USD rigid-body & grasp-marker registries (`boxes.yaml`, `shelves.yaml`).
- **Passive EE / suction:** do not wire `hook` or `suction` into `ros2_control` as fake joints (`joint_state_broadcaster` fails); keep suction control outside `ros2_control` (`suction_controller` naming) and detect actual actuated joints from USD.
- **Project `README.md`:** document project scenes, robot options, and task keys concisely with images; strip boilerplate framework explanations.

### 1.1 Scene-Asset Operability & Proxy Collider Pre-Audit

Before writing task YAMLs for articulated fixtures (doors, latches, drawers) or heavy CAD workpieces, run a fast (~12 s) standalone headless PhysX script to prove every mechanism moves and every dynamic part settles cleanly (`dz ≈ 0 mm`):

- **USD `DriveAPI("angular")` damping is in `N·m / (deg/s)` (57.3× SI `N·m·s/rad`):** SI-scale numbers like `1.5–5.0` effectively weld light latches/doors (`~86–286 N·m·s/rad`). Tune rotary latch/hinge damping to `~0.05–0.08` so latches stay put when released yet rotate freely on contact and doors swing smoothly.
- **`PhysicsPrismaticJoint` uses `PhysicsDriveAPI:linear`, NOT `:X`:** `drive:X:physics:damping` on a prismatic joint is silently ignored by PhysX; author `PhysicsDriveAPI:linear` (`drive:linear:physics:damping`, `stiffness = 0`) so drawers have real viscous resistance without drifting.
- **Multi-box analytical colliders for complex workpieces, slotted fixtures & flush door panels:** replace dense CAD meshes (e.g., 500k+ verts) with analytical `def Cube` colliders (`contactOffset = 0.002`) that preserve **every protruding physical contact zone AND every open gripper window** (grip lugs, discrete rack standoffs, 4 corner guide posts rather than solid side bars — never collapse stepped parts or slotted racks into one deck/bounding box). Align door panel colliders flush with the visual panel mesh (`Mesh_237`) so hooks/arms never visually clip through the door. In vanilla OpenUSD `pxr` (without `PhysxSchema`), author both schemas atomically via `Sdf.TokenListOp.Create(["PhysicsCollisionAPI", "PhysxCollisionAPI"])` so neither clobbers the other.
- **Hide every proxy collider in USD:** author **both** `token visibility = "invisible"` and `uniform token purpose = "guide"` on every pure-collider `Cube`/proxy `Mesh`, and audit composed parent layers (e.g. `board_drawer.usda`) for stray `token visibility = "inherited"` overrides that re-expose hidden child colliders. Keep `visibility = "inherited"` only on textured visual CAD meshes that also carry collision.

### 1.2 Scene Lighting (`empty` vs `warehouse`) & Industrial PBR / Frosted Glass Materials

- **Put surrounding `SphereLight`s inside `World.background = "empty"`:** never leave `/Environment/defaultLight` (`DistantLight`) outside `defaultPrim = "World"` in `scenes/scene.usda` — `env/<Brand>/default.usda` payloads only `/World` onto `/World/scene` (dropping `/Environment`), while opening `scene.usda` directly leaks the distant light into `warehouse`. Author 4 corner `SphereLight`s (`SphereLight_Corner_{PP,PN,NP,NN}`, `radius ≈ 0.35`, `intensity ≈ 45000–50000`, `Z ≈ 2.8`) inside `variantSet "background" -> "empty"` around the workspace footprint so `empty` is evenly illuminated from all sides and `warehouse` remains cleanly isolated.
- **Matte white metal vs brushed stainless steel under dark-sky `empty` Grid:** in RTX Path Tracing over a black Grid sky, `metallic >= 0.85` on white reflects the dark sky and reads as dark grey rather than white. Use:
  - **Matte white powder-coated metal** (cabinets, doors): `diffuseColor ≈ (0.86, 0.87, 0.89)`, `metallic ≈ 0.25`, `roughness ≈ 0.45`.
  - **Brushed stainless steel / machined silver** (shelves, workpieces, latches/hinges): `diffuseColor ≈ (0.76–0.80, 0.78–0.82, 0.80–0.85)`, `metallic ≈ 0.85–0.90`, `roughness ≈ 0.26–0.30`.
- **Transparent frosted glass on closed cabinets (`OmniSurface.mdl`):** pure refractive `OmniGlass` blocks direct shadow rays into a closed unlit chamber (rendering pitch black), while `UsdPreviewSurface` `opacity` alone renders flat opaque in `RaytracedLighting`. Author Isaac Sim's built-in `OmniSurface.mdl` (no external file path) on `outputs:mdl:{surface,displacement,volume}` with `thin_walled = true`, `enable_specular_transmission = true` (`specular_transmission_weight ≈ 0.78`, `specular_reflection_roughness ≈ 0.28`), subtle surface diffusion (`diffuse_reflection_weight ≈ 0.18`), outer glass sheen (`coat_weight ≈ 0.25`, `coat_roughness ≈ 0.14`), and `enable_opacity = true, geometry_opacity ≈ 0.55` (lets external lights softly illuminate interior drawers through the frosted pane), keeping a matching translucent `UsdPreviewSurface` fallback on `outputs:surface`.
- **Visual RTX check & large-USDA git hygiene:** after lighting or material edits, render a quick (~25 s) headless Isaac Sim `omni.replicator` preview (`PathTracing` or `RealTimePathTracing`) and inspect the PNG via `read_file` rather than guessing from shader numbers alone. When patching large text `.usda` assets (e.g. `aging chamber new.usda`, 66 MB), edit material/visibility lines surgically (avoid full-stage reformat diffs) and verify `git status` includes the asset before committing so CAD pink/green materials and proxy colliders never silently revert.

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

### 3.1 Single-Arm / Asymmetric Dual-EE (`RG75` + Passive `Hook_type1`) & Waist-Yaw WBC

- **Disable the idle arm during single-arm waist-yaw operations:** in `full_body` WBC (`ARMS_INDEPENDENT`), keeping the unused arm active in world-frame pose hold actively fights torso waist rotation (`body_joint4`). Send `LEFT_ARM_DISABLE` for right-arm-only hook blocks and `RIGHT_ARM_DISABLE` for left-arm-only gripper blocks; pair with `BODY_FREE` + `BASE_LOCK` to span multiple fixture zones (e.g., left/right cabinet latches, door pull, drawer, rack slot) from one parked stance via waist yaw instead of repeated Nav2 re-docking.
- **Explicit `close_gripper` & `pose_tol_pos` hygiene across `single_arm.*` blocks:** `single_arm.pick` persists `close_gripper` across consecutive calls, and `runner.py` persists per-block `pose_tol_pos` on `ctx.task_cfg.common`. Explicitly set `close_gripper` on **every** `single_arm.pick` block, and whenever a precision scoop/seat block tightens `pose_tol_pos` (e.g. `0.005`), explicitly restore `pose_tol_pos: 0.012` on the following block so move-relative/retreat stages do not spuriously time out at `6 mm`.
- **Under-support cradle grasp (`RG75 load_type3` & slotted fixtures):** on L-blade cradle pads (`11.2 mm` bottom blades + upper side clamp walls), lower `grasp_01` into the fixture's open channel **below** the workpiece body (with `>= 10 mm` gap below body bottom and `>= 2 mm` frame clearance above fixture rims), enter vertically from above with jaws open, and close so the blades slide underneath (`~18 mm` positive form-closure support) while the side walls clamp at `open_frac ≈ 0.10` (never pinch at `0.58` with the blade tips!). Pair with `pose_tol_pos: 0.005` + `hold_current_pose_on_grasp: false` (default `12 mm` tol + `hold_current_pose_on_grasp: true` stops `CloseIn` `8–10 mm` high and pinches the side wall), tighten Judge `grip_max_closed: 0.40` to catch regressions, and after `single_arm.place` release execute a **pure vertical `ee_retreat_offset` lift** before a separate horizontal `single_arm.move_relative` pull-out (a diagonal retreat clips the rack's front corner posts with the leading edge of the `50 mm` blade).
- **Flipped hook opening, dual-latch door closing & OCS2 `selfCollision` avoidance:**
  - **Offset flipped hook off exact `180°`:** when flipping a passive hook upward to avoid snagging the robot while opening a door, roll to `~160°` (not dead `180°`) to avoid SLERP antipodal ambiguity driving wrist `j5` into its `+168°` limit.
  - **Lift dual-latch doors strictly in the clear center zone:** keep wide grippers (`RG75 load_type3`, `±112 mm` closed) centered between both latches (`>= 10 cm` margin to each latch). Grazing an unlocked rotary latch spins it back into the striker interference zone (`[-68°, +38°]`), physically jamming the door at `~3°` and causing the holding arm to shove the base backward.
  - **Avoid `body_link4` vs forearm OCS2 `selfCollision` (`HOLD`):** when lifting a door with a long EE, shift `nav_to_door_close` laterally to align the active shoulder (`Y_target - Y_base ≈ +0.24 m`), keep the MoveJ prep elbow wide (`j2 ≈ 0.95`), use `BASE_UNLOCK` during the 3-stage lift, and switch back to **`BASE_LOCK`** before enabling the second arm to lock a latch (keeping `BASE_UNLOCK` while one arm presses a rigid door + the other reaches triggers WBC conflict).
  - **2-leg L-path for locking horizontal rotary latches:** when a rotary latch stays horizontal (`~+118°`), use `single_arm.pick`'s `Prepare → CloseIn → Lift` as a vertical `-Z` push near the tip (`+118° → +70°`) followed by a horizontal `-Y` sweep (`+70° → 0°`), maintaining `>= 70 mm` clearance from the pivot hub across `±15°` initial-angle variance.
- **`ee_tip` USD chain requires `xformOp:orient` (never `rotateZYX`):** `robot_action_composer`'s `sim_backend/isaac.py` local-chain resolver parses `xformOp:translate` + `xformOp:orient` / `xformOp:rotateXYZ`, ignoring `xformOp:rotateZYX`. Author EE mounts and tool-tip markers (`RG75/pad_tcp`, `Hook_type1/hook_tcp`) with `xformOp:orient` so `ee_tip` points directly at the upstream asset prim with zero scene-local workarounds.

---

## 4. MoveJ, Joint Limits & Upstream URDF Symmetry Triage

- **Always include `head_positions` in MoveJ on full-body controllers:** `ocs2_wbc_controller` owns all 17 joints (`[body | head×2 | left×7 | right×7]`). During `HEAD_GAZE`, head joints can rest near/beyond MoveJ limits; omitting `head_positions` copies raw measured head angles and causes `StateMoveJ::validatePositionRequest()` to reject the **entire** MoveJ command until timeout.
- **Strictly interior joint targets:** keep `navigate_gesture` waist strictly inside URDF limits (Galbot S1: `body_positions: [0.74]` inside `[0, 0.75]`). Check initial joint config against tables/racks to avoid spawn/start collisions.
- **Keep arms raised & wrist-tucked for long EEs during navigation / waist turns:** run `parallel: [navigate_gesture, nav_to_carry]` before `pre_ocs2_carry_pose` (with `head_positions: [0.0, 0.0]`) so arms clear obstacles in transit. With extra-long EEs (`RG75 load_type3`, `353 mm`), do **not** use `j6 = +0.55` on the Bosch fold (`j5 = 0`) — it points the pad straight into W2's crouched `body_link2` knee (`-6.1 cm` clip during waist turns). Use the collision-audited knee-safe tuck `[-0.40, 1.40, 1.05, -1.75, -1.57, 0.45, 0.0]` (`j5 = -1.57` rolls the wide pad clear: torso `+3.7 cm`, legs `+10.6 cm`, `0` clips across full trajectories), keep shelf-aligned `pre_pick_movej` (`[-0.638, 1.528, 1.562, -1.680, 0.0, -0.787, 0.0]`) separate, lower shelf-pick crouch (`body_link4: 0.98 m → 0.84 m`) to avoid straight-arm hyperextension (`elbow 155° → 108°`), and add extra lateral `nav_to_shelf` margin (`approach_offset_y: 0.26`) against Nav2 arrival jitter near shelf posts.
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
   - **Always isolate an unused `ROS_DOMAIN_ID`** (per the top-level ROS Isolation Rule; check `/proc/*/environ` first and pick an unused non-zero ID rather than default `0` or another session's `42`) for every headless/background physics run (`motion-verify`, headless `motion-generation`, `launch_scene.py`): otherwise `probe_isaac_sim()` attaches to an already-running GUI/headless Isaac Sim and fights with the default environment over `/clock`, `/tf`, `ros2_control`, and `Nav2`. If you cancel a run early, filter `/proc/*/environ` by that exact `ROS_DOMAIN_ID` and `SIGKILL` only its orphaned `launch_scene.py` Kit child (Kit ignores `SIGTERM`) without touching domain `0` or other sessions.
   - **Prefer `--no-keep-sim` for multi-trial runs:** repeated `/reset_simulation` cycles on a single `ROS=fiveages` + `NavigationLaunch` process accumulate reset latency (`67 s → 105 s → 155 s → 269 s`), whereas cold-booting headless Isaac Sim takes ~30 s and auto-cleans GPU processes after every trial.
   - **Check `verify_report.json` metrics:** require `pass_rate = 100%`, small in-hand slip (`max_slip_pos_mm < 10 mm`), positive `min_j67_margin_deg`, `body_back_lean_blocks == []` (`body_x` reported in `base_footprint`, not `world`), and zero `ROTATION_GRIP_LOST`.

### 5.2 Two-Stage Offline Cinematography (`--record-video` → `cinema_render.sh`)

Generate constant-sim-time HD/2K demo videos without slowing physics or drifting grasps by decoupling recording from rendering (`exts/fasim.replicator.sdg` + `robot_action_composer`):

1. **Pass 1 (Physics Record, zero render overhead):** place `<task_stem>.camera.yaml` beside the task YAML (`sample_fps: 60`) and run `motion-generation --record-video` (or `CINEMA_TAKE_DIR=...`). **When running Pass 1 headless/in background, prefix with an isolated unused `ROS_DOMAIN_ID=<id>`** (same domain for both the headless sim and `motion-generation`) so it never fights with the user's default `ROS_DOMAIN_ID=0` environment. Records all moving rigid-body world transforms into `<take_dir>/{stage_track.npz, cues.json, camera_script.yaml}`.
2. **Pass 2 (Offline Pure-Visual Render, physics & ROS never run):**
   ```bash
   # One-time isolated OVRTX + OVStage venv setup (never pollutes lerobot_ros2/.venv or Isaac Sim):
   ./exts/fasim.replicator.sdg/scripts/setup_ovrtx_venv.sh   # or ./exts/fasim.replicator.sdg/scripts/sdg.sh setup-ovrtx

   # Fast per-shot 2K framing, material & lighting check (~20-90 s) BEFORE full render:
   ISAACSIM_ASSET_REGION_PROFILE=china ./exts/fasim.replicator.sdg/scripts/cinema_render.sh <take_dir> \
     --backend ovrtx --quality hd --subframes 6 --fps 60 --width 2560 --height 1440 \
     --camera-script <script.camera.yaml> --preview-keyframes <take_dir>/keyframes_2k

   # Recommended production 2K 60fps demo render (OVRTX RTPT hd, 6 subframes; ~4.4-4.9 fps, ~15-17x faster than Isaac PT):
   ISAACSIM_ASSET_REGION_PROFILE=china ./exts/fasim.replicator.sdg/scripts/cinema_render.sh <take_dir> \
     --backend ovrtx --quality hd --subframes 6 --fps 60 --width 2560 --height 1440 \
     --camera-script <script.camera.yaml> -o demo_ovrtx_2k_60fps_rtpt_hd.mp4

   # Unbiased PathTracing master (only when high SPP >=32-64 is needed; slower):
   ISAACSIM_ASSET_REGION_PROFILE=china ./exts/fasim.replicator.sdg/scripts/cinema_render.sh <take_dir> \
     --backend ovrtx --quality high --fps 60 --width 2560 --height 1440 -o demo_ovrtx_2k_60fps_pt.mp4
   ```
   - **Standalone OVRTX + OVStage backend (`--backend ovrtx`, `cinema_ovrtx_backend.py`) — preferred over headless Isaac Sim Kit:**
     - Runs in isolated `.venv-ovrtx` (no Kit startup, zero `pxr` ABI clash, stage ready in `~2 s`). Verified on Siemens (`11,762` frames / `196 s` in `40.5 min` @ `4.84 fps`), Kunhua (`5,939` frames / `99 s` in `22.4 min` @ `4.44 fps`), and LinkReal (`10,619` frames / `177 s` in `40.8 min` @ `4.35 fps`) with frosted glass, warehouse PBR, PiP, and CJK HUD intact.
     - **Runtime invariants:** probe `VK_ICD_FILENAMES` at `/etc/vulkan/icd.d/nvidia_icd.json` first (before `/usr/share/vulkan/icd.d/`); open wrapped USDA via `ovstage.Stage` + `renderer.attach_ovstage(stage)` + isolated `def Scope "/_CinemaRender"` (do not `over "Render"`); read initial `omni:fabric:worldMatrix` at ordinal 1 and preserve non-unit asset scales via SVD polar decomposition (`extract_scale_shear(world0) @ m_rt`) before writing `omni:xform` + `omni:resetXformStack=True` + `stage.compute_hierarchy()`; decode interned `uint64` token IDs in `customData:fasim_asset_root_rel_path` via `pdict.token_to_string(ovstage.Token(int(raw)))`; resolve `china` region profile to HTTP-Range-capable CDN `https://assets.simready.cn/Assets/Isaac/6.2` (raw Alibaba OSS fails without Kit's S3 plugin, and incomplete local caches lack `.::OmniUe4Base` MDLs → red walls). Cannot switch `enable_pathtracing` vs `enable_realtimepathtracing` within one process; `OptixDenoiserContext failed` warning in RTPT-only mode is harmless.
   - **Legacy Isaac Sim Kit backend (`--backend isaac`, `cinema_renderer.py`):** run with `--/app/useFabricSceneDelegate=false`; prepare all `xformOp:transform` & camera DoF attributes **outside** `Sdf.ChangeBlock()` (`AddTransformOp` inside `ChangeBlock` raises `Tf.ErrorException`), then batch per-frame pose writes inside `ChangeBlock`; disable the unused default Kit viewport (`vp.updates_enabled = False`) and attach `device="cuda"` RGB annotators.
   - **Zero-cut continuous sweeps (`path: arc`):** use `transition: {type: blend, easing: smootherstep, path: arc}` (`arc_direction: cw|ccw`, `arc_center`, `arc_lift_z`, `arc_radius_boost`, `sin²(πw)` lift) for smooth `C²` opposite-side camera arcs around fixtures without cutting or clipping walls/robots.
   - **Offline `warehouse` background switching (no Pass 1 rerun):** declare `variants: {/World/scene: {background: warehouse}}` in `.camera.yaml` or pass `--variant /World/scene:background=warehouse` (`--cinema-variant` on `motion-generation`; merge priority `recorded < script < CLI`). Both backends auto-mount `customData["fasim_asset_root_rel_path"]` payloads (`warehouse_with_forklifts.usd`), and `cinema_render.sh` exports `ISAACSIM_ASSET_REGION_PROFILE` so `fa_sim.local.conf`'s `china` mirror is honored.
   - **RTPT (`hd`, 6 subframes) vs `PathTracing` (why low-SPP PT boils on 60fps video):**
     - **Low-SPP `PathTracing` (`balanced` 12 spp) causes temporal "denoiser boiling":** moving scenes MUST call `clear_history()` every frame (skipping it causes severe ghosting trails on moving arms/boxes), and spatial-only OptiX denoising (`optix:temporal = 0`) independently reconstructs noisy 12-ray Monte Carlo pixels every frame, making glossy surfaces and thin aluminum extrusions shimmer/boil at 60fps. Only use `PathTracing` for unbiased masters at **high SPP (`32–64+ spp`, `high`/`ultra`)** with `pixelFilter="gaussian"` (`radius=1.5`), `radianceCache=0`, and `optixDenoiser/blendFactor=0.0`.
     - **OVRTX `RealTimePathTracing` (`quality: hd`, explicit `--subframes 6`) is the default sweet spot for 2K 60fps demos:** ReSTIR + motion-vector temporal reprojection + RTXAA/DLAA cuts steady-shot oscillation `33%–86%` vs 12 spp PT while running `2.15×` faster, and OVRTX RTPT natively ray-traces thin-lens DoF (`omni:rtx:post:dof:enabled = 0`) with zero 2.5D foreground cutout halos. Always pass explicit `--subframes 6` on CLI if `.camera.yaml` overrides `subframes: 3` for PT.
   - **Sharpness, optical DoF & Post-FX invariants:**
     - **Override USD-baked `"performance"` DLSS:** GUI-saved USDs often bake `omni:rtx:post:dlss:execMode = "performance"` (50% internal res). Explicitly set `rendermode`, `aa:op` (`4` = native RTXAA/DLAA for `hd`/PT, `3` = DLSS Quality for `fast`), and `dlss:execMode`.
     - **Scale `focalLength` & `horizontalAperture` by `0.01 / metersPerUnit` (NEVER compensate with `fStop *= 100 * mpu`):** `UsdGeomCamera` authors `focalLength` and `horizontalAperture` in `0.1 * metersPerUnit`, so writing raw mm (`24.0` / `36.0`) onto a `metersPerUnit = 1.0` stage creates a **$2.40\,\text{m}$ focal-length lens**! Inflating `fStop *= 100` shrinks the aperture diameter, **but leaves a thin-lens singularity at $s_o = f = 2.40\,\text{m}$** (`2.54 m` at 25.4 mm) in the CoC denominator $(s_o - f)$ — causing **2–3 frame full-screen bokeh whiteout flashes** whenever `focusDistance` crosses $0.1 \times \text{fl}$ AND **sawtooth jaggies at foreground-cabinet-to-background depth edges** in RTPT. Both backends now share `cinema_director.usd_camera_lens_scale(stage_mpu) = 0.01 / mpu` (writing `0.24` / `0.36` at `mpu = 1.0`) with **unscaled physical `fStop`** (`4.8–8.0` for crisp wide-angle; `2.0–2.8` if stronger shallow bokeh is desired on a true 24 mm lens). Keep `post:dof:overrideEnabled = False` so `head_camera` PiP (`fStop = 0.0`) stays razor-sharp.
     - **Kit RTPT screen-space DoF vs OVRTX ray-traced DoF:** under `--backend isaac`, `RealTimePathTracing` still uses 2.5D Z-buffer post-DoF (`/rtx/post/dof/enabled = True`), which creates foreground silhouette halos on close `arc` passes (pass `--no-post` for Isaac RTPT drafts, or prefer `--backend ovrtx` where RTPT traces native ray-traced DoF with `post:dof:enabled = 0`).
     - **Guard `PathTracing` FFT `lensFlares` & OptiX `blendFactor`:** under `PathTracing` + high-nit `warehouse` ceiling lights, physical FFT `lensFlares` corrupts the HDR buffer into full-frame Gaussian blur (`10×` sharpness drop) — both backends auto-disable `lensFlares` under `PathTracing` (`bloom=off(pt-guard)`), and keep RTPT `warehouse` bloom ultra-subtle (`scale: 0.0025, cutoff: 12.0`). Keep `optixDenoiser/blendFactor = 0.0` (nonzero values inject raw grain onto frosted glass and concrete floors).
   - **Post-render luminance-jump audit:** after every full MP4 render, run a quick `ffmpeg` 640×360 RGB scan (`max |Δmean|` across all frames) and spot-check the top-delta frame to guarantee zero transition flashes or defocus glitches before delivery.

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
| `motion-verify --sim isaac-headless` fails with `Entity '...' does not exist` or hangs on 3rd+ reset | Attached to another scene's GUI Isaac Sim on domain `0`, or repeated `/reset_simulation` accumulated reset lag | Run with an unused isolated `ROS_DOMAIN_ID` (check host first) and `--no-keep-sim` so each trial runs in a clean headless instance and auto-exits |
| Articulated door/latch won't budge or drawer drifts freely with no damping | USD `DriveAPI("angular")` damping is in `N·m/(deg/s)` (`57.3×` SI); prismatic joint used `PhysicsDriveAPI:X` instead of `:linear` | Tune rotary damping to `~0.05–0.08`, switch prismatic drive to `PhysicsDriveAPI:linear`, and verify in a standalone 12 s PhysX check before writing task YAML |
| Proxy collider renders as solid grey/white box covering door window or handle | Collider `Cube` left at `visibility="inherited"` (or overridden back to `inherited` in parent assembly like `board_drawer.usda`) | Set `token visibility = "invisible"` + `uniform token purpose = "guide"` on all pure-collider prims and audit composed parent overrides |
| Single-arm waist-yaw reach stalls or rotates robot torso sluggishly | Unused arm stays active in `ARMS_INDEPENDENT` world-frame pose hold and resists `body_joint4` | Add `LEFT_ARM_DISABLE` (right-arm ops) / `RIGHT_ARM_DISABLE` (left-arm ops) to `robot.send_mode_command` and use `BODY_FREE` + `BASE_LOCK` |
| Gripper skips closing on `single_arm.pick` after a passive-hook `single_arm.pick` | `close_gripper: false` persisted from the preceding `single_arm.pick` call | Explicitly author `close_gripper: true` or `false` on every `single_arm.pick` block |
| Right-arm hook snaps 180° on Play or `ee_tip` offset is rotated 180° | Upstream mount authored `xformOp:rotateZYX=(0,0,-180)` with mismatched `AssemblerFixedJoint.localRot0=(1,0,0,0)` (ignored by `sim_backend/isaac.py`) | Fix upstream EE asset + mounts to Play-safe identity weld (`xformOp:orient`, flange rotation on non-RB children, canonical `<ee>_tcp` prim); see `fasim-ros2-control-launch` §2.1 |
| Under-support cradle grasp (`RG75 load_type3`) pinches sides (`L_grip=0.58`) instead of sliding underneath | Default `pose_tol_pos=0.012` + `hold_current_pose_on_grasp=true` freezes `CloseIn` `8–10 mm` high, placing L-blades against workpiece sides | Lower `grasp_01` into the fixture channel (`>= 10 mm` below body bottom), set `pose_tol_pos: 0.005` + `hold_current_pose_on_grasp: false` (restore `0.012` on next block), tighten Judge `grip_max_closed: 0.40`, and preserve open rack window colliders + vertical post-place lift |
| Cabinet door jams at `~3°` during lift and robot base slides backward under `BASE_LOCK` | Wide gripper (`RG75 load_type3`) grazed an unlocked rotary latch during door lift, spinning it back into the striker collision zone (`[-68°, +38°]`) | Shift door-lift Y and `nav_to_door_close` Y together into the clear center between both latches (`>= 10 cm` clearance to each latch, keeping shoulder alignment `Y_lift - Y_base ≈ +0.24 m`), and switch `BASE_UNLOCK → BASE_LOCK` before enabling the second arm |
| Door lift triggers OCS2 `HOLD` or flipped hook drives `j5` into `+168°` limit | `body_link4` vs forearm `selfCollision` from tight prep elbow / centerline stance, or exact `180°` hook roll SLERP ambiguity | Keep prep elbow wide (`j2 ≈ 0.95`) + shoulder-aligned stance + `BASE_UNLOCK` on lift; tilt flipped hook `~20°` off `180°` (`160°` roll) |
| Frosted glass door window renders pitch black (`OmniGlass`) or flat opaque (`UsdPreviewSurface`) | Pure refractive `OmniGlass` blocks direct shadow rays into a closed unlit chamber; `UsdPreviewSurface` `opacity` skips translucent transmission in `RaytracedLighting` | Use built-in `OmniSurface.mdl` (`thin_walled=true`, `enable_specular_transmission=true`, `specular_transmission_weight≈0.78`, `specular_reflection_roughness≈0.28`, `diffuse_reflection_weight≈0.18`, `enable_opacity=true`, `geometry_opacity≈0.55`) + verify via headless RTX render |
| White metal cabinet looks dark grey in `empty` Grid background, or `scene.usda` lighting differs from `env/W2/default.usda` | High `metallic` (`0.85+`) on white reflects the black Grid sky; `/Environment/defaultLight` outside `/World` is ignored when `scene.usda` is payloaded onto `/World/scene` | Use `metallic≈0.25, roughness≈0.45` for matte white powder-coated metal (`metallic≈0.88, roughness≈0.26` for stainless steel), and place 4 corner `SphereLight`s inside `World.variantSet "background" -> "empty"` |
| `RG75 load_type3` clips W2's crouched knee during waist turn or grazes shelf post on pick | Bosch tuck with `j6=+0.55, j5=0` aims the `353 mm` pad into `body_link2` (`-6.1 cm`); tight `approach_offset_y=0.20` leaves `< 2 cm` margin for Nav2 jitter | Use knee-safe tuck `[-0.40, 1.40, 1.05, -1.75, -1.57, 0.45, 0.0]` on all tuck/turn MoveJ blocks, keep shelf-aligned `pre_pick_movej` separate with lower crouch (`body_link4 ≈ 0.84 m`), and raise `nav_to_shelf.approach_offset_y` to `0.26` |
| Pass 2 video looks soft/blurry, or low-SPP `PathTracing` (`12 spp`) shows temporal "denoiser boiling" on moving objects/aluminum | USD-baked `dlss:execMode="performance"` (50% res), `subframes=1` stale history, or per-frame `clear_history()` + spatial-only OptiX denoising independent 12-spp Monte Carlo noise | Prefer `--backend ovrtx --quality hd --subframes 6` (RTPT + ReSTIR + motion-vector reprojection + RTXAA/DLAA, `~4.5 fps` @ 2K); for `PathTracing` masters use `>=32–64 spp` (`high`/`ultra`) with `pixelFilter="gaussian"` (`radius=1.5`) and `radianceCache=0` |
| Camera transition flashes blurry/bright for 2–3 frames (`s_o ≈ 2.4 m`) AND placed white cabinets show sawtooth jaggies against warehouse floor | Raw mm `focalLength=24.0` / `horizontalAperture=36.0` on a `metersPerUnit=1.0` stage represents a `2.40 m` physical lens; `fStop *= 100` leaves a thin-lens pole at `s_o = f = 2.40 m` (CoC → ∞) and exaggerates depth-edge DoF noise | Multiply `focalLength` and `horizontalAperture` by `usd_camera_lens_scale(mpu) = 0.01 / mpu` (`0.24`/`0.36` at `mpu=1.0`) and write unscaled physical `fStop` (pole moves to `0.024 m`, behind near clip) |
| Switching Pass 2 to `background=warehouse` loads empty void, red missing-MDL walls, or stalls on NVIDIA US S3 | `empty.usda` mounts `warehouse_with_forklifts.usd` via BehaviorScript (`fasim_asset_root_rel_path`) that does not auto-fire in headless Pass 2; raw Alibaba OSS breaks HTTP Range reads in OVRTX, and incomplete local caches lack `.::OmniUe4Base` | Use `cinema_render.sh` with `ISAACSIM_ASSET_REGION_PROFILE=china`; OVRTX resolves `china` to `https://assets.simready.cn/Assets/Isaac/6.2` CDN and decodes `uint64` token IDs for `fasim_asset_root_rel_path` |
| OVRTX backend fails with `ERROR_INCOMPATIBLE_DRIVER` or renders small scaled props (e.g. `0.04` apples) as giant `1 m` objects | `VK_ICD_FILENAMES` pointed at `/usr/share/vulkan/icd.d/` instead of `/etc/vulkan/icd.d/nvidia_icd.json`; writing rigid `m_rt` under `omni:resetXformStack=True` discarded initial asset scale | Auto-probe `/etc/vulkan/icd.d/nvidia_icd.json` first and preserve non-unit scale/shear via SVD `extract_scale_shear(omni:fabric:worldMatrix) @ m_rt` |
| Foreground robot head/collar shows reddish halo & cutout blur during `arc` (Kit RTPT) or entire `PathTracing` frame blurs including PiP | Kit `RealTimePathTracing` uses 2.5D Z-buffer post-DoF; Kit 6.2 `PathTracing` + physical FFT `lensFlares` blurs HDR buffers under warehouse lights; nonzero `optixDenoiser/blendFactor` adds glass/floor grain | Use `--backend ovrtx` (native ray-traced RTPT DoF with `post:dof:enabled=0`) or `PathTracing` with `post:dof:enabled=0`, disable `lensFlares` under `PathTracing` (`bloom=off(pt-guard)`), set `optixDenoiser/blendFactor=0.0`, and keep RTPT bloom at `scale=0.0025, cutoff=12.0` |
| Cabinet turns back to CAD pink/lavender and hidden latch cubes reappear after a repo commit | Large 66 MB `objects/aging chamber new.usda` was omitted or reverted during commit/checkout while sibling object files were committed | Patch large `.usda` assets surgically by line range (`+39/-27` lines, no full-stage reformat) and check `git status` before committing |

---

## Related

- `fasim-ros2-control-launch` — `OgnROS2ControlLaunch`, `OgnNavigationLaunch`, `StateMoveJ`, `/clock`, TF
- `USDA-OCS2-PhysX-Mujoco` — robot USD/URDF/variant setup
