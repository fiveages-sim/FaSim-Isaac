---
name: isaac-urdf-usda-ocs2
description: >-
  Converts URDF/xacro to Isaac Sim USDA, assembles multi-part robots with Robot
  Assembler, builds Physics/Side/component variants, and tunes PhysX + MuJoCo
  layers for stable OCS2 / ros2_control. Use when importing URDF, Asset
  Transformer, Robot Assembler, variantSets, VariantSwitcher, Physics=physx|
  mujoco, gripper mimic/drive, AdaptiveGripperController, Newton vs PhysX,
  nested Chassis/arm ROS graphs, ArticulationController jointNames, USDA parse
  errors on adapter payloads, 4WS cmd_vel / steer PD, optical USD Camera,
  Cobot Magic / Tracer / ARX Lift2S / LunarBot / Split Aloha / Ranger Mini,
  DifferentialController cmd_vel / caster Drive strip / maxWheelSpeed traps.
  Humanoid xacro import (Zerith H1 and similar) uses the official URDFImporter
  path in fasim-urdf-isaac-import; do not part-split.
---

# Isaac URDF → USDA → Variants → OCS2 Physics

End-to-end workflow for ROS robots in **Isaac Sim 6**: import, assemble, variantize, and stabilize **PhysX** + **Newton/MuJoCo** for **OCS2** / topic-based `ros2_control`.

**Companion skills:** For deep MuJoCo-only porting patterns see project skill `fasim-robot-mujoco-physics` if present. For gripper/PhysX close pitfalls see [reference.md](reference.md). For **humanoid xacro → official `urdf_import.py`** (one tree, `visuals/`+`collisions/`, materials) see `fasim-urdf-isaac-import`. **Zerith H1** is one articulation from Isaac Sim `URDFImporter` + Asset Transformer (`~/isaacsim/skills/urdf-mjcf-to-usd-conversion`); do not part-split it. `base_link` collisions use convexDecomposition with two hulls, not a solid column.

**Reference assets**

| Robot | Path |
|-------|------|
| Galaxea_R1 | `robots/humanoid/Galaxea/R1/` — Chassis + nested ROS retarget |
| Split Aloha | `robots/mobile_manipulator/Agilex/Split Aloha/` — Ranger Mini + dual Piper + lift camera |
| Ranger Mini | `robots/mobile_base/Agilex/Ranger Mini/` — 4WS cmd_vel + steer/wheel Drive split |
| Piper Revo EE | `robots/manipulators/AgileX/Piper/payloads/EE/` — Revo1/Revo2 tcp mounts |
| Cobot Magic V1 | `robots/mobile_manipulator/Agilex/Cobot Magic V1/` — Tracer chassis + dual X5/R5 |
| Tracer V1 | `robots/mobile_base/Agilex/Tracer V1/` |
| ARX Lift2S 6.0 | `FaSim-Isaac/robots/mobile_manipulator/ARX/Lift 2S/` |
| ARX Gripper PhysX | `FaSim-Isaac/robots/manipulators/ARX/Gripper_2025/payloads/Physics/physx.usda` (旧 crate `ARX5_Gripper_2025` 已移除) |
| Zerith H1 | `robots/humanoid/Zerith/H1/` — one-tree `urdf_import.py`, then USDA supplements (`fasim-urdf-isaac-import`) |
| Notes | `Isaac-Intern-Folder/LunarBot/notes/URDF-to-USD-USDA.md` |

## Checklist

```
- [ ] 1. Split URDF parts; expand xacro; record mount poses
- [ ] 1b. Humanoid xacro (Zerith H1): `fasim-urdf-isaac-import` official `urdf_import.py` + `visuals/`/`collisions/`. Do not part-split.
- [ ] 2. Isaac 5: URDF → USD; Isaac 6: Asset Transformer → USDA
- [ ] 3. Robot Assembler: child→parent; merge articulation (delete child roots)
- [ ] 4. Root variantSets + local adapter payloads (not direct category refs)
- [ ] 5. Physics=none|physics|physx|mujoco; Physics first in variantSets
- [ ] 6. Nested Physics propagation OR VariantSwitcher-friendly (no sticky child Physics on mounts)
- [ ] 7. Env selections match variant *option* names after renames
- [ ] 8. PhysX drives/mimic + Side robotJoints; MuJoCo strip Drive + MjcActuator
- [ ] 9. Nested ROS: retarget targetPrim/chassisPrim; author jointNames (no ConstructArray)
- [ ] 10. `Sdf.Layer.FindOrOpen` every new adapter USDA before blaming the child asset
- [ ] 11. Validate OCS2 open/close + arms under PhysX and Newton separately
```

---

## 1. URDF → USD → USDA

### 1.1 Prepare

- Import **one articulation per file** (chassis, base, arm, gripper, wheel).
- Expand xacro to flat URDF; fix mesh paths.
- Record fixed-joint mount **translate + RPY** from the full robot xacro before assembly.

### 1.2 Convert

| Step | Isaac | Action |
|------|-------|--------|
| Import | **5.x** | File → Import URDF → per-component output folder |
| Transform | **6.0.x** | Open USD → Tools → Robotics → Asset Transformer → Isaac Sim Structure → Execute |
| Cleanup | 6 | Keep `.usda` + `payloads/` + `Textures/`; drop old `.usd` / `configuration/` when USDA loads |

Prefer file import over ROS2 URDF node (Fast DDS vs Zenoh mismatches).

### 1.3 Physics after transform

| Joint role | Drive `type` | Target | Stiffness | Damping |
|------------|--------------|--------|-----------|---------|
| Position (arms, lift, **steer**) | **`force`** | `targetPosition` | tuned (e.g. 60000) | tuned (e.g. 6000) |
| Continuous **wheel** | **`acceleration`** | `targetVelocity` | **0** | high (e.g. `1e5`) |
| Mecanum | same as wheel + `isaacmecanumwheel:radius/angle` | | | |

Wheels must **not** use `force` + `damping=1e5`: that is a huge torque (`τ = D·(ω*−ω)`), four modules fight, chassis jitters. Linkhou S2 / Ranger Mini: `acceleration`, `stiffness=0`, `damping=1e5`; `cmd_vel` script `linearGain ≈ 1/r` (S2 `r=0.07` → 14.28; Ranger Mini `r=0.09` → **11.262**). Steer stays `force`. **Do not** copy Linkhou steer `K=60000 D=6000` onto Ranger Mini (small-angle overshoot). Ranger Mini steer: `D ≈ 0.2·K` (e.g. 1500/300), `maxForce` high enough to beat tire scrub, `maxJointVelocity` matched in the 4WS script slew. `vy`+`ω` must **gate wheel speed until all four steers align** — see [reference.md](reference.md) § 4WS. Do **not** copy `1e5` into MuJoCo actuators.

---

## 2. Robot Assembler

**Tools → Robotics → Asset Editor → Robot Assembler**

1. Attach **child → parent** with xacro mount pose (prefer named robot links/sites).
2. Set **Assembly Namespace** to the prim name used in variants (e.g. `AC_One_Base`, `Arm_Left`).
3. Parent keeps a single articulation root. Merge DOFs with `isaac:physics:robotJoints` / `robotLinks` at composed child paths.
4. **Do not** hot-swap gripper EE mid-sim (PhysxMimicJoint fails). Assemble with EE selected, or stop sim before changing EE.

**Chassis** — delete ArticulationRoot on the prim that actually has it (Galaxea SteerChassis: `base_link`; Tracer: child **root**). Galaxea only deletes `PhysicsArticulationRootAPI`. Assembler adds `AssemblerFixedJoint`.

```usda
over "base_link" (
    delete apiSchemas = ["PhysicsArticulationRootAPI"]
) {
    def PhysicsFixedJoint "AssemblerFixedJoint" {
        rel physics:body0 = </Parent/.../mount_link>
        rel physics:body1 = </Parent/.../Child/base_link>
        /* localPos / localRot from xacro */
    }
}
```

**Arms / EE** — `over "root_joint" ( active = false )` **only**. Do **not** `delete apiSchemas` ArticulationRoot on the arm/EE `root_joint` (that dropped child joints / `CreateJoint - no bodies`).

### EE ArtRoot placement (critical)

PhysX: **no nested ArticulationRoots**. One live root under the robot.

| Put ArtRoot on | Standalone | Nested under arm/humanoid |
|----------------|------------|---------------------------|
| `root_joint` (AG2F90 / Dex1) | OK | Mount `active=false` → child root gone; `AssemblerFixedJoint` merges Mimic DOFs into parent |
| gripper `*_base_link` RB (legacy) | OK | **Illegal nested root** if kept; if deleted without merge → Mimic “not part of an articulation” → tensors die → arms scatter |

New gripper assets: ArtRoot (+ NewtonArticulationRoot) on **`root_joint`**, base link = RB + mass only.
Mount weld: `body0` = parent **RigidBody** (wrist/link), not Xform-only `tcp`; `localPos0` = tcp offset in that RB.
Full traps / G1D Dex1: project skill **`fasim-ros2-control-launch` §2.1**.

---

## 3. Variants

### 3.1 Two-layer pattern

```text
Robot.usda          ← variantSets select LOCAL adapters
  payloads/
    Arm_Left/X5_Arm.usda   ← mount + FixedJoint + payload → shared X5.usda
    Wheel/...              ← adapter → components/omnia_150/
    Physics/{none,physics,physx,mujoco}.usda
    ROS/, Sensor/, Robot/
```

- Root variants point at **`payloads/…` adapters**, not directly at shared category assets.
- Adapter files own mount xforms and assembler joints; category assets stay reusable.

### 3.2 Register sets

Typical sets: `Physics`, `Wheel`/`Wheel2`/`Wheel3`, `AC_One_Base`, `Arm_Left`, `Arm_Right`, `ROS`, `Sensor`, `Robot`, plus nested `Side` / `EE` on arms/grippers.

```usda
prepend variantSets = ["Physics", "Wheel", "AC_One_Base", "Arm_Left", "Arm_Right", "ROS"]
```

**Physics before Side** on grippers/arms so `Physics=mujoco` can strip Side’s `PhysicsDriveAPI`.

### 3.2b EE option names = ros2 `type` keys (no generic 保底)

ros2_ws end-effector `type` / `left_type` / `right_type` (e.g. Galbot One/Charlie:
`hitbot` | `galbot_gripper` | `suction_cup` | `none`) are the source of truth.

| Allowed | Forbidden |
|---------|-----------|
| EE variant options named exactly like those keys: `hitbot`, `galbot_gripper`, … | Generic catch-all option `"gripper"` (or similar) that “covers” whatever default EE is mounted |
| Payload file names match the option: `hitbot.usda`, `galbot_gripper.usda` | One vague `gripper.usda` reused for different hardware families |
| `ROS` / emit `inputs:type` (and per-arm types) use the **same** strings | USD says `gripper` while launch/xacro says `hitbot` → silent mismatch |

**Banned mechanism:** naming the EE variant `gripper` as a 保底 alias so the asset “works” without committing to the ros2 type string. That hid Hitbot vs Galbot gripper and broke parity with `robot.xacro` / `gripper.xacro` / `ee_interfaces.xacro`. Galbot One Charlie/One arms were corrected to `hitbot` + `galbot_gripper` + `none`.

G1 `Arms_Default` still uses legacy `"gripper"` for Galbot gripper only — do **not** copy that pattern onto robots that expose multiple EE types in ros2.

### 3.3 Rename variant options safely

If you rename option `"base"` → `"omnia_150"` / `"AC_One_Base"`:

1. Update **every** env that selects that option (`env/empty.usda`, etc.).
2. Keep **prim path** names (`over "omnia_150"`, `over "AC_One_Base"`) consistent with payload `defaultPrim`.
3. Re-check nested Physics overs still target those prim names.

Mismatch → payloads never load → Physics propagation and OCS2 control look “broken”.

### 3.4 VariantSwitcher (Newton ↔ PhysX)

Isaac `omni.physics.isaacsimready` **VariantSwitcher** sets `Physics` on the **session layer**:

| Simulator | Physics variant |
|-----------|-----------------|
| PhysX | `physx` |
| Newton | `mujoco` |

Rules:

- Do **not** sticky `Physics=` on the edit/authoring layer of env files for prims you want auto-switched.
- Do **not** bake conflicting child `Physics=` on Chassis/arm/EE **mount** adapters (fights session clears).
- Parent **Physics payloads** push nested children (`over "Child" ( variants = { Physics = physx } )`). Arms like ARX X5/R5 often have **no authored Physics default** (VariantSwitcher); without the push, nested joints lack RigidBody → PhysX `CreateJoint - no bodies`.
- Same nested overs may live in the root `variantSet "Physics"` body:

```usda
variantSet "Physics" = {
    "physx" ( prepend payload = @./payloads/Physics/physx.usda@ ) {
        over "lift_link" {
            over "AC_One_Base" ( variants = { string Physics = "physx" } ) {
                /* … Arm_Left / Gripper_2025 Physics = physx … */
            }
        }
        over "wheel_1" {
            over "omnia_150" ( variants = { string Physics = "physx" } ) {}
        }
    }
    "mujoco" ( prepend payload = @./payloads/Physics/mujoco.usda@ ) { /* same with mujoco */ }
}
```

---

## 4. Physics layers

| File | Role |
|------|------|
| `physics.usda` | Shared mass, RB, joints, limits |
| `physx.usda` | `subLayers = [@./physics.usda@]` + DriveAPI, PhysxMimic, solver |
| `mujoco.usda` | `subLayers = [@./physics.usda@]` + strip Drive + MjcJoint/MjcActuator / Newton mimic |
| `none.usda` | No physics |

**Never** mix PhysX-only and MuJoCo-only params in one unchecked layer. **Never** edit `mujoco.usda` when fixing PhysX-only OCS2 bugs (and vice versa).

### 4.1 PhysX (OCS2 / ArticulationController)

- Position joints (arms, lift, **steer**): `drive:*:physics:type = "force"`, stiffness/damping/maxForce tuned.
- Continuous **wheels**: `type = "acceleration"`, `stiffness=0`, `targetVelocity`, PhysX `damping` ~ `1e5` (light chassis) or `1e6` (heavy wheeled humanoid / Zerith). **Not** `force` + high D on multi-wheel fight cases (Linkhou S2 / Ranger Mini). DiffDrive: official `DifferentialController` Graph (Tracer V2 / Woosh Ai2 / Zerith); `maxWheelSpeed=0`; passive casters **no DriveAPI**. Details: [reference.md](reference.md) § DiffDrive. **Do not** copy PhysX wheel damping into MuJoCo actuators.
- **Steer** (4WS): `force` position PD; start `D ≈ 0.2·K`. Soft K without `maxForce`/`maxJointVelocity` → late steer + lateral rock. Stiff Linkhou gains on Ranger Mini → overshoot. PhysX + MuJoCo `gainPrm`/`biasPrm`/`forceRange` must match. Details: [reference.md](reference.md) § 4WS / steer.
- Single parent articulation root; chassis child ArticulationRoot deleted on the prim that has it; arm/EE `root_joint` is `active=false` only.
- Grippers: see [reference.md](reference.md) § Gripper PhysX + OCS2.
- Side left/right: `robotJoints` must list **active** renamed joints (`left_gripper_joint`), not deactivated `gripper_joint`.

### 4.2 MuJoCo / Newton

- `delete` Drive/JointState APIs; block residual `drive:*` attrs (`= None`).
- Control via `MjcActuator` + `MjcJointAPI`; use `mjc:actuatorgravcomp` where needed.
- Mimic: `NewtonMimicAPI` / MJC mimic with URDF **multiplier** (often `+1`), independent of PhysX `gearing`.

---

## 5. OCS2 / ros2_control bridge

Typical stack:

- Isaac OmniGraph: `ROS2SubscribeJointState` → `IsaacArticulationController` on the **merged** articulation prim (parent root / chassis `base_link`).
- In-process CM: FaSim `ROS2ControlLaunch` (`OgnROS2ControlLaunch` + `emit_control`) — ArtRoot/`targetPrim`, synth URDF dedupe, ATM/VR frames: project skill **`fasim-ros2-control-launch`**.
- Publish `joint_states` via `IsaacReadJointState`.
- Host: `topic_based_ros2_control` + `ocs2_arm_controller` + `adaptive_gripper_controller` (or Isaac in-process CM via the node above).
- Nested chassis `cmd_vel` graphs: retarget + author `jointNames` — see [reference.md](reference.md) § Nested chassis ROS / DiffDrive.

Gripper AdaptiveGripperController:

| Command | Meaning | Force feedback |
|---------|---------|----------------|
| `0` | close | **ON** (`force_threshold`, often `0.5`) |
| `1` | open | OFF |

PhysX `maxForce` / projected joint effort must not exceed `force_threshold` during **free-space close**, or close aborts immediately while open still works. Details: [reference.md](reference.md).

---

## 6. Validation

Compose with `isaacsim/python.sh`: set `Physics=physx` and `mujoco`; print child Physics selections and gripper drive/mimic/`maxForce` property stacks (Physics layer must win over Side).

Play checklist:

- [ ] PhysX: arms track OCS2; grippers open **and** close; both fingers move (mimic)
- [ ] Newton: same with `Physics=mujoco`; no PhysX Drive left on actuated joints
- [ ] VariantSwitcher: Newton↔PhysX flips root + nested components
- [ ] Env variant selections match renamed options
- [ ] 4WS: steer tracks before wheels push; `vy`+yaw does not scrub
- [ ] Optical `Camera` under camera_link looks along +Z (Rx180). URDF rpy quat is row-vector transposed — see reference. `mid360` instance adds `rotateX:unitsResolve=90`
- [ ] Nested dexhand: parent self-col ON + NonDexHand + EE excludes (Piper Revo / Split Aloha)

---

## Additional resources

- [reference.md](reference.md) — gripper PhysX/OCS2, DiffDrive, 4WS cmd_vel, steer PD, nested chassis ROS, optical Camera, Piper Revo EE, USDA `delete …connect` parse trap, VariantSwitcher
- Project skill `fasim-ros2-control-launch` — in-process ROS2ControlLaunch, synth URDF, ATM/VR `target_manager.yaml`, G1/G1D ArtRoot/Assembler traps
- Project skill `fasim-urdf-isaac-import` — official `urdf_import.py` playbook (`visuals/`+`collisions/`, materials, Zerith DiffDrive/casters)
- Project notes: `Isaac-Intern-Folder/LunarBot/notes/URDF-to-USD-USDA.md`
- NVIDIA: [Asset Structure](https://docs.isaacsim.omniverse.nvidia.com/latest/robot_setup/asset_structure.html)
