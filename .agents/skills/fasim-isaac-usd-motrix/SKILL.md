---
name: fasim-isaac-usd-motrix
description: >-
  Imports an Isaac Sim USD/USDA scene or robot into FaSim-Motrix so MotrixRender
  runs it with the same physics the stage authored. Use when opening a FaSim
  room.usda or robot USDA in MotrixSim, when a rack, tube, wheel, floor, glass,
  or table looks wrong in MotrixRender, or when usd2msd drops opacity, fills
  holes, cooks a bounding-box floor, or leaves a wheeled base drifting. Fixes
  belong in the FaSim-Motrix loader. Do not edit the Isaac source USDA.
---

# Isaac USD → MotrixSim

Open the Isaac stage with `fasim-motrix run`. The loader prepares a cache and
then builds the Motrix model. Isaac Sim keeps using the original USDA.

**Loader:** `~/FaSim-Motrix` (`uv run fasim-motrix`).
**Worked scene:** Unitree G1D + Sinopec test-tube room
`FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/motion/G1D/env/room.usda`.

**Do not**
- Edit the Isaac USDA/USD to make Motrix happy. `prepare_usd` writes
  `~/.cache/motrixsim/fasim_prepared/` and leaves the source alone.
- Commit or push unless the user asks. FaSim-Motrix integration work goes on
  `feature/judge`, not `main`. Scene USDA edits, if the user really wants them,
  go on that scene's feature branch (Sinopec room: `feature/sinopec-test-tube-picking`
  in `fa-project-usd`).
- Launch a second `RenderApp` or a second Zenoh router while a Motrix window
  is open. The user restarts the window themselves.
- Disable caster collision, or add a second ground plane on top of the lab floor.

USD facts the importer does not preserve are in [reference.md](reference.md).

## Checklist

```
- [ ] 1. Run the stage with --usd. Leave --env unset so the profile env does not replace the file
- [ ] 2. Read the fasim log: collision remap, kinematic bodies, rack holes, tabletop seam, ground plane, transparent surfaces, idle hold
- [ ] 3. Match the visible fault to the table below. Add the fix in prepare_usd or build_model, not in the source USDA
- [ ] 4. Bump _PREPARE_CACHE_VERSION only when prepare_usd output changes. Build-time fixes apply on the next launch without a bump
- [ ] 5. Add a small USDA or MSD unit test next to the existing ones in tests/
- [ ] 6. Headless check, wheels held at 0: heading stays put, and a real wheel command still drives
- [ ] 7. User Ctrl+C and relaunches the same command. Confirm the new log line
```

## Where a fix goes

| Stage | File | When |
|-------|------|------|
| Prepared USD | `src/fasim_motrix/collisions.py`, `materials.py` (`clamp_shader_colors`) | Mesh, collision approximation, kinematic flag, shader color. Called from `prepare_usd`. Bump `_PREPARE_CACHE_VERSION` in `pipeline.py`. |
| Built model | `ground.py`, `materials.py` (`apply_preview_surface_transparency`, `reduce_shadow_acne`), `pipeline.py` `build_model` | Ground plane, glass, shadow bias, idle chassis. No cache bump. |
| Render loop | `session.py` | OIT stays on. Screen-space GI stays off. |
| Task poses | `sim_services.py` | `/get_entity_state`, `/get_prim_attribute`. |

`msd` getters often return copies. Write nested fields back (`body.free`, `geom.physics_material`, `world.assets.materials`) and read them again from `world.hierarchy` before trusting a test.

## Fault → fix

| What you see | Cause | Fix already in the loader |
|--------------|--------|---------------------------|
| Rack or prop vibrates, object flies out | Dynamic rigid body on a prop that should sit still | `settle_named_rigid_bodies` sets `kinematicEnabled` |
| Object rests on a hole plate instead of falling in | `convexHull` / default mesh fills holes. SDF does not collide with a convex hull. More CoACD hulls cannot represent a 16 mm hole | `open_rack_plate_holes` replaces the plate mesh collider with box rails. Keep scene `dt` at 0.005; thin boxes tunnel at 0.01 |
| Wheeled robot creeps with the wheels locked | Floor mesh cooked as `boundingCube`, top exactly at z=0 | `replace_bounding_box_floor`: one infinite plane, that mesh collider off |
| Robot slowly yaws / shakes while idle | Caster spheres slip under a free base | `steady_idle_chassis`: free-joint `friction_loss` 2, slide friction 3 on wheel cylinders and caster contacts. Casters stay colliding |
| Black flickering seam on a tabletop | Two coplanar faces that do not share the seam vertices | `seal_tabletop_seam` replaces them with one quad and rewrites face-varying normals and `primvars:st` indices |
| Glass is solid white | `UsdPreviewSurface` `inputs:opacity` is dropped; color alpha stays 1 | `apply_preview_surface_transparency`: blend, alpha = opacity, transmission = 1 − opacity, authored ior. OIT must stay enabled |
| Dark smear under objects, flickering with the lights | Unbiased shadow maps plus screen-space GI | `reduce_shadow_acne` (5 mm depth bias, shadow map 2048, SSGI off) |
| Render panics on a color | Shader color outside 0..1, or a string color walked character by character | `clamp_shader_colors` |
| Extra tire meshes shove the robot | Visual wheel/caster meshes also collide | `suppress_redundant_visual_collisions` |
| `--usd` opens the profile env instead | `--env` default overrides the file | `--env` default is `None` |

A new scene with the same symptom should extend the existing function (another name prefix, another plate name), not copy a second code path.

## Launch

```bash
cd ~/FaSim-Motrix
uv run fasim-motrix run --robot unitree_g1d --ros2-control --ros2-mode full_body \
  --usd "$HOME/FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/motion/G1D/env/room.usda"
```

Log lines that mean this scene's fixes ran:

```text
collision   open 5 hole(s) on .../UpperPlate
visual      tabletop seam closed on .../Tabletop
ground      bounding-box floor disabled (1)
visual      transparent preview surfaces: 3
chassis     idle hold on /World/G1D/base_link
```

Warnings that are not this scene's fault: thread priority, `ResourceManager has already loaded a urdf`, default `inputCost.R`, `HEAD_TRACKING` disabled, and the unsupported-USD count (drive acceleration, restOffset, maxJointVelocity, enableCCD, `MI_Clock`, `OmniPBR_Opacity`).
