# Motrix USD contract

`msd.from_file` reads the default-time stage. FaSim-Motrix `prepare_usd` flattens a cache first. Build-time edits in `build_model` run after that and are not stored in the cache.

## Collision

| Authored approximation | What Motrix cooks |
|------------------------|-------------------|
| `none`, `convexHull` | One convex hull. Holes are filled. |
| `convexDecomposition` | CoACD. Convex pieces still cannot represent a hole smaller than the part. |
| `sdf` | Collides with SDF and primitive shapes only, not with a convex hull. |
| `boundingCube` / `boundingBox` | A box from the mesh bounds. A floor whose top is z=0 becomes a sliding surface for locked wheels. |

`fix_unsupported_mesh_collisions` remaps SDF mesh colliders to `convexDecomposition` when they would otherwise miss convex objects.

PhysX `maxConvexHulls` on a mesh is a hint. If some decomposed meshes have a hint and others do not, the scene cap is `max(authored, 64)` and the threshold is 0.08. A finger mesh authored at 3 must not raise every unhinted mesh. If every mesh is hinted, honor the hints. If none are hinted, stay at 24. Rack holes are not fixed by raising this cap.

Hard contacts with `erp` 0 are patched to 0.2. Wheel and caster contacts use the impedance model, so that patch does not touch them.

## Rigid bodies and joints

- A kinematic rigid body is a static link with no free joint. Props that should not fall or shake (tube racks) are marked kinematic. The object that must move (the tube) stays dynamic.
- Drive wheels authored as force drives are converted to velocity servos (`wheel_velocity_gain`, G1D gain 50). A zero `cmd_vel` holds wheel speed at 0.
- The mobile base is a `FreeJoint` on `base_link`. `friction_loss` is one float for all 6 DoF. Caster swivel and wheel joints live on `link.joints`, not `link.joint`.
- Caster spheres that sit a fraction of a millimeter above the plane still contact after a tiny sink. Removing their collision makes the idle yaw much worse.
- Idle hold that kept G1D facing the table: free-joint `friction_loss` 2 and slide friction 3 on geoms whose names contain `caster` or end with `/cylinder`. A 2 rad/s command on both wheels still drove about 20 cm in 2 s.

## Materials and render

- `UsdPreviewSurface.inputs:opacity` does not survive import. The material comes in opaque, alpha 1, transmission 0, ior 1. Glass authored at opacity 0.18 therefore looks like solid white.
- Restore: `alpha_mode = blend`, `color[3] = opacity`, `transmission = 1 - opacity`, `ior` from the shader (borosilicate 1.47). Match `world.assets.materials` key `.#` + shader path.
- Opacity at or above 0.98 stays opaque (cap, printed marks).
- `RenderSettings` must keep `enable_oit` true or blend mode does not composite. `enable_ssgi` stays false. `quality()` turns SSGI on, so do not pass `quality()` straight to `render.launch`.
- Unbiased shadow-casting lights get `shadow_depth_bias` 0.005 and `shadow_normal_bias` 1.0. Directional shadow map at least 2048.
- Colors must be in 0..1. Skip `str` / `bytes` shader inputs; iterating them walks characters and then panics.

## Mesh rendering

A tabletop split into two coplanar faces that share only a few indices flickers along the seam in every camera. The wood texture is fine. Replace the top faces with one quad through the existing corner vertices. If `primvars:st` indices equal `faceVertexIndices`, rewrite them with the new corners. If normals are one-per-corner, rewrite those too, including when the interpolation token was not authored as `faceVarying`.

## What import ignores

Cameras are attached by FaSim-Motrix, not by the USD importer. Animation, `MI_Clock`, and `OmniPBR_Opacity` shaders are unsupported. A drive authored as `acceleration`, `physxCollision:restOffset`, `physxJoint:maxJointVelocity`, and `enableCCD` are ignored. Those warnings are expected.

## Pose services

`/get_entity_state` matches a USD prim path to a physics link pose (xyz + xyzw, frame `world`). `result.result == 1` is success. `/get_prim_attribute` reads authored USD attributes. `xformOp:orient` is authored wxyz; the task composer converts it to xyzw. Do not serve these by starting a second simulator.
