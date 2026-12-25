"""OmniGraph node: bridge USD IsaacSurfaceGripper prims to ROS 2 suction_controller topics.

Supports both PhysX (native ``isaacsim.robot.surface_gripper``) and Newton / MuJoCo Warp
(GPU Warp BVH raycast + dedicated non-kinematic ``MjcEqualityWeldAPI`` dynamic slots).
"""

from __future__ import annotations

import atexit
import json
import math
import re
import time
from typing import Any

_TOKEN_SPLIT_RE = re.compile(r"[^a-z0-9]+")
_STATUS_HEARTBEAT_S = 0.1
_MAX_SPIN_PER_TICK = 4


def normalize_namespace(namespace: str) -> str:
    """Normalize a ROS 2 namespace string (strip leading/trailing slashes)."""
    return (namespace or "").strip().strip("/")


def classify_suction_side(prim_path: str, root_path: str) -> str:
    """Classify an IsaacSurfaceGripper prim as ``left``, ``right``, or ``single``.

    Inspects path segments relative to ``root_path`` (or full path when not
    nested under ``root_path``) by splitting segment names on non-alphanumeric
    separators so ``Left_Arm``, ``Arm_Left``, ``M6_CCS_left``, ``left_suction``
    match ``left`` without matching substrings inside unrelated words.
    """
    norm_prim = (prim_path or "").rstrip("/")
    norm_root = (root_path or "").rstrip("/")
    if norm_root and (
        norm_prim == norm_root or norm_prim.startswith(norm_root + "/")
    ):
        rel = norm_prim[len(norm_root) :].lstrip("/")
    else:
        rel = norm_prim.lstrip("/")

    for segment in rel.split("/"):
        tokens = {tok for tok in _TOKEN_SPLIT_RE.split(segment.lower()) if tok}
        has_left = "left" in tokens
        has_right = "right" in tokens
        if has_left and not has_right:
            return "left"
        if has_right and not has_left:
            return "right"
    return "single"


def group_grippers_by_side(
    paths: list[str],
    root_path: str,
    left_name: str = "left_suction_controller",
    right_name: str = "right_suction_controller",
    single_name: str = "suction_controller",
) -> dict[str, list[str]]:
    """Group discovered IsaacSurfaceGripper paths by ROS controller prefix."""
    side_to_ctrl = {
        "left": (left_name or "left_suction_controller").strip().strip("/"),
        "right": (right_name or "right_suction_controller").strip().strip("/"),
        "single": (single_name or "suction_controller").strip().strip("/"),
    }
    grouped: dict[str, list[str]] = {}
    for path in sorted(set(paths)):
        side = classify_suction_side(path, root_path)
        ctrl = side_to_ctrl[side]
        grouped.setdefault(ctrl, []).append(path)
    return grouped


def controller_topic(controller_name: str, suffix: str) -> str:
    """Build a relative ROS topic ``<controller>/<suffix>`` for a namespaced node."""
    ctrl = (controller_name or "").strip().strip("/")
    sfx = (suffix or "").strip().lstrip("/")
    if not ctrl:
        return sfx
    return f"{ctrl}/{sfx}"


def _resolve_target_prim_path(db: Any) -> str:
    targets = db.inputs.targetPrim
    if not targets:
        return ""
    return str(targets[0]).rstrip("/")


# ---------------------------------------------------------------------------
# Quaternion & MuJoCo Warp equality weld math (pure-Python / NumPy friendly)
# ---------------------------------------------------------------------------


def _qconj(q: tuple[float, float, float, float] | list[float]) -> tuple[float, float, float, float]:
    return (float(q[0]), -float(q[1]), -float(q[2]), -float(q[3]))


def _qmul(
    a: tuple[float, float, float, float] | list[float],
    b: tuple[float, float, float, float] | list[float],
) -> tuple[float, float, float, float]:
    w1, x1, y1, z1 = float(a[0]), float(a[1]), float(a[2]), float(a[3])
    w2, x2, y2, z2 = float(b[0]), float(b[1]), float(b[2]), float(b[3])
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def _qnorm(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if n < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def _qrot(
    q: tuple[float, float, float, float] | list[float],
    v: tuple[float, float, float] | list[float],
) -> tuple[float, float, float]:
    qv = (0.0, float(v[0]), float(v[1]), float(v[2]))
    r = _qmul(_qmul(q, qv), _qconj(q))
    return (r[1], r[2], r[3])


def compute_mjwarp_weld_eq_data(
    p_part: tuple[float, float, float] | list[float],
    q_part: tuple[float, float, float, float] | list[float],
    p_gripper: tuple[float, float, float] | list[float],
    q_gripper: tuple[float, float, float, float] | list[float],
    torquescale: float = 1.0,
) -> list[float]:
    """Compute MuJoCo Warp ``eq_data`` (12 floats) welding ``body1=part`` to ``body2=gripper``.

    Matches ``mujoco_warp._src.constraint._equality_weld``:
    - ``anchor1 = data[0:3]`` is applied in ``body2`` (gripper) local frame
    - ``anchor2 = data[3:6]`` is applied in ``body1`` (part) local frame
    - ``relpose = data[6:10]`` satisfies ``xquat1 * relpose == xquat2`` (``[w, x, y, z]``)
    - ``torquescale = data[10]``
    """
    dp = (
        float(p_part[0]) - float(p_gripper[0]),
        float(p_part[1]) - float(p_gripper[1]),
        float(p_part[2]) - float(p_gripper[2]),
    )
    anchor1 = _qrot(_qconj(q_gripper), dp)
    relpose = _qnorm(_qmul(_qconj(q_part), q_gripper))
    return [
        anchor1[0],
        anchor1[1],
        anchor1[2],
        0.0,
        0.0,
        0.0,
        relpose[0],
        relpose[1],
        relpose[2],
        relpose[3],
        float(torquescale),
        0.0,
    ]


def _normalize_mj_name(prim_path: str) -> str:
    return (prim_path or "").replace("/", "_")


def _is_newton_engine_active() -> bool:
    """Return True when the active Isaac Sim physics engine is Newton."""
    try:
        from isaacsim.core.simulation_manager import SimulationManager

        engine = str(SimulationManager.get_physics_sim_engine() or "").strip().lower()
        if engine == "newton":
            return True
        if engine == "physx":
            return False
    except Exception:
        pass
    try:
        import omni.kit.app

        ext_mgr = omni.kit.app.get_app().get_extension_manager()
        if ext_mgr.is_extension_enabled("isaacsim.physics.newton"):
            import isaacsim.physics.newton.impl.extension as newton_ext

            if newton_ext.acquire_stage() is not None:
                return True
    except Exception:
        pass
    return False


# ---------------------------------------------------------------------------
# Newton (MuJoCo Warp) Surface Gripper Backend
# ---------------------------------------------------------------------------


class _NewtonRaycastModelView:
    """Mask out non-colliding visuals and robot-self shapes during suction raycasting."""

    def __init__(self, model: Any, excluded_body_ids: set[int]) -> None:
        import newton
        import numpy as np
        import warp as wp

        self._model = model
        self.shape_type = model.shape_type
        if model.shape_count > 0:
            shape_type = model.shape_type.numpy().copy()
            shape_flags = model.shape_flags.numpy()
            shape_body = model.shape_body.numpy()
            colliding = (shape_flags & int(newton.ShapeFlags.COLLIDE_SHAPES)) != 0
            if excluded_body_ids:
                excl = np.isin(shape_body, list(excluded_body_ids))
                valid = colliding & (~excl)
            else:
                valid = colliding
            shape_type[~valid] = int(newton.GeoType.NONE)
            self.shape_type = wp.array(
                shape_type, dtype=model.shape_type.dtype, device=model.device
            )

    def __getattr__(self, name: str) -> Any:
        return getattr(self._model, name)


class _NewtonSurfaceGripperBackend:
    """PhysX-compatible SurfaceGripper interface backed by Newton Warp raycast + MuJoCo Warp weld."""

    STATUS_OPEN = "Open"
    STATUS_CLOSING = "Closing"
    STATUS_CLOSED = "Closed"

    _SOLREF = (0.004, 1.0)
    _SOLIMP = (0.95, 0.99, 0.001, 0.5, 2.0)

    def __init__(self, gripper_paths: list[str], root_path: str) -> None:
        self._gripper_paths = list(gripper_paths)
        self._root_path = (root_path or "").rstrip("/")
        self._bound = False
        self._nstage: Any = None
        self._raycast_model: Any = None
        self._mj_body_names: list[str] = []
        self._mj_name_to_id: dict[str, int] = {}
        self._newton_body_to_mj: dict[int, int] = {}
        self._free_mj_bodies: set[int] = set()
        self._grippers: dict[str, dict[str, Any]] = {}
        self._status: dict[str, str] = {p: self.STATUS_OPEN for p in gripper_paths}
        self._gripped_objects: dict[str, list[str]] = {p: [] for p in gripper_paths}
        self._closing_deadline: dict[str, float] = {}
        self._write_to_usd = False

    def set_write_to_usd(self, enabled: bool) -> None:
        self._write_to_usd = bool(enabled)

    def _ensure_bound(self) -> bool:
        import carb
        import numpy as np
        import omni.usd
        from pxr import Gf, Usd, UsdGeom

        import isaacsim.physics.newton.impl.extension as newton_ext

        nstage = newton_ext.acquire_stage()
        if nstage is None or getattr(nstage, "model", None) is None or getattr(nstage, "solver", None) is None:
            return False
        solver = nstage.solver
        if getattr(solver, "mjw_model", None) is None or getattr(solver, "mjw_data", None) is None:
            return False
        if self._bound and self._nstage is nstage:
            return True

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return False

        model = nstage.model
        mj_model = solver.mj_model
        mjw_m = solver.mjw_model
        mjw_d = solver.mjw_data

        mj_names = [mj_model.body(i).name for i in range(mj_model.nbody)]
        mj_name_to_id = {name: i for i, name in enumerate(mj_names)}

        # Map Newton body index -> MuJoCo body index via label matching
        newton_labels = list(model.body_label)
        newton_body_to_mj: dict[int, int] = {}
        for nb_idx, lbl in enumerate(newton_labels):
            norm = _normalize_mj_name(lbl)
            if norm in mj_name_to_id:
                newton_body_to_mj[nb_idx] = mj_name_to_id[norm]
            elif lbl in mj_name_to_id:
                newton_body_to_mj[nb_idx] = mj_name_to_id[lbl]

        # Identify dynamic free bodies (valid suction targets; excludes static world & robot joints)
        free_mj_bodies: set[int] = set()
        for b_id in range(1, mj_model.nbody):
            jnum = int(mj_model.body_jntnum[b_id])
            jadr = int(mj_model.body_jntadr[b_id])
            if jnum == 1 and int(mj_model.jnt_type[jadr]) == 0:  # mjJNT_FREE == 0
                free_mj_bodies.add(b_id)

        # Exclude robot's own bodies (and placeholder dummy bodies) from raycast hits
        excluded_newton_bodies: set[int] = set()
        root_prefix = self._root_path + "/" if self._root_path else ""
        for nb_idx, lbl in enumerate(newton_labels):
            if (root_prefix and (lbl == self._root_path or lbl.startswith(root_prefix))) or (
                "sg_d6_body1" in lbl
            ):
                excluded_newton_bodies.add(nb_idx)
                mj_id = newton_body_to_mj.get(nb_idx)
                if mj_id is not None:
                    free_mj_bodies.discard(mj_id)

        kin_eqs: set[int] = set()
        if getattr(solver, "_kinematic_weld_eq_np", None) is not None:
            kin_eqs = {int(x) for x in solver._kinematic_weld_eq_np.tolist()}

        eq_obj1_np = mjw_m.eq_obj1id.numpy()
        eq_obj2_np = mjw_m.eq_obj2id.numpy()
        eq_act_np = mjw_d.eq_active.numpy().copy()
        used_eqs: set[int] = set()

        xc = UsdGeom.XformCache(Usd.TimeCode.Default())

        def _mat4(prim: Any) -> Any:
            m = xc.GetLocalToWorldTransform(prim)
            # USD row-vector -> column-vector 4x4
            return np.array([[m[r][c] for c in range(4)] for r in range(4)], dtype=np.float64).T

        def _resolve_mj_body_for_prim(prim_path: str) -> tuple[int | None, str]:
            cur = prim_path.rstrip("/")
            while cur and cur != "/":
                norm = _normalize_mj_name(cur)
                if norm in mj_name_to_id:
                    return mj_name_to_id[norm], cur
                cur = cur.rsplit("/", 1)[0]
            return None, ""

        grippers: dict[str, dict[str, Any]] = {}
        deactivated_any = False

        for sg_path in self._gripper_paths:
            sg_prim = stage.GetPrimAtPath(sg_path)
            if not sg_prim or not sg_prim.IsValid():
                continue

            max_dist = float(sg_prim.GetAttribute("isaac:maxGripDistance").Get() or 0.08)
            retry_interval = float(sg_prim.GetAttribute("isaac:retryInterval").Get() or 3.0)
            att_rel = sg_prim.GetRelationship("isaac:attachmentPoints")
            att_targets = [str(t) for t in (att_rel.GetTargets() if att_rel else [])]

            grip_mj_id: int | None = None
            grip_mj_prim_path = ""
            dummy_mj_id: int | None = None
            tips_in_mj_body: list[tuple[tuple[float, float, float], tuple[float, float, float], float]] = []

            for att_path in att_targets:
                ap = stage.GetPrimAtPath(att_path)
                if not ap or not ap.IsValid():
                    continue
                b0_rel = ap.GetRelationship("physics:body0")
                b1_rel = ap.GetRelationship("physics:body1")
                b0_targets = b0_rel.GetTargets() if b0_rel else []
                b1_targets = b1_rel.GetTargets() if b1_rel else []
                if not b0_targets:
                    continue
                b0_path = str(b0_targets[0])
                if grip_mj_id is None:
                    grip_mj_id, grip_mj_prim_path = _resolve_mj_body_for_prim(b0_path)
                if dummy_mj_id is None and b1_targets:
                    dummy_mj_id, _ = _resolve_mj_body_for_prim(str(b1_targets[0]))

                if grip_mj_id is None:
                    continue

                b0_prim = stage.GetPrimAtPath(b0_path)
                mj_prim = stage.GetPrimAtPath(grip_mj_prim_path)
                T_mj_to_b0 = np.linalg.inv(_mat4(mj_prim)) @ _mat4(b0_prim)

                lp0 = ap.GetAttribute("physics:localPos0").Get() or Gf.Vec3f(0, 0, 0)
                lr0 = ap.GetAttribute("physics:localRot0").Get() or Gf.Quatf(1, 0, 0, 0)
                fwd_tok = str(ap.GetAttribute("isaac:forwardAxis").Get() or "Z").upper()
                clearance = float(ap.GetAttribute("isaac:clearanceOffset").Get() or 0.003)

                im = lr0.GetImaginary()
                q_l0 = (float(lr0.GetReal()), float(im[0]), float(im[1]), float(im[2]))
                axis_vec = {"X": (1.0, 0.0, 0.0), "Y": (0.0, 1.0, 0.0), "Z": (0.0, 0.0, 1.0)}.get(
                    fwd_tok, (0.0, 0.0, 1.0)
                )
                dir_in_b0 = _qrot(q_l0, axis_vec)
                pos_in_b0 = np.array([float(lp0[0]), float(lp0[1]), float(lp0[2]), 1.0], dtype=np.float64)
                pos_in_mj = (T_mj_to_b0 @ pos_in_b0)[:3]
                dir_in_mj = T_mj_to_b0[:3, :3] @ np.array(dir_in_b0, dtype=np.float64)
                dn = float(np.linalg.norm(dir_in_mj))
                if dn > 1e-9:
                    dir_in_mj = dir_in_mj / dn
                tips_in_mj_body.append(
                    (
                        (float(pos_in_mj[0]), float(pos_in_mj[1]), float(pos_in_mj[2])),
                        (float(dir_in_mj[0]), float(dir_in_mj[1]), float(dir_in_mj[2])),
                        clearance,
                    )
                )

            # Locate dedicated non-kinematic weld equality slot for this gripper
            eq_idx: int | None = None
            if dummy_mj_id is None:
                # Fallback: sibling sg_d6_body1
                sib_dummy = sg_path.rsplit("/", 1)[0] + "/sg_d6_body1"
                dummy_mj_id, _ = _resolve_mj_body_for_prim(sib_dummy)

            for i in range(int(mjw_m.neq)):
                if i in kin_eqs or i in used_eqs:
                    continue
                o1, o2 = int(eq_obj1_np[i]), int(eq_obj2_np[i])
                if dummy_mj_id is not None and (o1 == dummy_mj_id or o2 == dummy_mj_id):
                    eq_idx = i
                    break
            if eq_idx is None and grip_mj_id is not None:
                for i in range(int(mjw_m.neq)):
                    if i in kin_eqs or i in used_eqs:
                        continue
                    o1, o2 = int(eq_obj1_np[i]), int(eq_obj2_np[i])
                    if o1 == grip_mj_id or o2 == grip_mj_id:
                        eq_idx = i
                        break

            if grip_mj_id is None or eq_idx is None or not tips_in_mj_body:
                carb.log_warn(
                    f"SurfaceGripperBridge[Newton]: could not bind {sg_path} "
                    f"(grip_mj_id={grip_mj_id}, dummy_mj_id={dummy_mj_id}, eq_idx={eq_idx}, tips={len(tips_in_mj_body)})"
                )
                continue

            used_eqs.add(eq_idx)
            if bool(eq_act_np[0, eq_idx]):
                eq_act_np[0, eq_idx] = False
                deactivated_any = True

            grippers[sg_path] = {
                "grip_mj_id": grip_mj_id,
                "dummy_mj_id": dummy_mj_id,
                "eq_idx": eq_idx,
                "tips": tips_in_mj_body,
                "max_dist": max_dist,
                "retry_interval": retry_interval,
            }
            carb.log_info(
                f"SurfaceGripperBridge[Newton]: bound {sg_path} -> "
                f"mj_body={mj_names[grip_mj_id]}({grip_mj_id}), eq_idx={eq_idx}, "
                f"tips={len(tips_in_mj_body)}, max_dist={max_dist:.3f}m"
            )

        if deactivated_any:
            mjw_d.eq_active.assign(eq_act_np)

        self._nstage = nstage
        try:
            import newton

            need_mask = int(newton.ShapeFlags.COLLIDE_SHAPES)
            cur_mask = int(getattr(model, "_bvh_shape_flags_mask", 0))
            if (cur_mask & need_mask) == 0 and hasattr(model, "bvh_build_shapes") and getattr(nstage, "state_0", None) is not None:
                model.bvh_build_shapes(
                    nstage.state_0,
                    shape_flags=newton.ShapeFlags.VISIBLE | newton.ShapeFlags.COLLIDE_SHAPES,
                )
        except Exception as exc:
            carb.log_warn(f"SurfaceGripperBridge[Newton]: bvh_build_shapes(COLLIDE_SHAPES) failed: {exc}")
        self._raycast_model = _NewtonRaycastModelView(model, excluded_newton_bodies)
        self._mj_body_names = mj_names
        self._mj_name_to_id = mj_name_to_id
        self._newton_body_to_mj = newton_body_to_mj
        self._free_mj_bodies = free_mj_bodies
        self._grippers = grippers
        self._bound = True
        return True

    def _sync_usd_status(self, path: str) -> None:
        if not self._write_to_usd:
            return
        try:
            import omni.usd

            stage = omni.usd.get_context().get_stage()
            if stage is None:
                return
            prim = stage.GetPrimAtPath(path)
            if not prim or not prim.IsValid():
                return
            st_attr = prim.GetAttribute("isaac:status")
            if st_attr:
                st_attr.Set(self._status.get(path, self.STATUS_OPEN))
            rel = prim.GetRelationship("isaac:grippedObjects")
            if rel:
                objs = self._gripped_objects.get(path, [])
                rel.SetTargets(objs)
        except Exception:
            pass

    def _try_attach(self, path: str) -> bool:
        import carb
        import numpy as np
        import warp as wp
        from newton._src.geometry.raycast import intersect_ray

        if not self._ensure_bound():
            return False
        info = self._grippers.get(path)
        if info is None:
            return False

        nstage = self._nstage
        model = nstage.model
        mjw_m = nstage.solver.mjw_model
        mjw_d = nstage.solver.mjw_data

        grip_mj_id = info["grip_mj_id"]
        eq_idx = info["eq_idx"]
        tips = info["tips"]
        max_dist = info["max_dist"]

        xpos = mjw_d.xpos.numpy()[0]
        xquat = mjw_d.xquat.numpy()[0]
        p_grip = tuple(float(v) for v in xpos[grip_mj_id])
        q_grip = tuple(float(v) for v in xquat[grip_mj_id])

        # Refit shape BVH to current state so moving dynamic parts are raycast accurately
        model.bvh_refit_shapes(nstage.state_0)

        origins = []
        dirs = []
        pullbacks = []
        for local_pos, local_dir, clearance in tips:
            w_dir = _qrot(q_grip, local_dir)
            w_pos_rel = _qrot(q_grip, local_pos)
            # Start ray slightly behind tip (-pullback) to catch parts already touching or
            # slightly compressed into the pad, while robot-self shapes remain masked out.
            pullback = max(float(clearance), 0.015)
            w_orig = (
                p_grip[0] + w_pos_rel[0] - w_dir[0] * pullback,
                p_grip[1] + w_pos_rel[1] - w_dir[1] * pullback,
                p_grip[2] + w_pos_rel[2] - w_dir[2] * pullback,
            )
            origins.append(w_orig)
            dirs.append(w_dir)
            pullbacks.append(pullback)

        n_rays = len(origins)
        dev = model.device
        out_dist = wp.empty(n_rays, dtype=float, device=dev)
        out_shape = wp.empty(n_rays, dtype=wp.int32, device=dev)
        intersect_ray(
            self._raycast_model,
            ray_origins=wp.array(np.asarray(origins, dtype=np.float32), dtype=wp.vec3, device=dev),
            ray_directions=wp.array(np.asarray(dirs, dtype=np.float32), dtype=wp.vec3, device=dev),
            ray_worlds=wp.zeros(n_rays, dtype=wp.int32, device=dev),
            out_dist=out_dist,
            out_shape_id=out_shape,
        )

        dists = out_dist.numpy()
        shapes = out_shape.numpy()
        shape_body = model.shape_body.numpy()

        # Select closest valid dynamic free rigid body within maxGripDistance + pullback
        best_target: tuple[float, int, str] | None = None
        for r_i in range(n_rays):
            d = float(dists[r_i])
            s_id = int(shapes[r_i])
            pullback = pullbacks[r_i]
            if s_id < 0 or d < 0.0 or d > (max_dist + pullback):
                continue
            nb_id = int(shape_body[s_id])
            if nb_id < 0:
                continue
            mj_id = self._newton_body_to_mj.get(nb_id)
            if mj_id is None or mj_id not in self._free_mj_bodies:
                continue
            lbl = str(model.body_label[nb_id])
            eff_d = max(0.0, d - pullback)
            if best_target is None or eff_d < best_target[0]:
                best_target = (eff_d, mj_id, lbl)

        if best_target is None:
            return False

        hit_d, target_mj_id, target_label = best_target
        p_part = tuple(float(v) for v in xpos[target_mj_id])
        q_part = tuple(float(v) for v in xquat[target_mj_id])

        eq_obj1 = mjw_m.eq_obj1id.numpy().copy()
        eq_obj2 = mjw_m.eq_obj2id.numpy().copy()
        eq_obj1[eq_idx] = target_mj_id
        eq_obj2[eq_idx] = grip_mj_id
        mjw_m.eq_obj1id.assign(eq_obj1)
        mjw_m.eq_obj2id.assign(eq_obj2)

        eq_data = mjw_m.eq_data.numpy().copy()
        eq_data[0, eq_idx, :] = compute_mjwarp_weld_eq_data(
            p_part, q_part, p_grip, q_grip, torquescale=1.0
        )
        mjw_m.eq_data.assign(eq_data)

        eq_solref = mjw_m.eq_solref.numpy().copy()
        eq_solref[0, eq_idx, :] = self._SOLREF
        mjw_m.eq_solref.assign(eq_solref)

        eq_solimp = mjw_m.eq_solimp.numpy().copy()
        eq_solimp[0, eq_idx, :] = self._SOLIMP
        mjw_m.eq_solimp.assign(eq_solimp)

        eq_act = mjw_d.eq_active.numpy().copy()
        eq_act[0, eq_idx] = True
        mjw_d.eq_active.assign(eq_act)

        self._status[path] = self.STATUS_CLOSED
        self._gripped_objects[path] = [target_label]
        self._closing_deadline.pop(path, None)
        self._sync_usd_status(path)
        carb.log_info(
            f"SurfaceGripperBridge[Newton]: CLOSED {path} -> {target_label} "
            f"(mj_id={target_mj_id}, dist={hit_d*1000:.1f}mm, eq_idx={eq_idx})"
        )
        return True

    def close_gripper(self, path: str) -> None:
        if self._status.get(path) == self.STATUS_CLOSED:
            return
        if self._try_attach(path):
            return
        info = self._grippers.get(path)
        retry = float(info["retry_interval"]) if info is not None else 3.0
        if retry > 0.0:
            self._status[path] = self.STATUS_CLOSING
            self._closing_deadline[path] = time.monotonic() + retry
            self._sync_usd_status(path)

    def open_gripper(self, path: str) -> None:
        self._closing_deadline.pop(path, None)
        if self._bound and self._nstage is not None:
            info = self._grippers.get(path)
            if info is not None:
                try:
                    mjw_d = self._nstage.solver.mjw_data
                    eq_idx = info["eq_idx"]
                    eq_act = mjw_d.eq_active.numpy().copy()
                    if bool(eq_act[0, eq_idx]):
                        eq_act[0, eq_idx] = False
                        mjw_d.eq_active.assign(eq_act)
                except Exception:
                    pass
        self._status[path] = self.STATUS_OPEN
        self._gripped_objects[path] = []
        self._sync_usd_status(path)

    def tick(self) -> None:
        """Bind lazily on first Newton physics step and advance any pending close retries."""
        if not self._ensure_bound():
            return
        if not self._closing_deadline:
            return
        now = time.monotonic()
        for path in list(self._closing_deadline):
            if self._try_attach(path):
                continue
            if now >= self._closing_deadline.get(path, 0.0):
                self._closing_deadline.pop(path, None)
                self._status[path] = self.STATUS_OPEN
                self._sync_usd_status(path)

    def get_gripper_status(self, path: str) -> str:
        return self._status.get(path, self.STATUS_OPEN)

    def get_gripped_objects(self, path: str) -> list[str]:
        return list(self._gripped_objects.get(path, []))


# ---------------------------------------------------------------------------
# OmniGraph node state & implementation
# ---------------------------------------------------------------------------


class OgnSurfaceGripperBridgeInternalState:
    """Per-node-instance runtime state for SurfaceGripperBridge."""

    def __init__(self) -> None:
        self.initialized = False
        self.active = False
        self.groups: dict[str, list[str]] = {}
        self.pending_cmds: dict[str, int] = {}
        self.last_status: dict[str, tuple[bool, str]] = {}
        self.last_pub_time: dict[str, float] = {}
        self._context: Any = None
        self._node: Any = None
        self._executor: Any = None
        self._subs: list[Any] = []
        self._pubs: dict[str, tuple[Any, Any]] = {}
        self._sg_iface: Any = None
        self._closed_status: Any = None
        self._backend_kind: str = "physx"
        self._timeline_sub: Any = None
        self._needs_reconfigure = False
        atexit.register(self.cleanup)

    def ensure_timeline_subscription(self) -> None:
        if self._timeline_sub is not None:
            return
        import carb
        import omni.timeline

        timeline = omni.timeline.get_timeline_interface()
        if timeline is None:
            carb.log_warn("SurfaceGripperBridge: omni.timeline unavailable")
            return
        stream = timeline.get_timeline_event_stream()
        if stream is None:
            carb.log_warn("SurfaceGripperBridge: timeline event stream unavailable")
            return
        self._timeline_sub = stream.create_subscription_to_pop_by_type(
            int(omni.timeline.TimelineEventType.STOP),
            self._on_stop,
        )

    def _on_stop(self, _event: Any) -> None:
        self.cleanup()
        self._needs_reconfigure = True

    def _discover_surface_grippers(self, root_path: str) -> list[str]:
        import omni.usd
        from pxr import Usd

        stage = omni.usd.get_context().get_stage()
        if stage is None or not root_path:
            return []
        root = stage.GetPrimAtPath(root_path)
        if not root or not root.IsValid():
            return []
        found: list[str] = []
        for prim in Usd.PrimRange(root):
            if prim.GetTypeName() == "IsaacSurfaceGripper" and prim.IsActive():
                found.append(str(prim.GetPath()))
        return sorted(found)

    def setup(
        self,
        *,
        root_path: str,
        namespace: str,
        left_name: str,
        right_name: str,
        single_name: str,
        publish_status: bool,
    ) -> list[str]:
        import carb

        self.cleanup()
        paths = self._discover_surface_grippers(root_path)
        if not paths:
            self.initialized = True
            self.active = False
            carb.log_info(
                f"SurfaceGripperBridge: no active IsaacSurfaceGripper under {root_path!r}; idle"
            )
            return []

        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import Bool, Int32, String

        if _is_newton_engine_active():
            sg_iface: Any = _NewtonSurfaceGripperBackend(paths, root_path)
            sg_iface.set_write_to_usd(True)
            closed_status: Any = _NewtonSurfaceGripperBackend.STATUS_CLOSED
            backend_kind = "newton"
        else:
            from isaacsim.robot.surface_gripper.bindings._surface_gripper import (
                GripperStatus,
                acquire_surface_gripper_interface,
            )

            sg_iface = acquire_surface_gripper_interface()
            sg_iface.set_write_to_usd(True)
            closed_status = GripperStatus.Closed
            backend_kind = "physx"

        groups = group_grippers_by_side(
            paths,
            root_path,
            left_name=left_name,
            right_name=right_name,
            single_name=single_name,
        )

        ns = normalize_namespace(namespace)
        context = rclpy.Context()
        rclpy.init(context=context, args=None)
        node = rclpy.create_node(
            "fasim_surface_gripper_bridge",
            context=context,
            namespace=ns or "",
        )
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)

        subs: list[Any] = []
        pubs: dict[str, tuple[Any, Any]] = {}
        for ctrl_name in sorted(groups):
            cmd_topic = controller_topic(ctrl_name, "target_command")

            def _make_cb(name: str):
                def _cb(msg: Int32) -> None:
                    val = int(msg.data)
                    if val not in (0, 1):
                        carb.log_warn(
                            f"SurfaceGripperBridge: ignoring invalid target_command={val} on {name}"
                        )
                        return
                    self.pending_cmds[name] = val

                return _cb

            subs.append(node.create_subscription(Int32, cmd_topic, _make_cb(ctrl_name), 10))
            if publish_status:
                pub_gripped = node.create_publisher(
                    Bool, controller_topic(ctrl_name, "is_gripped"), 10
                )
                pub_objs = node.create_publisher(
                    String, controller_topic(ctrl_name, "gripped_objects"), 10
                )
                pubs[ctrl_name] = (pub_gripped, pub_objs)

        self._sg_iface = sg_iface
        self._closed_status = closed_status
        self._backend_kind = backend_kind
        self._context = context
        self._node = node
        self._executor = executor
        self._subs = subs
        self._pubs = pubs
        self.groups = groups
        self.pending_cmds = {}
        self.last_status = {}
        self.last_pub_time = {}
        self.initialized = True
        self.active = True

        carb.log_info(
            "SurfaceGripperBridge: active "
            + json.dumps(
                {"backend": backend_kind, "namespace": ns, "groups": groups},
                ensure_ascii=False,
            )
        )
        return paths

    def step(self, publish_status: bool) -> None:
        if (
            not self.active
            or self._executor is None
            or self._sg_iface is None
            or self._context is None
            or not self._context.ok()
        ):
            return

        if hasattr(self._sg_iface, "tick"):
            self._sg_iface.tick()

        for _ in range(_MAX_SPIN_PER_TICK):
            if self._context is None or not self._context.ok():
                return
            self._executor.spin_once(timeout_sec=0.0)

        if self.pending_cmds:
            cmds = dict(self.pending_cmds)
            self.pending_cmds.clear()
            for ctrl_name, cmd in cmds.items():
                for path in self.groups.get(ctrl_name, ()):
                    if cmd == 0:
                        self._sg_iface.close_gripper(path)
                    elif cmd == 1:
                        self._sg_iface.open_gripper(path)

        if not publish_status or not self._pubs or not self._context.ok():
            return

        from std_msgs.msg import Bool, String

        now = time.monotonic()
        for ctrl_name, (pub_gripped, pub_objs) in self._pubs.items():
            gripped_any = False
            objs_all: set[str] = set()
            for path in self.groups.get(ctrl_name, ()):
                st = self._sg_iface.get_gripper_status(path)
                objs = self._sg_iface.get_gripped_objects(path) or []
                for obj in objs:
                    objs_all.add(str(obj))
                if st == self._closed_status and objs:
                    gripped_any = True

            objs_json = json.dumps(sorted(objs_all), ensure_ascii=False)
            state_tuple = (gripped_any, objs_json)
            prev = self.last_status.get(ctrl_name)
            last_t = self.last_pub_time.get(ctrl_name, 0.0)
            if prev != state_tuple or (now - last_t) >= _STATUS_HEARTBEAT_S:
                bmsg = Bool()
                bmsg.data = gripped_any
                pub_gripped.publish(bmsg)

                smsg = String()
                smsg.data = objs_json
                pub_objs.publish(smsg)

                self.last_status[ctrl_name] = state_tuple
                self.last_pub_time[ctrl_name] = now

    def cleanup(self) -> None:
        if self._sg_iface is not None and self.groups:
            for paths in self.groups.values():
                for path in paths:
                    try:
                        self._sg_iface.open_gripper(path)
                    except Exception:
                        pass

        node = self._node
        executor = self._executor
        context = self._context
        subs = self._subs
        pubs = self._pubs

        self._subs = []
        self._pubs = {}
        self._node = None
        self._executor = None
        self._context = None
        self._sg_iface = None
        self._closed_status = None
        self._backend_kind = "physx"
        self.groups = {}
        self.pending_cmds = {}
        self.last_status = {}
        self.last_pub_time = {}
        self.initialized = False
        self.active = False

        if node is not None:
            for sub in subs:
                try:
                    node.destroy_subscription(sub)
                except Exception:
                    pass
            for pub_gripped, pub_objs in pubs.values():
                try:
                    node.destroy_publisher(pub_gripped)
                except Exception:
                    pass
                try:
                    node.destroy_publisher(pub_objs)
                except Exception:
                    pass
            if executor is not None:
                try:
                    executor.remove_node(node)
                except Exception:
                    pass
            try:
                node.destroy_node()
            except Exception:
                pass

        if executor is not None:
            try:
                executor.shutdown()
            except Exception:
                pass

        if context is not None:
            try:
                if context.ok():
                    import rclpy

                    rclpy.shutdown(context=context)
            except Exception:
                pass


class OgnSurfaceGripperBridge:
    @staticmethod
    def internal_state() -> OgnSurfaceGripperBridgeInternalState:
        return OgnSurfaceGripperBridgeInternalState()

    @staticmethod
    def release(node: Any) -> None:
        try:
            from fasim.ros2.nodes.ogn.python.nodes.OgnSurfaceGripperBridgeDatabase import (
                OgnSurfaceGripperBridgeDatabase,
            )

            state = OgnSurfaceGripperBridgeDatabase.per_instance_state(node)
        except Exception:
            state = None
        if state is not None:
            state.cleanup()
            state._timeline_sub = None

    @staticmethod
    def compute(db: Any) -> bool:
        import carb
        import omni.graph.core as og

        state = db.per_instance_state
        state.ensure_timeline_subscription()

        if state._needs_reconfigure:
            db.state.configured = False
            state._needs_reconfigure = False

        if not bool(db.inputs.enabled):
            if state.initialized or state.active:
                state.cleanup()
            db.state.configured = True
            db.outputs.discoveredGrippers = ""
            db.outputs.execOut = og.ExecutionAttributeState.ENABLED
            return True

        if not db.state.configured or not state.initialized:
            root_path = _resolve_target_prim_path(db)
            if not root_path:
                carb.log_warn("SurfaceGripperBridge: inputs:targetPrim is empty")
                db.outputs.discoveredGrippers = ""
                return False
            try:
                paths = state.setup(
                    root_path=root_path,
                    namespace=str(db.inputs.namespace or ""),
                    left_name=str(db.inputs.leftControllerName or ""),
                    right_name=str(db.inputs.rightControllerName or ""),
                    single_name=str(db.inputs.singleControllerName or ""),
                    publish_status=bool(db.inputs.publishStatus),
                )
            except Exception as exc:
                carb.log_error(f"SurfaceGripperBridge setup failed: {exc}")
                state.cleanup()
                db.outputs.discoveredGrippers = ""
                return False
            db.outputs.discoveredGrippers = ",".join(paths)
            db.state.configured = True

        if state.active:
            try:
                state.step(bool(db.inputs.publishStatus))
            except Exception as exc:
                carb.log_error(f"SurfaceGripperBridge step failed: {exc}")
                return False

        db.outputs.execOut = og.ExecutionAttributeState.ENABLED
        return True
