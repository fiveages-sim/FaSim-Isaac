"""OmniGraph node: merge quick-start YAML, setup in-process CM, activate controllers."""

from __future__ import annotations

import json
import math
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

import yaml

import carb
import omni.graph.core as og
import omni.timeline
from isaacsim.ros2.control import Ros2ControlManager

from fasim.ros2.nodes.activate import activate_controllers
from fasim.ros2.nodes.host_ros import (
    find_workspace_setup,
    prepare_host_ros_env,
    resolve_ros_setup,
    signal_process_group,
)
from fasim.ros2.nodes.library_path import ensure_isaac_ros2_library_path
from fasim.ros2.nodes.publish_description import RobotDescriptionPublisher

_EMIT_SCRIPT = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "..", "..", "emit_control.py")
)


def _atm_env_disabled() -> bool:
    """Return True when host env explicitly disables spawning arms_target_manager."""
    return os.environ.get("FASIM_DISABLE_ARMS_TARGET_MANAGER", "").strip().lower() in (
        "1",
        "true",
        "yes",
        "on",
    )


def _read_variant_selection(prim_path: str, variant_set: str) -> str:
    """Return the selection for ``variant_set`` on prim_path, or empty."""
    try:
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return ""
        prim = stage.GetPrimAtPath(prim_path)
        if not prim or not prim.IsValid():
            return ""
        vsets = prim.GetVariantSets()
        if not vsets.HasVariantSet(variant_set):
            return ""
        return str(vsets.GetVariantSet(variant_set).GetVariantSelection() or "")
    except Exception as exc:
        carb.log_warn(
            f"ROS2ControlLaunch: read {variant_set!r} variant failed: {exc}"
        )
        return ""


# 运控 keys that are not lowercase (CR5 ChangingTek / robotiq). Prefer authoring
# these exact strings as USD EE variant names; do not fold them.
_EE_TYPE_CASE_PRESERVE = frozenset(
    {"AG2F90-C", "AG2F90-C-Soft", "AG2F120S", "robotiq85"}
)
_SIDE_TOKEN_RE = re.compile(r"[^a-z0-9]+")


def _ee_type_key(selection: str) -> str:
    """Map Isaac EE variant selection → robot_common_launch ``type`` key.

    Prefer writing the 运控 key in the USD variant (``xhand1``, ``revo2``,
    ``AG2F90-C``). Until titles are renamed, fold other names to lowercase
    (``Xhand1``→``xhand1``, ``LinkerHand_o7``→``linkerhand_o7``). CR5 keys in
    ``_EE_TYPE_CASE_PRESERVE`` stay as authored. ``none``/empty → no EE.
    """
    name = (selection or "").strip()
    if not name or name.lower() == "none":
        return ""
    if name in _EE_TYPE_CASE_PRESERVE:
        return name
    return name.lower()


def _classify_ee_joint_side(joint_path: str, joint_name: str, scope_path: str) -> str:
    """Classify a USD EE joint as ``left``, ``right``, or ``single``."""
    norm_joint = (joint_path or "").rstrip("/")
    norm_scope = (scope_path or "").rstrip("/")
    if norm_scope and (
        norm_joint == norm_scope or norm_joint.startswith(norm_scope + "/")
    ):
        rel = norm_joint[len(norm_scope) :].lstrip("/")
    else:
        rel = norm_joint.lstrip("/")

    for segment in rel.split("/"):
        tokens = {tok for tok in _SIDE_TOKEN_RE.split(segment.lower()) if tok}
        has_left = "left" in tokens
        has_right = "right" in tokens
        if has_left and not has_right:
            return "left"
        if has_right and not has_left:
            return "right"

    name_l = (joint_name or "").lower()
    if name_l.startswith("left_"):
        return "left"
    if name_l.startswith("right_"):
        return "right"
    return "single"


def _ee_joint_scope_path(stage, prim_path: str, joint_scope: str) -> str:
    """Find the EE variant owner without changing the articulation or URDF scope.

    A nested pelvis can put the lower-body joints in the synth scope while the
    arms are siblings of that scope. Only widen to a side-variant owner whose
    sole articulation is this target, never to a shared multi-robot container.
    """
    from pxr import Usd, UsdPhysics

    for path in _variant_search_roots(prim_path):
        owner = stage.GetPrimAtPath(path)
        if not owner:
            break
        variants = owner.GetVariantSets()
        if variants.HasVariantSet("EE_Left") or variants.HasVariantSet("EE_Right"):
            if not joint_scope.startswith(path + "/"):
                break
            roots = [
                str(p.GetPath()) for p in Usd.PrimRange(owner)
                if p.HasAPI(UsdPhysics.ArticulationRootAPI)
                or "NewtonArticulationRootAPI" in p.GetAppliedSchemas()
            ]
            if roots == [prim_path]:
                return path
            break
    return joint_scope


def _usd_ee_joint_sides(prim_path: str) -> set[str] | None:
    """Return EE joint sides present in USD under ``prim_path``, or None if stage unavailable."""
    try:
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return None
        scope = _synth_joint_scope_path(stage, prim_path)
        scope = _ee_joint_scope_path(stage, prim_path, scope)
        return {
            _classify_ee_joint_side(str(prim.GetPath()), prim.GetName(), scope)
            for prim in _iter_usd_ee_joint_prims(stage, scope)
        }
    except Exception as exc:
        carb.log_warn(
            f"ROS2ControlLaunch: USD EE joint side scan failed under {prim_path!r}: {exc}"
        )
        return None


def _variant_search_roots(prim_path: str) -> list[str]:
    """ArtRoot path plus ancestors (W2: ``…/base_link`` → ``…/FiveAges_W2``)."""
    path = (prim_path or "").rstrip("/")
    roots: list[str] = []
    seen: set[str] = set()
    while path and path not in seen:
        seen.add(path)
        roots.append(path)
        parent = path.rsplit("/", 1)[0]
        if not parent or parent == path:
            break
        path = parent
    return roots


def _resolve_robot_name(prim_path: str, robot_input: str) -> str:
    """Resolve emit ``--robot`` from the input or USD ``Robot`` variant.

    Non-empty ``inputs:robot`` wins (G1D / CR5 hardcode). When empty, walk
    ``prim_path`` and ancestors for a ``Robot`` variant whose name is the
    description package stem (e.g. ``fiveages_w2`` → ``fiveages_w2_description``).
    Legacy ``robot`` selections map by robot root (FiveAges_W2 → fiveages_w2,
    FiveAges_S2 → fiveages_s2).
    """
    robot_input = (robot_input or "").strip()
    if robot_input:
        return robot_input

    path = (prim_path or "").rstrip("/")
    selection = ""
    variant_host = ""
    seen: set[str] = set()
    while path and path not in seen:
        seen.add(path)
        selection = _read_variant_selection(path, "Robot")
        if selection and selection.strip().lower() != "none":
            variant_host = path
            break
        parent = path.rsplit("/", 1)[0]
        if not parent or parent == path:
            break
        path = parent

    name = (selection or "").strip()
    if not name or name.lower() == "none":
        raise RuntimeError(
            "ROS2ControlLaunch: inputs:robot is empty and USD Robot variant is "
            f"missing/none under {prim_path!r} (and ancestors). Set inputs:robot "
            "or Robot=fiveages_w2|fiveages_w2r|…"
        )
    # Legacy FiveAges IsaacRobotAPI-only selection.
    if name == "robot":
        host_name = variant_host.rsplit("/", 1)[-1].strip().lower()
        name = "fiveages_s2" if host_name.startswith("fiveages_s2") else "fiveages_w2"
        carb.log_info(
            f"ROS2ControlLaunch: Robot=robot → {name} (legacy alias)"
        )
    else:
        carb.log_info(f"ROS2ControlLaunch: inputs:robot empty → Robot={name!r}")
    return name


def _iter_nested_ee_variant_hosts(root_path: str) -> list[str]:
    """Descendants that define EE / EE_Left / EE_Right (skip ``root_path`` itself).

    Galbot One/Charlie keep ``EE_Left``/``EE_Right`` on nested ``…/Arms``, not on
    ArtRoot. W2 uses direct ``Left_Arm`` children (handled separately).
    """
    try:
        import omni.usd
        from pxr import Usd

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return []
        root = stage.GetPrimAtPath(root_path)
        if not root or not root.IsValid():
            return []
        hosts: list[str] = []
        root_norm = (root_path or "").rstrip("/")
        for prim in Usd.PrimRange(root):
            path = str(prim.GetPath()).rstrip("/")
            if path == root_norm:
                continue
            vsets = prim.GetVariantSets()
            if (
                vsets.HasVariantSet("EE_Left")
                or vsets.HasVariantSet("EE_Right")
                or vsets.HasVariantSet("EE")
            ):
                hosts.append(path)
        return hosts
    except Exception as exc:
        carb.log_warn(
            f"ROS2ControlLaunch: nested EE host scan failed under {root_path!r}: {exc}"
        )
        return []


def _resolve_ee_launch_types(
    prim_path: str, type_input: str, enable_gripper_input: bool
) -> tuple[str, str, str, bool]:
    """Read USD EE variants as robot_common_launch type / left_type / right_type.

    Sources (first hit wins per side), then ``_ee_type_key``:
    - ``EE`` / ``EE_Left`` / ``EE_Right`` on ArtRoot and ancestors (G1 / CR5)
    - ``EE`` on ``Left_Arm`` / ``Right_Arm`` (W2 / dual-arm composites)
    - ``EE`` / ``EE_Left`` / ``EE_Right`` on nested hosts (Galbot One ``…/Arms``)

    Non-empty ``inputs:type`` wins and skips USD (legacy sticky). Prefer empty
    type so USD EE variants conduct like W2.

    Returns (type, left_type, right_type, enable_gripper).
    """
    type_input = (type_input or "").strip()
    roots = _variant_search_roots(prim_path)

    ee = ""
    left = ""
    right = ""
    for root in roots:
        if not ee:
            ee = _ee_type_key(_read_variant_selection(root, "EE"))
        if not left:
            left = _ee_type_key(_read_variant_selection(root, "EE_Left"))
        if not right:
            right = _ee_type_key(_read_variant_selection(root, "EE_Right"))

    # W2: EE lives on each arm payload, not EE_Left on the humanoid root.
    _left_arm_names = ("Left_Arm", "left_arm", "Arm_Left")
    _right_arm_names = ("Right_Arm", "right_arm", "Arm_Right")
    if not left:
        for root in roots:
            for arm in _left_arm_names:
                left = _ee_type_key(_read_variant_selection(f"{root}/{arm}", "EE"))
                if left:
                    break
            if left:
                break
    if not right:
        for root in roots:
            for arm in _right_arm_names:
                right = _ee_type_key(_read_variant_selection(f"{root}/{arm}", "EE"))
                if right:
                    break
            if right:
                break

    # Galbot One / similar: EE_Left|EE_Right on nested Arms under the body.
    if not ee or not left or not right:
        for root in roots:
            for host in _iter_nested_ee_variant_hosts(root):
                if not ee:
                    ee = _ee_type_key(_read_variant_selection(host, "EE"))
                if not left:
                    left = _ee_type_key(_read_variant_selection(host, "EE_Left"))
                if not right:
                    right = _ee_type_key(_read_variant_selection(host, "EE_Right"))
            if left and right:
                break
            if ee and not left and not right:
                break

    if type_input:
        carb.log_info(
            f"ROS2ControlLaunch: type={type_input!r} enableGripper={bool(enable_gripper_input)} "
            f"(EE={ee!r}, left={left!r}, right={right!r}; USD ignored while type set)"
        )
        return type_input, "", "", bool(enable_gripper_input)

    # Filter out passive / non-joint USD EEs (e.g. hook_type1, suction cups) by
    # checking whether that side actually has Revolute/Prismatic EE joints in USD.
    ee_sides = _usd_ee_joint_sides(prim_path)
    if ee_sides is not None:
        if ee and not left and not right and not ee_sides:
            carb.log_info(
                f"ROS2ControlLaunch: no USD EE joints under {prim_path!r}; treating EE={ee!r} as empty"
            )
            ee = ""
        if left and "left" not in ee_sides:
            carb.log_info(
                f"ROS2ControlLaunch: no USD left EE joints under {prim_path!r}; treating left EE={left!r} as empty"
            )
            left = ""
        if right and "right" not in ee_sides:
            carb.log_info(
                f"ROS2ControlLaunch: no USD right EE joints under {prim_path!r}; treating right EE={right!r} as empty"
            )
            right = ""

    # Single-arm ``EE`` → ``type``.
    if ee and not left and not right:
        carb.log_info(f"ROS2ControlLaunch: EE={ee!r} → type={ee!r} enableGripper=True")
        return ee, "", "", True

    # Dual sides → left_type / right_type (and type when symmetric).
    # An empty side is an explicit none so xacro does not fall back to type
    # (G1D's type default is dex3; W2's type default is empty).
    if left or right:
        enable = True
        if left and not right:
            right = "none"
        elif right and not left:
            left = "none"
        robot_type = left if left and left == right else ""
        carb.log_info(
            f"ROS2ControlLaunch: left_type={left!r} right_type={right!r} "
            f"type={robot_type!r} enableGripper={enable}"
        )
        return robot_type, left, right, enable

    return "", "", "", False


def _synth_joint_scope_path(stage, prim_path: str) -> str:
    """USD export/HW joint scope for synth when ArtRoot ≠ joint parent (W2).

    Isaac ``build_full_urdf`` walks ``Usd.PrimRange(targetPrim)`` for HW joints and
    exports kinematics from that path. W2 keeps ``PhysicsArticulationRootAPI`` on
    ``…/base_link`` (so ``createArticulationView`` / ``IsaacSimSystem`` stay there)
    while ``body_joint*`` / arm / EE DOFs live as siblings under ``…/FiveAges_W2``.
    Scoping synth at ``base_link`` alone yields an empty ``<ros2_control>`` block →
    JSB ``No state interfaces found to publish``.

    Never expand into a parent that already hosts another ArticulationRoot (dual G1D
    under ``/World``: sibling joints on the other robot must not pull scope to World).
    """
    from pxr import Usd, UsdPhysics

    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return prim_path
    if not prim.HasAPI(UsdPhysics.ArticulationRootAPI):
        return prim_path
    parent = prim.GetParent()
    if not parent or not parent.IsValid():
        return prim_path
    # Dual-robot stages: parent=/World contains G1D + G1D_01 ArtRoots.
    for sibling in Usd.PrimRange(parent):
        if sibling == prim:
            continue
        if sibling.HasAPI(UsdPhysics.ArticulationRootAPI):
            return prim_path
    art_prefix = str(prim.GetPath()).rstrip("/") + "/"
    for jp in Usd.PrimRange(parent):
        if not (jp.IsA(UsdPhysics.RevoluteJoint) or jp.IsA(UsdPhysics.PrismaticJoint)):
            continue
        if not str(jp.GetPath()).startswith(art_prefix):
            return str(parent.GetPath())
    return prim_path


def _cm_articulation_path(stage, prim_path: str) -> str:
    """Path handed to IsaacSimSystem / Ros2ControlManager for createArticulationView.

    Both PhysX and Newton tensor backends require the prim carrying
    ArticulationRootAPI (e.g. CR5 ``…/root_joint``), rather than a parent robot Xform.
    """
    if stage is None:
        return prim_path
    try:
        from isaacsim.core.simulation_manager import SimulationManager

        engine = str(SimulationManager.get_active_physics_engine() or "")
    except Exception:
        engine = ""
    from pxr import Usd, UsdPhysics

    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return prim_path

    def _is_root(p):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            return True
        return engine == "newton" and "NewtonArticulationRootAPI" in p.GetAppliedSchemas()

    if _is_root(prim):
        return prim_path
    roots = [str(p.GetPath()) for p in Usd.PrimRange(prim) if p != prim and _is_root(p)]
    if len(roots) == 1:
        carb.log_info(
            f"ROS2ControlLaunch: ArtRoot {prim_path!r} -> {roots[0]!r} (engine={engine!r})"
        )
        return roots[0]
    if len(roots) > 1:
        carb.log_warn(f"ROS2ControlLaunch: multiple ArtRoots under {prim_path!r}: {roots}; keeping target")
    return prim_path


def _find_usd_joint_prim(stage, target_path: str, joint_name: str):
    """Find a Revolute/Prismatic joint prim named ``joint_name`` under target."""
    from pxr import Usd, UsdPhysics

    target = stage.GetPrimAtPath(target_path)
    if not target or not target.IsValid():
        return None
    for prim in Usd.PrimRange(target):
        if prim.GetName() != joint_name:
            continue
        if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):
            return prim
    return None


def _is_ee_joint_name(name: str) -> bool:
    """True for AdaptiveGripper / Revo / finger joint names (not arm/chassis)."""
    name_l = (name or "").lower()
    return (
        "gripper" in name_l
        or "finger" in name_l
        or name_l.endswith("_hand_joint")
        or name_l == "hand_joint"
        # Revo / Xhand / o7: left_hand_index_joint, right_hand_thumb_joint1, …
        or "_hand_" in name_l
        # Dex3 unprefixed (legacy) or Side-prefixed: hand_index_0_joint /
        # left_hand_index_0_joint
        or name_l.startswith("hand_")
        or name_l.startswith("left_hand_")
        or name_l.startswith("right_hand_")
    )


def _usd_path_looks_like_ee_mount(path_s: str) -> bool:
    """True for structural EE mount paths (not product/model name lists).

    Arm DOFs live under ``…/joints/``; hand/gripper DOFs sit under
    ``…/tcp/…`` / ``…/flange/…`` / ``…/EE/…`` after the Assembler weld.
    """
    path_l = (path_s or "").lower()
    return any(
        token in path_l
        for token in (
            "/tcp/",
            "/flange/",
            "/ee/",
            "/ee_",
            "/hand/",
            "/gripper/",
            "/dexhand/",
        )
    )


def _iter_usd_ee_joint_prims(stage, target_path: str):
    """Yield Revolute/Prismatic joint prims that look like EE gripper/hand DOFs.

    No per-product path whitelist. Uses:
    - joint-name heuristics (``*_hand_*``, ``*gripper*``)
    - structural mount paths (``/tcp/``, ``/flange/``, ``/ee/``, …)
    - ``isaac:physics:robotJoints`` mount Xforms that pass the same structural test

    Note: wheeled-humanoid ``robotJoints`` also lists Chassis/Arms joints — those
    joint targets are skipped; only non-joint mount Xforms under EE structure
    become extra scan scopes.
    """
    from pxr import Usd, UsdPhysics

    target = stage.GetPrimAtPath(target_path)
    if not target or not target.IsValid():
        return

    scopes = [target]
    ee_mount_roots: list[str] = []
    try:
        rel = target.GetRelationship("isaac:physics:robotJoints")
        if rel:
            for path in rel.GetTargets():
                prim = stage.GetPrimAtPath(path)
                if not prim or not prim.IsValid():
                    continue
                if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):
                    continue
                if prim.IsA(UsdPhysics.Joint):
                    continue
                path_s = str(prim.GetPath())
                if not _usd_path_looks_like_ee_mount(path_s):
                    continue
                scopes.append(prim)
                ee_mount_roots.append(path_s)
    except Exception:
        pass

    seen: set[str] = set()
    for scope in scopes:
        for prim in Usd.PrimRange(scope):
            if not (prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint)):
                continue
            path = str(prim.GetPath())
            if path in seen:
                continue
            name = prim.GetName()
            under_ee = _usd_path_looks_like_ee_mount(path)
            under_ee_mount = any(path.startswith(root) for root in ee_mount_roots)
            if under_ee or under_ee_mount or _is_ee_joint_name(name):
                seen.add(path)
                yield prim


def _usd_joint_has_drive(joint_prim) -> bool:
    """True if the joint has a PhysicsDriveAPI (commandable)."""
    from pxr import UsdPhysics

    token = "angular" if joint_prim.IsA(UsdPhysics.RevoluteJoint) else "linear"
    return bool(joint_prim.HasAPI(UsdPhysics.DriveAPI, token))


def _usd_joint_parent_child_names(joint_prim) -> tuple[str, str]:
    """Return (parent_link, child_link) basenames from physics:body0/body1."""
    from pxr import UsdPhysics

    joint = UsdPhysics.Joint(joint_prim)
    body0 = joint.GetBody0Rel().GetTargets()
    body1 = joint.GetBody1Rel().GetTargets()
    parent = body0[0].name if body0 else f"{joint_prim.GetName()}_parent"
    child = body1[0].name if body1 else f"{joint_prim.GetName()}_child"
    return str(parent), str(child)


def _usd_revolute_limits(joint_prim) -> tuple[float, float]:
    """Return (lower, upper) rad for a revolute joint (USD stores degrees).

    Non-finite USD limits (±inf for free wheels/casters) fall back to ±π so
    injected kinematic joints stay urdfdom-safe (sanitizer may later promote
    fully-unlimited revolute joints to continuous).
    """
    import math

    from pxr import UsdPhysics

    lower_deg = -180.0
    upper_deg = 180.0
    if joint_prim.IsA(UsdPhysics.RevoluteJoint):
        rj = UsdPhysics.RevoluteJoint(joint_prim)
        lo = rj.GetLowerLimitAttr().Get()
        up = rj.GetUpperLimitAttr().Get()
        if lo is not None and math.isfinite(float(lo)):
            lower_deg = float(lo)
        if up is not None and math.isfinite(float(up)):
            upper_deg = float(up)
    return math.radians(lower_deg), math.radians(upper_deg)


def _inject_kinematic_joint(
    root,
    *,
    name: str,
    joint_prim,
    joint_names: set[str],
    link_names: set[str],
    default_parent: str | None,
) -> bool:
    """Append a minimal kinematic joint+links for ``name``. Returns True if added."""
    from xml.etree import ElementTree as ET

    from pxr import UsdPhysics

    if name in joint_names:
        return False

    usd_parent, usd_child = _usd_joint_parent_child_names(joint_prim)
    # Prefer USD body0 when that link already exists in the synth tree. Falling
    # back to default_parent first (old behaviour) hung EE DOFs off waist_pitch
    # on assembled mobile manipulators like G1D.
    if usd_parent and usd_parent in link_names:
        parent = usd_parent
    else:
        parent = default_parent or usd_parent or "base_link"
    child = usd_child or f"{name}_link"
    if child in link_names:
        child = f"{name}_link"
    for link in (parent, child):
        if link and link not in link_names:
            ET.SubElement(root, "link", {"name": link})
            link_names.add(link)

    jtype = "revolute" if joint_prim.IsA(UsdPhysics.RevoluteJoint) else "prismatic"
    j_el = ET.SubElement(root, "joint", {"name": name, "type": jtype})
    ET.SubElement(j_el, "parent", {"link": parent})
    ET.SubElement(j_el, "child", {"link": child})
    ET.SubElement(j_el, "axis", {"xyz": "1 0 0"})
    limit = ET.SubElement(j_el, "limit")
    if jtype == "revolute":
        lo, up = _usd_revolute_limits(joint_prim)
        limit.set("lower", str(lo))
        limit.set("upper", str(up))
    else:
        limit.set("lower", "0")
        limit.set("upper", "0.1")
    limit.set("effort", "1000.0")
    limit.set("velocity", "10.0")
    joint_names.add(name)
    return True


def _usd_fixed_joint_origin_xyz(joint_prim) -> str:
    """Return ``xyz`` string from physics:localPos0, or ``0 0 0``."""
    attr = joint_prim.GetAttribute("physics:localPos0")
    if attr and attr.HasAuthoredValueOpinion():
        val = attr.Get()
        if val is not None:
            try:
                return f"{float(val[0])} {float(val[1])} {float(val[2])}"
            except Exception:
                pass
    return "0 0 0"


def _inject_orphan_bridge_fixed_joints(
    stage,
    target_path: str,
    root,
    *,
    joint_names: set[str],
    link_names: set[str],
) -> list[str]:
    """Inject USD FixedJoints that Isaac's exporter dropped, connecting URDF orphans.

    Assembled robots (G1D Chassis+Lift+Body+Arms) weld parts with
    ``AssemblerFixedJoint`` / caster mount fixed joints. UsdToUrdfConverter often
    omits those, leaving multiple roots (``AGV_link`` + ``LZ_ot_Link`` + …) that
    urdfdom rejects. Bridge any FixedJoint whose parent+child links already exist
    and whose child is currently an orphan root.
    """
    from xml.etree import ElementTree as ET

    from pxr import Usd, UsdPhysics

    target = stage.GetPrimAtPath(target_path)
    if not target or not target.IsValid():
        return []

    child_links = {
        j.find("child").get("link")
        for j in root.findall("joint")
        if j.find("child") is not None and j.find("child").get("link")
    }
    injected: list[str] = []

    for prim in Usd.PrimRange(target):
        if not prim.IsA(UsdPhysics.FixedJoint):
            continue
        if not prim.IsActive():
            continue
        enabled = prim.GetAttribute("physics:jointEnabled")
        if enabled and enabled.HasAuthoredValueOpinion() and enabled.Get() is False:
            continue

        parent, child = _usd_joint_parent_child_names(prim)
        if not parent or not child:
            continue
        if parent not in link_names or child not in link_names:
            continue
        # Only attach currently-orphan children (avoid multi-parent URDF).
        if child in child_links:
            continue

        base_name = prim.GetName() or "fixed_joint"
        # Many assembler welds share the name AssemblerFixedJoint.
        name = base_name
        if name in joint_names or name == "AssemblerFixedJoint":
            name = f"assembler_{parent}_to_{child}"
        if name in joint_names:
            continue

        j_el = ET.SubElement(root, "joint", {"name": name, "type": "fixed"})
        ET.SubElement(j_el, "origin", {"xyz": _usd_fixed_joint_origin_xyz(prim), "rpy": "0 0 0"})
        ET.SubElement(j_el, "parent", {"link": parent})
        ET.SubElement(j_el, "child", {"link": child})
        joint_names.add(name)
        child_links.add(child)
        injected.append(name)

    return injected


def _ensure_hw_joint(rc, name: str, *, commandable: bool) -> bool:
    """Ensure ``name`` exists under a <ros2_control> block. Returns True if added."""
    from xml.etree import ElementTree as ET

    existing = {jel.get("name") for jel in rc.findall("joint") if jel.get("name")}
    if name in existing:
        return False
    jel = ET.SubElement(rc, "joint", {"name": name})
    if commandable:
        for kind in ("position", "velocity", "effort"):
            ET.SubElement(jel, "command_interface", {"name": kind})
    for kind in ("position", "velocity", "effort"):
        ET.SubElement(jel, "state_interface", {"name": kind})
    return True


def _dedupe_urdf_duplicate_names(root) -> list[str]:
    """Make link/joint names unique for urdfdom (G1D hub+chassis both ``base_link``).

    Isaac's USD→URDF exporter uses prim leaf names, so composite robots collide
    (``/G1D/base_link`` vs ``/G1D/G1D_Chassis/base_link``; dual Dex1 fingers).
    Rename later instances to ``name__N``, then retarget joint parent/child by
    walking joints in order and attaching unused instances into the tree.
    """
    from collections import defaultdict

    changed: list[str] = []

    # --- links ---
    by_name: dict[str, list] = defaultdict(list)
    for link in root.findall("link"):
        name = link.get("name")
        if name:
            by_name[name].append(link)

    instances: dict[str, list[str]] = {}
    for name, els in by_name.items():
        if len(els) == 1:
            instances[name] = [name]
            continue
        uniq: list[str] = []
        for i, el in enumerate(els):
            new_name = name if i == 0 else f"{name}__{i}"
            if new_name != el.get("name"):
                el.set("name", new_name)
                changed.append(f"link:{name}→{new_name}")
            uniq.append(new_name)
        instances[name] = uniq

    ambiguous = {n for n, u in instances.items() if len(u) > 1}
    if ambiguous:
        unused: dict[str, list[str]] = {n: list(u) for n, u in instances.items() if n in ambiguous}
        in_tree: set[str] = set()
        attached_from: dict[str, str] = {}
        last_attached: dict[str, str] = {}

        if any(lnk.get("name") == "world" for lnk in root.findall("link")):
            in_tree.add("world")

        def _take_child(orig: str) -> str:
            pool = unused[orig]
            for cand in list(pool):
                if cand not in in_tree:
                    pool.remove(cand)
                    return cand
            if pool:
                return pool.pop(0)
            return instances[orig][-1]

        def _resolve_parent(orig: str, joint_name: str) -> str:
            if orig not in ambiguous:
                return orig
            in_tree_inst = [c for c in instances[orig] if c in in_tree]
            if not in_tree_inst:
                return instances[orig][0]
            if len(in_tree_inst) == 1:
                return in_tree_inst[0]
            jn = (joint_name or "").lower()
            for side in ("left", "right"):
                if not (jn.startswith(side) or f"_{side}_" in f"_{jn}_"):
                    continue
                for cand in in_tree_inst:
                    src = attached_from.get(cand, "")
                    if side in src.lower() or side in cand.lower():
                        return cand
            la = last_attached.get(orig)
            if la and la in in_tree:
                return la
            return in_tree_inst[0]

        for joint in root.findall("joint"):
            parent_el = joint.find("parent")
            child_el = joint.find("child")
            if parent_el is None or child_el is None:
                continue
            p_orig = parent_el.get("link")
            c_orig = child_el.get("link")
            if not p_orig or not c_orig:
                continue
            jname = joint.get("name") or ""

            if p_orig == c_orig and p_orig in ambiguous:
                p_res = _resolve_parent(p_orig, jname)
                c_res = None
                for cand in instances[p_orig]:
                    if cand != p_res and cand not in in_tree:
                        c_res = cand
                        break
                if c_res is None:
                    c_res = _take_child(p_orig)
                elif c_res in unused.get(p_orig, []):
                    unused[p_orig].remove(c_res)
                parent_el.set("link", p_res)
                child_el.set("link", c_res)
                in_tree.add(p_res)
                in_tree.add(c_res)
                attached_from[c_res] = p_res
                last_attached[p_orig] = c_res
                continue

            p_res = _resolve_parent(p_orig, jname) if p_orig in ambiguous else p_orig
            if p_orig in ambiguous and p_res not in in_tree:
                p_res = instances[p_orig][0]
            c_res = _take_child(c_orig) if c_orig in ambiguous else c_orig
            parent_el.set("link", p_res)
            child_el.set("link", c_res)
            in_tree.add(p_res)
            in_tree.add(c_res)
            attached_from[c_res] = p_res
            if c_orig in ambiguous:
                last_attached[c_orig] = c_res

    # --- joints (AssemblerFixedJoint × N, etc.) ---
    seen_joints: dict[str, int] = {}
    for joint in root.findall("joint"):
        name = joint.get("name")
        if not name:
            continue
        count = seen_joints.get(name, 0)
        seen_joints[name] = count + 1
        if count == 0:
            continue
        new_name = f"{name}__{count}"
        joint.set("name", new_name)
        changed.append(f"joint:{name}→{new_name}")

    return changed


def _fix_synth_urdf(stage, target_path: str, urdf_xml: str) -> tuple[str, list[str], list[str]]:
    """Ensure EE gripper/hand joints exist in both kinematics and <ros2_control>.

    Isaac's USD→URDF path often flattens EE meshes onto the tip link and omits
    seamless EE joints from both the kinematic tree and the hardware block.
    Scan USD for EE/hand DOFs (same spirit as robot_common_launch hand/gripper
    detect), inject missing kinematics, and append missing HW interfaces so
    AdaptiveGripperController / hand controllers can claim joints.

    Returns (xml, injected_or_added, removed).
    """
    from xml.etree import ElementTree as ET

    root = ET.fromstring(urdf_xml)
    joint_names = {j.get("name") for j in root.findall("joint") if j.get("name")}
    link_names = {lnk.get("name") for lnk in root.findall("link") if lnk.get("name")}
    injected: list[str] = []
    removed: list[str] = []

    tip_candidates = ("Link6", "link6", "tcp", "flange", "base_link")
    default_parent = next((n for n in tip_candidates if n in link_names), None)
    if default_parent is None and link_names:
        default_parent = sorted(link_names)[-1]

    rc_blocks = root.findall("ros2_control")
    if not rc_blocks:
        carb.log_warn("ROS2ControlLaunch: synth URDF has no <ros2_control> block")
        return urdf_xml, injected, removed
    rc_main = rc_blocks[0]

    # 1) HW joints listed but missing from kinematics → inject from USD (or drop).
    for rc in rc_blocks:
        for jel in list(rc.findall("joint")):
            name = jel.get("name")
            if not name or name in joint_names:
                continue
            joint_prim = _find_usd_joint_prim(stage, target_path, name)
            if joint_prim is None:
                rc.remove(jel)
                removed.append(str(name))
                continue
            if _inject_kinematic_joint(
                root,
                name=name,
                joint_prim=joint_prim,
                joint_names=joint_names,
                link_names=link_names,
                default_parent=default_parent,
            ):
                injected.append(str(name))

    # 2) USD EE/hand joints missing from HW and/or kinematics → add both.
    #    Actuated *gripper* joints get command interfaces; others are state-only
    #    (PhysX/Newton mimic still drives fingers outside ros2_control).
    usd_ee = list(_iter_usd_ee_joint_prims(stage, target_path))
    if usd_ee:
        carb.log_info(
            "ROS2ControlLaunch: USD EE/hand joints: "
            + ", ".join(p.GetName() for p in usd_ee)
        )
    for joint_prim in usd_ee:
        name = joint_prim.GetName()
        name_l = name.lower()
        commandable = _usd_joint_has_drive(joint_prim) or (
            "gripper" in name_l and "joint" in name_l
        )
        if _ensure_hw_joint(rc_main, name, commandable=commandable):
            injected.append(f"{name}[hw]")
        if _inject_kinematic_joint(
            root,
            name=name,
            joint_prim=joint_prim,
            joint_names=joint_names,
            link_names=link_names,
            default_parent=default_parent,
        ):
            injected.append(str(name))

    # 3) Assembler / mount FixedJoints dropped by UsdToUrdfConverter → re-bridge
    #    orphan roots so urdfdom sees a single kinematic tree (G1D dual-root case).
    bridges = _inject_orphan_bridge_fixed_joints(
        stage,
        target_path,
        root,
        joint_names=joint_names,
        link_names=link_names,
    )
    if bridges:
        injected.extend(bridges)
        carb.log_info(
            "ROS2ControlLaunch: bridged orphan synth roots: " + ", ".join(bridges)
        )

    # 4) urdfdom rejects lower/upper=-inf (caster/wheel unlimited revolute). Isaac's
    #    _fix_joint_limits sometimes leaves them; convert ±inf revolute → continuous.
    #    Velocity limits missing from the exporter are taken from the USD cap
    #    (``physxJoint:maxJointVelocity``, deg/s) instead of a blanket 10 rad/s, so
    #    the controller sees the same limit the physics engine enforces.
    sanitized = _sanitize_urdf_joint_limits(
        root, velocity_by_joint=_usd_joint_velocity_limits(stage, target_path)
    )
    if sanitized:
        injected.extend(sanitized)
        carb.log_info(
            "ROS2ControlLaunch: sanitized non-finite joint limits: "
            + ", ".join(sanitized)
        )

    # 5) Composite robots export duplicate leaf names (hub+chassis base_link,
    #    dual Dex1 fingers). urdfdom: "link 'base_link' is not unique".
    deduped = _dedupe_urdf_duplicate_names(root)
    if deduped:
        injected.extend(deduped)
        carb.log_info(
            "ROS2ControlLaunch: deduped synth names: " + ", ".join(deduped)
        )

    if injected:
        carb.log_info(
            "ROS2ControlLaunch: repaired synth EE joints: " + ", ".join(injected)
        )
    if removed:
        carb.log_warn(
            "ROS2ControlLaunch: dropped unresolved ros2_control joints: " + ", ".join(removed)
        )
    return ET.tostring(root, encoding="unicode"), injected, removed


def _finite_limit(value: str | None) -> float | None:
    """Parse a URDF limit attribute; None if missing or non-finite."""
    import math

    if value is None:
        return None
    try:
        number = float(value)
    except ValueError:
        return None
    return number if math.isfinite(number) else None


def _usd_joint_velocity_limits(stage, target_path: str) -> dict[str, float]:
    """``joint name -> max velocity in rad/s`` from USD ``physxJoint:maxJointVelocity``.

    The attribute is authored in **degrees/second** (PhysX and Newton both read it
    that way), so revolute/continuous values are converted. Prismatic joints are
    skipped: the same attribute is linear there and the URDF/description value is
    authoritative.
    """
    limits: dict[str, float] = {}
    if stage is None:
        return limits
    try:
        from pxr import Usd, UsdPhysics

        # Joints may be siblings of the ArtRoot (W2: ``…/FiveAges_W2/joints``), so
        # walk the same scope the synth uses instead of the ArtRoot prim alone.
        scope_path = _synth_joint_scope_path(stage, target_path)
        root = stage.GetPrimAtPath(scope_path)
        if not root or not root.IsValid():
            return limits
        for prim in Usd.PrimRange(root):
            attr = prim.GetAttribute("physxJoint:maxJointVelocity")
            if not attr or not attr.HasAuthoredValue():
                continue
            if prim.IsA(UsdPhysics.PrismaticJoint):
                continue
            try:
                value = float(attr.Get())
            except (TypeError, ValueError):
                continue
            if not math.isfinite(value) or value <= 0:
                continue
            limits.setdefault(prim.GetName(), value / 57.29577951308232)
        if limits:
            sample = ", ".join(f"{name}={vel:.3g}" for name, vel in list(limits.items())[:6])
            carb.log_info(
                f"ROS2ControlLaunch: USD joint velocity limits ({len(limits)} joints, rad/s): "
                f"{sample}{' ...' if len(limits) > 6 else ''}"
            )
    except Exception as exc:  # pxr unavailable / malformed stage
        carb.log_warn(f"ROS2ControlLaunch: USD joint velocity limits unavailable: {exc}")
    return limits


def _sanitize_urdf_joint_limits(
    root, velocity_by_joint: dict[str, float] | None = None
) -> list[str]:
    """Make joint <limit> parseable by urdfdom; prefer continuous for free spin.

    ``velocity_by_joint`` (rad/s) supplies the velocity limit for joints whose
    exporter output has none; joints with a finite authored value keep it.
    Returns short labels of joints that were changed (for logging).
    """
    import math
    from xml.etree import ElementTree as ET

    changed: list[str] = []
    pi = math.pi
    for joint in root.findall("joint"):
        jtype = joint.get("type")
        name = joint.get("name") or "?"
        if jtype not in ("revolute", "continuous", "prismatic"):
            continue
        limit = joint.find("limit")
        if limit is None:
            limit = ET.SubElement(joint, "limit")

        lower = _finite_limit(limit.get("lower"))
        upper = _finite_limit(limit.get("upper"))
        # Exporter often leaves revolute + lower=-inf/upper=inf for wheels/casters.
        if jtype == "revolute" and lower is None and upper is None:
            joint.set("type", "continuous")
            if "lower" in limit.attrib:
                del limit.attrib["lower"]
            if "upper" in limit.attrib:
                del limit.attrib["upper"]
            changed.append(f"{name}→continuous")
        elif jtype == "revolute":
            if lower is None:
                limit.set("lower", str(-pi))
                changed.append(f"{name}.lower")
            if upper is None:
                limit.set("upper", str(pi))
                changed.append(f"{name}.upper")
        elif jtype == "prismatic":
            if lower is None:
                limit.set("lower", "-1.0")
                changed.append(f"{name}.lower")
            if upper is None:
                limit.set("upper", "1.0")
                changed.append(f"{name}.upper")
        elif jtype == "continuous":
            # continuous may omit range; drop non-finite lower/upper if present.
            if "lower" in limit.attrib and _finite_limit(limit.get("lower")) is None:
                del limit.attrib["lower"]
                changed.append(f"{name}.drop_lower")
            if "upper" in limit.attrib and _finite_limit(limit.get("upper")) is None:
                del limit.attrib["upper"]
                changed.append(f"{name}.drop_upper")

        if _finite_limit(limit.get("effort")) is None:
            limit.set("effort", "1000.0")
        if _finite_limit(limit.get("velocity")) is None:
            usd_velocity = (velocity_by_joint or {}).get(name)
            if usd_velocity is not None and jtype in ("revolute", "continuous"):
                limit.set("velocity", f"{usd_velocity:.6g}")
                changed.append(f"{name}.velocity={usd_velocity:.3g}")
            else:
                limit.set("velocity", "10.0")

    return changed


def _isaac_physics_update_rate_hz() -> int:
    """Read physics Hz from the stage PhysicsScene (PhysX / Newton timeStepsPerSecond)."""
    try:
        from isaacsim.core.simulation_manager import SimulationManager

        engine = str(SimulationManager.get_active_physics_engine() or "")
    except Exception:
        engine = ""

    def _authored(prim, name: str):
        attr = prim.GetAttribute(name)
        if attr and attr.HasAuthoredValue():
            return attr.Get()
        return None

    try:
        import omni.usd
        from pxr import UsdPhysics

        stage = omni.usd.get_context().get_stage()
        if stage is not None:
            scene_prims = [prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene)]
            if engine == "newton":
                if not scene_prims:
                    carb.log_warn(
                        "ROS2ControlLaunch: no UsdPhysics.Scene prim found under Newton; "
                        "defaulting to 1000 Hz"
                    )
                    return 1000
                prim = scene_prims[0]
                newton_val = _authored(prim, "newton:timeStepsPerSecond")
                if newton_val is not None and int(newton_val) > 0:
                    steps = int(newton_val)
                    carb.log_info(
                        f"ROS2ControlLaunch: PhysicsScene {prim.GetPath()} "
                        f"newton:timeStepsPerSecond={steps}"
                    )
                    return steps
                mjc_ts = _authored(prim, "mjc:option:timestep")
                if mjc_ts is not None and float(mjc_ts) > 0.0:
                    steps = int(round(1.0 / float(mjc_ts)))
                    if steps > 0:
                        carb.log_info(
                            f"ROS2ControlLaunch: PhysicsScene {prim.GetPath()} "
                            f"mjc:option:timestep={mjc_ts} -> {steps} Hz"
                        )
                        return steps
                physx_val = _authored(prim, "physxScene:timeStepsPerSecond")
                if physx_val is not None and int(physx_val) > 0:
                    steps = int(physx_val)
                    carb.log_info(
                        f"ROS2ControlLaunch: PhysicsScene {prim.GetPath()} "
                        f"physxScene:timeStepsPerSecond={steps}"
                    )
                    return steps
                carb.log_info(
                    f"ROS2ControlLaunch: PhysicsScene {prim.GetPath()} has no authored rate; "
                    "Newton default 1000 Hz"
                )
                return 1000

            for prim in scene_prims:
                # PhysX: physxScene:timeStepsPerSecond
                physx_val = _authored(prim, "physxScene:timeStepsPerSecond")
                if physx_val is not None and int(physx_val) > 0:
                    steps = int(physx_val)
                    carb.log_info(
                        f"ROS2ControlLaunch: PhysicsScene {prim.GetPath()} "
                        f"physxScene:timeStepsPerSecond={steps}"
                    )
                    return steps
                # Newton: newton:timeStepsPerSecond
                newton_val = _authored(prim, "newton:timeStepsPerSecond")
                if newton_val is not None and int(newton_val) > 0:
                    steps = int(newton_val)
                    carb.log_info(
                        f"ROS2ControlLaunch: PhysicsScene {prim.GetPath()} "
                        f"newton:timeStepsPerSecond={steps}"
                    )
                    return steps
    except Exception as exc:
        carb.log_warn(f"ROS2ControlLaunch: PhysicsScene rate read failed: {exc}")

    # Fallback: SimulationManager (wraps the same PhysicsScene attrs).
    try:
        from isaacsim.core.simulation_manager import SimulationManager

        dt = float(SimulationManager.get_physics_dt())
        if dt > 0.0:
            rate = int(round(1.0 / dt))
            if rate > 0:
                carb.log_info(
                    f"ROS2ControlLaunch: using SimulationManager.get_physics_dt -> {rate} Hz"
                )
                return rate
    except Exception as exc:
        carb.log_warn(f"ROS2ControlLaunch: SimulationManager.get_physics_dt failed: {exc}")

    carb.log_warn("ROS2ControlLaunch: no PhysicsScene rate found, defaulting to 60 Hz")
    return 60


class OgnROS2ControlLaunchInternalState:
    def __init__(self) -> None:
        self._timeline_sub = None
        self._needs_reconfigure = False
        self._failed = False
        self._prim_path = ""
        self._activate_thread: threading.Thread | None = None
        self._activate_error: str | None = None
        self._activate_done = False
        self._activate_t0 = 0.0
        self._description_publisher = RobotDescriptionPublisher()
        self._rsp_proc: subprocess.Popen | None = None
        self._rsp_params_path: str = ""
        self._atm_proc: subprocess.Popen | None = None
        self._atm_params_path: str = ""
        self._namespace: str = ""
        self._ros_setup: str = ""
        # emit_control runs in a host subprocess. Several robots start theirs on
        # the same playback tick; only communicate() waits, off the Kit thread.
        self._emit_lock = threading.Lock()
        self._emit_generation = 0
        self._emit_thread: threading.Thread | None = None
        self._emit_proc: subprocess.Popen | None = None
        self._emit_error: str | None = None
        self._emit_payload: dict | None = None
        self._emit_stderr: str = ""
        self._emit_done = False
        self._emit_t0 = 0.0
        self._emitted_with_gripper = False
        self._force_disable_gripper = False
        self._gripper_reemit_used = False

    def ensure_timeline_subscription(self) -> None:
        if self._timeline_sub is not None:
            return
        timeline = omni.timeline.get_timeline_interface()
        if timeline is None:
            carb.log_warn("ROS2ControlLaunch: omni.timeline unavailable")
            return
        stream = timeline.get_timeline_event_stream()
        if stream is None:
            carb.log_warn("ROS2ControlLaunch: timeline event stream unavailable")
            return
        self._timeline_sub = stream.create_subscription_to_pop_by_type(
            int(omni.timeline.TimelineEventType.STOP),
            self._on_stop,
        )

    def stop_robot_state_publisher(self) -> None:
        proc = self._rsp_proc
        self._rsp_proc = None
        params_path = self._rsp_params_path
        self._rsp_params_path = ""
        if proc is not None:
            try:
                if proc.poll() is None:
                    try:
                        os.killpg(proc.pid, signal.SIGTERM)
                    except (ProcessLookupError, PermissionError, OSError):
                        proc.terminate()
                    try:
                        proc.wait(timeout=3.0)
                    except subprocess.TimeoutExpired:
                        try:
                            os.killpg(proc.pid, signal.SIGKILL)
                        except (ProcessLookupError, PermissionError, OSError):
                            proc.kill()
                        proc.wait(timeout=2.0)
                carb.log_info("ROS2ControlLaunch: robot_state_publisher stopped")
            except Exception as exc:
                carb.log_warn(f"ROS2ControlLaunch: robot_state_publisher stop failed: {exc}")
        if params_path:
            try:
                os.remove(params_path)
            except OSError:
                pass

    def start_robot_state_publisher(
        self,
        urdf_xml: str,
        namespace: str = "",
        use_sim_time: bool = True,
    ) -> None:
        """Publish link TF from the latched xacro, including fixed frames such as eef.

        joint_state_broadcaster already publishes joint states. This node only
        turns that stream plus the URDF into ``tf`` / ``tf_static``. Isaac keeps
        ``world → odom → base_footprint``; ``base_footprint → base_link`` and
        the arm tree come from this publisher.
        """
        self.stop_robot_state_publisher()
        # A previous Isaac session that was closed/killed leaves its publisher
        # holding a DDS participant; reap it before adding ours.
        _kill_orphan_robot_state_publishers(namespace)
        if not (urdf_xml or "").strip():
            raise RuntimeError("robot_state_publisher: robot_description is empty")

        ns = (namespace or "").strip().strip("/")
        node_name = f"robot_state_publisher_{ns}" if ns else "robot_state_publisher"
        params = {
            "/**": {
                "ros__parameters": {
                    "robot_description": urdf_xml,
                    "publish_frequency": 100.0,
                    "use_tf_static": True,
                    "use_sim_time": bool(use_sim_time),
                }
            }
        }
        fd, params_path = tempfile.mkstemp(
            prefix=f"robot_state_publisher_{ns or 'global'}_", suffix=".yaml"
        )
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            yaml.safe_dump(params, handle, sort_keys=False, allow_unicode=True)
        self._rsp_params_path = params_path

        env = os.environ.copy()
        setup = _resolve_ros_setup(self._ros_setup, env)
        ros_args = [
            "--ros-args",
            "-r",
            f"__node:={node_name}",
        ]
        if ns:
            ros_args.extend(["-r", f"__ns:=/{ns}"])
        # tf2 broadcasters publish absolute /tf. Remap onto this robot's tree.
        ros_args.extend(
            [
                "-r",
                "/tf:=tf",
                "-r",
                "/tf_static:=tf_static",
                "-r",
                "/joint_states:=joint_states",
                "--params-file",
                shlex.quote(params_path),
                "-p",
                f"use_sim_time:={'true' if use_sim_time else 'false'}",
            ]
        )
        inner = "exec ros2 run robot_state_publisher robot_state_publisher " + " ".join(
            ros_args
        )
        if setup:
            _prepare_host_ros_env(env)
            cmd = ["bash", "-c", f'source "{setup}" && {inner}']
        else:
            cmd = ["bash", "-c", inner]

        try:
            self._rsp_proc = subprocess.Popen(
                cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                env=env,
                start_new_session=True,
            )
        except Exception:
            self.stop_robot_state_publisher()
            raise
        carb.log_info(
            f"ROS2ControlLaunch: robot_state_publisher host pid={self._rsp_proc.pid} "
            f"(ns={ns or '(global)'}, node={node_name}, use_sim_time={use_sim_time}) "
            f"params={params_path}"
        )

    def stop_arms_target_manager(self) -> None:
        proc = self._atm_proc
        self._atm_proc = None
        if proc is None:
            return
        try:
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                except (ProcessLookupError, PermissionError, OSError):
                    proc.terminate()
                try:
                    proc.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except (ProcessLookupError, PermissionError, OSError):
                        proc.kill()
                    proc.wait(timeout=2.0)
            carb.log_info("ROS2ControlLaunch: arms_target_manager stopped")
        except Exception as exc:
            carb.log_warn(f"ROS2ControlLaunch: ATM stop failed: {exc}")

    def start_arms_target_manager(self, params_path: str, namespace: str = "") -> None:
        """Spawn ATM as a host OS process on wall clock (not a Kit/sim thread).

        Independent of Isaac ``use_sim_time`` / ``/clock`` so VR and markers do
        not ride the physics step. ``nice`` yields CPU to the sim; Stop still
        tears the process down with the ControllerManager.

        When ``namespace`` is set, ATM joins ``/<ns>`` so relative topics
        (``cmd_vel``, ``fsm_command``, gripper targets, ``tf``) align with the CM.
        Isaac publishes TF on ``/<ns>/tf`` (OG ``nodeNamespace``). ATM/WBC use
        relative ``tf``/``tf_static``; keep ``/tf:=tf`` remaps as belt-and-
        suspenders for any leftover absolute listeners in the process.
        """
        self.stop_arms_target_manager()
        if not params_path or not os.path.isfile(params_path):
            raise RuntimeError(f"ATM params missing: {params_path!r}")

        env = os.environ.copy()
        setup = _resolve_ros_setup(self._ros_setup, env)
        ns = (namespace or "").strip().strip("/")
        node_name = f"arms_target_manager_{ns}" if ns else "arms_target_manager"
        ros_args = [
            "--ros-args",
            "-r",
            f"__node:={node_name}",
        ]
        if ns:
            # Remaps keep any absolute-/tf leftovers on the namespaced tree.
            ros_args.extend(
                [
                    "-r",
                    f"__ns:=/{ns}",
                    "-r",
                    "/tf:=tf",
                    "-r",
                    "/tf_static:=tf_static",
                ]
            )
        ros_args.extend(
            [
                "--params-file",
                shlex.quote(params_path),
                "-p",
                "use_sim_time:=false",
            ]
        )
        # Host bash + sourced workspace: Kit PYTHONPATH must not shadow rclpy.
        inner = (
            "exec nice -n 10 ros2 run arms_target_manager arms_target_manager_node "
            + " ".join(ros_args)
        )
        if setup:
            _prepare_host_ros_env(env)
            cmd = ["bash", "-c", f'source "{setup}" && {inner}']
        else:
            cmd = ["bash", "-c", inner]

        self._atm_proc = subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            env=env,
            start_new_session=True,
        )
        carb.log_info(
            f"ROS2ControlLaunch: arms_target_manager host pid={self._atm_proc.pid} "
            f"(wall-clock, nice=10, ns={ns or '(global)'}, node={node_name}) "
            f"params={params_path}"
        )

    def _on_stop(self, _event) -> None:
        # Ignore Stop while a background activate is in flight — pausing the
        # timeline (or transient Stop events) must not tear down the CM mid-switch.
        if self._activate_thread is not None and not self._activate_done:
            carb.log_warn("ROS2ControlLaunch: ignoring Stop during activate")
            return
        # Bump the generation before kill so a late communicate() cannot publish
        # its payload into the next Play.
        self.cancel_emit()
        self.stop_robot_state_publisher()
        self.stop_arms_target_manager()
        self._description_publisher.stop()
        if self._prim_path:
            try:
                Ros2ControlManager.teardown(self._prim_path)
            except Exception as exc:
                carb.log_warn(f"ROS2ControlLaunch teardown: {exc}")
            self._prim_path = ""
        self._activate_thread = None
        self._activate_error = None
        self._activate_done = False
        self._activate_t0 = 0.0
        self._atm_params_path = ""
        self._needs_reconfigure = True

    def launch_emit(self, cmd: list[str], env: dict) -> None:
        """Fork emit_control and wait for it on a daemon thread.

        ``Popen`` runs on the caller (Kit main thread) so Stop can signal the
        process group even if the waiter has not been scheduled yet. The child
        does the slow xacro work; this call returns as soon as the process exists.
        """
        with self._emit_lock:
            generation = self._emit_generation
        proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            env=env,
            start_new_session=True,
        )
        worker = threading.Thread(
            target=self._emit_worker,
            args=(generation, proc),
            name="fasim_ros2_emit",
            daemon=True,
        )
        with self._emit_lock:
            if generation != self._emit_generation:
                _signal_process_group(proc)
                raise RuntimeError("ROS2ControlLaunch: emit cancelled before start")
            self._emit_proc = proc
            self._emit_thread = worker
            self._emit_done = False
            self._emit_error = None
            self._emit_payload = None
            self._emit_stderr = ""
            self._emit_t0 = time.monotonic()
        worker.start()

    def _emit_worker(self, generation: int, proc: subprocess.Popen) -> None:
        stderr_text = ""
        payload: dict | None = None
        error: str | None = None
        try:
            stdout, stderr = proc.communicate()
            stderr_text = stderr or ""
            payload = _parse_emit_result(proc.returncode, stdout or "", stderr_text)
        except Exception as exc:
            error = str(exc)
        with self._emit_lock:
            if generation != self._emit_generation:
                return
            self._emit_stderr = stderr_text
            self._emit_payload = payload
            self._emit_error = error
            self._emit_done = True

    def cancel_emit(self) -> None:
        """Stop an in-flight emit_control and drop any late result."""
        with self._emit_lock:
            self._emit_generation += 1
            proc = self._emit_proc
            thread = self._emit_thread
        if proc is not None:
            _signal_process_group(proc)
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)
            if thread.is_alive() and proc is not None:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError, OSError):
                    try:
                        proc.kill()
                    except Exception:
                        pass
                thread.join(timeout=1.0)
                if thread.is_alive():
                    carb.log_warn(
                        "ROS2ControlLaunch: emit thread still running after SIGKILL"
                    )
        self._reset_emit_slot()
        self._emitted_with_gripper = False
        self._force_disable_gripper = False
        self._gripper_reemit_used = False

    def _reset_emit_slot(self) -> None:
        """Forget the finished emit so a re-emit (or the next Play) can start."""
        with self._emit_lock:
            self._emit_thread = None
            self._emit_proc = None
            self._emit_done = False
            self._emit_payload = None
            self._emit_error = None
            self._emit_stderr = ""

    def start_activate(self, controllers: list[str], namespace: str) -> None:
        self._activate_error = None
        self._activate_done = False
        self._activate_t0 = time.monotonic()

        def _worker() -> None:
            try:
                activate_controllers(controllers, namespace=namespace)
            except Exception as exc:
                self._activate_error = str(exc)
            finally:
                self._activate_done = True

        self._activate_thread = threading.Thread(
            target=_worker,
            name="fasim_ros2_activate",
            daemon=True,
        )
        self._activate_thread.start()


def _find_workspace_setup(ament_prefix_path: str) -> str:
    """Deprecated alias; see :func:`fasim.ros2.nodes.host_ros.find_workspace_setup`."""
    return find_workspace_setup(ament_prefix_path)


def _resolve_ros_setup(ros_setup: str, env: dict) -> str:
    """Deprecated alias; see :func:`fasim.ros2.nodes.host_ros.resolve_ros_setup`."""
    return resolve_ros_setup(ros_setup, env)


def _prepare_host_ros_env(env: dict) -> None:
    """Deprecated alias; see :func:`fasim.ros2.nodes.host_ros.prepare_host_ros_env`."""
    prepare_host_ros_env(env)


def _proc_parent_name(ppid: int) -> str:
    try:
        with open(f"/proc/{ppid}/comm", encoding="utf-8", errors="replace") as handle:
            return handle.read().strip()
    except OSError:
        return ""


def _kill_orphan_robot_state_publishers(namespace: str) -> None:
    """Kill robot_state_publisher trees left behind by a closed Isaac session.

    Closing the window / killing Kit skips the timeline STOP handler, so the host
    ``ros2 run robot_state_publisher`` keeps its CycloneDDS participant. Enough
    leaks and new nodes fail with "Failed to find a free participant index for
    domain 0". Only orphans (reparented to init/systemd) are touched.
    """
    marker = f"robot_state_publisher_{namespace or 'global'}_"
    killed: list[int] = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        try:
            with open(f"/proc/{pid}/stat", encoding="utf-8", errors="replace") as handle:
                stat_line = handle.read()
            ppid = int(stat_line.rsplit(")", 1)[1].split()[1])
        except (OSError, IndexError, ValueError):
            continue
        if ppid != 1 and _proc_parent_name(ppid) not in ("systemd", "init"):
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as handle:
                cmdline = handle.read().replace(b"\0", b" ").decode("utf-8", "replace")
        except OSError:
            continue
        if "robot_state_publisher" not in cmdline or marker not in cmdline:
            continue
        try:
            os.killpg(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError, OSError):
            continue
        killed.append(pid)
    if killed:
        carb.log_warn(
            "ROS2ControlLaunch: killed orphan robot_state_publisher from a previous session: "
            + ", ".join(str(pid) for pid in killed)
        )


def _emit_cache_dir() -> str:
    """Disk cache for emit_control. Empty string disables.

    ``FASIM_EMIT_CACHE_DIR`` overrides ``/tmp/fasim/emit_control``. Set the
    variable to an empty string to skip the cache.
    """
    if "FASIM_EMIT_CACHE_DIR" in os.environ:
        return os.path.expanduser(os.environ["FASIM_EMIT_CACHE_DIR"].strip())
    return "/tmp/fasim/emit_control"


def _signal_process_group(proc: subprocess.Popen) -> None:
    """Deprecated alias; see :func:`fasim.ros2.nodes.host_ros.signal_process_group`."""
    signal_process_group(proc)


def _parse_emit_result(returncode: int, stdout: str, stderr: str) -> dict:
    if returncode != 0:
        detail = (stderr or stdout or "").strip()
        raise RuntimeError(f"emit_control exited {returncode}: {detail}")
    lines = [line.strip() for line in (stdout or "").splitlines() if line.strip()]
    if not lines:
        raise RuntimeError("emit_control produced no stdout JSON")
    try:
        payload = json.loads(lines[-1])
    except json.JSONDecodeError as exc:
        raise RuntimeError(f"emit_control JSON parse failed: {lines[-1]!r}") from exc
    if not isinstance(payload, dict) or "yaml_path" not in payload or "activate" not in payload:
        raise RuntimeError(f"emit_control payload missing keys: {payload!r}")
    return payload


def _build_emit_popen_args(
    *,
    robot: str,
    robot_type: str,
    mode: str,
    profile: str,
    enable_gripper: bool,
    ros_setup: str,
    namespace: str = "",
    update_rate: int = 0,
    left_type: str = "",
    right_type: str = "",
    enable_arms_target_manager: bool = True,
    arms: str = "",
    isaac_prim_path: str = "",
    info_file: str = "",
) -> tuple[list[str], dict]:
    """Build the host command for emit_control. Does not start the process.

    Copies ``os.environ`` after ``ensure_isaac_ros2_library_path()`` so the child
    does not race Kit's process-wide environment.
    """
    if not os.path.isfile(_EMIT_SCRIPT):
        raise RuntimeError(f"emit_control.py not found: {_EMIT_SCRIPT}")

    args = [
        "--robot",
        robot,
        "--type",
        robot_type or "",
        "--mode",
        mode or "demo",
        "--enable-gripper",
        "true" if enable_gripper else "false",
        "--namespace",
        namespace or "",
        "--left-type",
        left_type or "",
        "--right-type",
        right_type or "",
        "--enable-arms-target-manager",
        "true" if enable_arms_target_manager else "false",
        "--arms",
        arms or "",
        "--isaac-prim-path",
        isaac_prim_path or "",
    ]
    if info_file:
        args.extend(["--info-file", info_file])
    if profile:
        args.extend(["--profile", profile])
    if update_rate and int(update_rate) > 0:
        args.extend(["--update-rate", str(int(update_rate))])
    cache_dir = _emit_cache_dir()
    if cache_dir:
        args.extend(["--cache-dir", cache_dir])

    env = os.environ.copy()
    # Kit / isaac-sim.sh rewrites PYTHONPATH for Omniverse; AMENT_PREFIX_PATH can
    # still be set from a sourced shell while robot_common_launch is no longer
    # importable. Always source install/setup.bash in a host bash so colcon
    # rebuilds PYTHONPATH for emit_control.py.
    python = shutil.which("python3") or sys.executable
    if "isaacsim" in (python or "") or "kit/python" in (python or ""):
        # Prefer system python3 over Kit's interpreter for ROS packages.
        host_python = shutil.which("python3", path="/usr/bin:/bin") or "/usr/bin/python3"
        if os.path.isfile(host_python):
            python = host_python

    setup = _resolve_ros_setup(ros_setup, env)
    if setup:
        # Drop Kit-polluted / post-guard partial prefixes; setup.bash rebuilds ROS paths.
        _prepare_host_ros_env(env)
        cmd = [
            "bash",
            "-c",
            f'source "{setup}" && exec {subprocess.list2cmdline([python, _EMIT_SCRIPT, *args])}',
        ]
    elif env.get("AMENT_PREFIX_PATH"):
        cmd = [python, _EMIT_SCRIPT, *args]
    else:
        raise RuntimeError(
            "Cannot find ros2_ws install/setup.bash; source the workspace or set "
            "inputs:rosSetup (AMENT_PREFIX_PATH alone is not enough inside Kit)"
        )
    return cmd, env


def _kick_emit(db: og.Database, state: OgnROS2ControlLaunchInternalState) -> bool:
    """Resolve inputs and fork emit_control. Returns False when setup must stop."""
    prep_t0 = time.monotonic()
    target_prims = db.inputs.targetPrim
    if not target_prims:
        db.log_error("ROS2ControlLaunch: targetPrim is required")
        state._failed = True
        return False
    if len(target_prims) != 1:
        db.log_error(
            f"ROS2ControlLaunch: exactly one targetPrim is required, got {len(target_prims)}"
        )
        state._failed = True
        return False

    prim_path = str(target_prims[0])
    try:
        robot = _resolve_robot_name(prim_path, str(db.inputs.robot or ""))
        # Mutates process environ; must finish before any emit thread is alive.
        # launch_emit copies the env into the child, so later robots can call this
        # again safely (it is idempotent) before their own Popen.
        ensure_isaac_ros2_library_path()
        update_rate = _isaac_physics_update_rate_hz()
        carb.log_info(
            f"ROS2ControlLaunch: aligning ros2_control update_rate to Isaac physics "
            f"{update_rate} Hz"
        )
        robot_type, left_type, right_type, enable_gripper = _resolve_ee_launch_types(
            prim_path,
            str(db.inputs.type or ""),
            bool(db.inputs.enableGripper),
        )
        if state._force_disable_gripper:
            enable_gripper = False
            carb.log_info(
                "ROS2ControlLaunch: re-emit with enable_gripper=false "
                f"(no USD EE joints under {prim_path!r})"
            )
        namespace = str(db.inputs.namespace or "")
        state._ros_setup = str(db.inputs.rosSetup or "")
        state._namespace = namespace
        state._emitted_with_gripper = bool(enable_gripper)
        enable_atm = (
            bool(getattr(db.inputs, "enableArmsTargetManager", True))
            and not _atm_env_disabled()
        )
        arms = str(getattr(db.inputs, "arms", "") or "").strip()
        import omni.usd

        art_path = _cm_articulation_path(omni.usd.get_context().get_stage(), prim_path)
        info_file = str(getattr(db.inputs, "infoFile", "") or "").strip()
        cmd, env = _build_emit_popen_args(
            robot=robot,
            robot_type=robot_type,
            mode=str(db.inputs.mode or "demo"),
            profile=str(db.inputs.profile or ""),
            enable_gripper=enable_gripper,
            ros_setup=state._ros_setup,
            namespace=namespace,
            update_rate=update_rate,
            left_type=left_type,
            right_type=right_type,
            enable_arms_target_manager=enable_atm,
            arms=arms,
            isaac_prim_path=art_path,
            info_file=info_file,
        )
        state.launch_emit(cmd, env)
    except Exception as exc:
        carb.log_error(f"ROS2ControlLaunch emit start failed for {prim_path!r}: {exc}")
        state._failed = True
        return False

    pid = state._emit_proc.pid if state._emit_proc is not None else "?"
    carb.log_info(
        f"ROS2ControlLaunch: emit started robot={robot!r} ns={namespace!r} "
        f"info_file={info_file!r} pid={pid} (prep {time.monotonic() - prep_t0:.3f}s)"
    )
    return True


def _poll_activation(db: og.Database, state: OgnROS2ControlLaunchInternalState) -> bool:
    """Harvest the activate thread. ATM spawn stays on the Kit thread."""
    if not state._activate_done:
        return True
    elapsed = time.monotonic() - state._activate_t0 if state._activate_t0 else 0.0
    state._activate_thread = None
    if state._activate_error:
        carb.log_error(
            f"ROS2ControlLaunch activate failed for {state._prim_path!r} "
            f"in {elapsed:.2f}s: {state._activate_error}"
        )
        state.stop_robot_state_publisher()
        state.stop_arms_target_manager()
        state._description_publisher.stop()
        if state._prim_path:
            try:
                Ros2ControlManager.teardown(state._prim_path)
            except Exception:
                pass
            state._prim_path = ""
        state._failed = True
        return False
    carb.log_info(
        f"ROS2ControlLaunch: controllers activated for {state._prim_path!r} "
        f"in {elapsed:.2f}s"
    )
    # Controllers active — spawn ATM for VR / interactive markers.
    if state._atm_params_path:
        try:
            state.start_arms_target_manager(
                state._atm_params_path, namespace=state._namespace
            )
        except Exception as exc:
            carb.log_error(
                f"ROS2ControlLaunch: arms_target_manager spawn failed: {exc}"
            )
            state.stop_robot_state_publisher()
            state.stop_arms_target_manager()
            state._description_publisher.stop()
            if state._prim_path:
                try:
                    Ros2ControlManager.teardown(state._prim_path)
                except Exception:
                    pass
                state._prim_path = ""
            state._failed = True
            return False
    db.state.configured = True
    db.outputs.execOut = og.ExecutionAttributeState.ENABLED
    return True


def _install_controller_manager(
    db: og.Database,
    state: OgnROS2ControlLaunchInternalState,
    payload: dict,
    prim_path: str,
) -> str | None:
    """Register the in-process ControllerManager from emit's xacro description.

    Prefer the description package's ``isaac_sim`` / IsaacSimSystem block over
    Isaac's live USD→URDF synth (UsdToUrdfConverter mesh export is ~tens of
    seconds on W2). Returns ``"reemit"`` when the USD has no EE joints but emit
    ran with ``enable_gripper=true``. ``Ros2ControlManager.setup`` stays on the
    caller thread: the ``build_full_urdf`` monkey-patch is not concurrency-safe.
    """
    setup_t0 = time.monotonic()
    _robot_type, _left, _right, enable_gripper = _resolve_ee_launch_types(
        prim_path,
        str(db.inputs.type or ""),
        bool(db.inputs.enableGripper),
    )

    import omni.usd
    import isaacsim.ros2.control.ros2_control_manager as _cm_mod
    import isaacsim.ros2.control.urdf_synth as _urdf_synth
    from xml.etree import ElementTree as ET

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("no active USD stage")

    desc_path = str(payload.get("robot_description_path") or "")
    if not desc_path or not os.path.isfile(desc_path):
        raise RuntimeError(
            "emit_control did not return robot_description_path "
            "(required for IsaacSimSystem CM setup)"
        )
    with open(desc_path, encoding="utf-8") as handle:
        cm_urdf = handle.read()
    if not cm_urdf.strip():
        raise RuntimeError(f"robot_description is empty: {desc_path}")

    # Keep ArtRoot for createArticulationView; joint scope may be the robot Xform
    # when DOFs are siblings (W2). Used only for USD EE discovery / reemit.
    joint_scope = _synth_joint_scope_path(stage, prim_path)
    art_path = _cm_articulation_path(stage, prim_path)
    if joint_scope != prim_path:
        carb.log_info(
            f"ROS2ControlLaunch: USD joint scope {prim_path!r} → {joint_scope!r} "
            "(ArtRoot sibling DOFs)"
        )

    root = ET.fromstring(cm_urdf)
    hw_joints: set[str] = set()
    isaac_blocks = 0
    for rc in root.findall("ros2_control"):
        plugin = (rc.findtext("hardware/plugin") or "").strip()
        if plugin == "isaacsim_ros2_control/IsaacSimSystem":
            isaac_blocks += 1
            for param in rc.findall("hardware/param"):
                if param.get("name") == "prim_path" and (param.text or "").strip() != art_path:
                    carb.log_warn(
                        "ROS2ControlLaunch: rewriting IsaacSimSystem prim_path "
                        f"{(param.text or '').strip()!r} → {art_path!r}"
                    )
                    param.text = art_path
        for jel in rc.findall("joint"):
            name = jel.get("name")
            if name:
                hw_joints.add(name)
    if isaac_blocks == 0:
        raise RuntimeError(
            f"robot_description has no IsaacSimSystem block ({desc_path}). "
            "emit_control must use hardware=isaac_sim."
        )
    if not hw_joints:
        raise RuntimeError(
            f"IsaacSimSystem <ros2_control> has no joints in {desc_path} "
            f"(ArtRoot {prim_path!r})"
        )
    cm_urdf = ET.tostring(root, encoding="unicode")
    if not cm_urdf.lstrip().startswith("<?xml"):
        cm_urdf = '<?xml version="1.0" ?>\n' + cm_urdf

    try:
        safe_ns = (state._namespace or "global").replace("/", "_")
        dump = f"/tmp/fasim_cm_urdf_{os.getpid()}_{safe_ns}.urdf"
        with open(dump, "w", encoding="utf-8") as handle:
            handle.write(cm_urdf)
        carb.log_info(
            f"ROS2ControlLaunch: using xacro IsaacSimSystem URDF ({len(cm_urdf)} bytes) "
            f"→ {dump}"
        )
    except Exception:
        pass

    ee_scope = _ee_joint_scope_path(stage, prim_path, joint_scope)
    usd_ee_names = [p.GetName() for p in _iter_usd_ee_joint_prims(stage, ee_scope)]
    hw_ee = [n for n in hw_joints if _is_ee_joint_name(n)]
    # Align with robot_common_launch: enable_gripper means "detect and
    # spawn hand/gripper controllers". Only fall back to arm-only when
    # the stage itself has no EE DOFs to claim.
    if enable_gripper and not hw_ee and not usd_ee_names:
        carb.log_warn(
            "ROS2ControlLaunch: enableGripper/EE requested but no USD EE joints "
            f"under {ee_scope!r}; skipping hand/gripper controllers "
            f"(hw={sorted(hw_joints)})"
        )
        if (
            state._emitted_with_gripper
            and not state._force_disable_gripper
            and not state._gripper_reemit_used
        ):
            state._force_disable_gripper = True
            state._gripper_reemit_used = True
            carb.log_info(
                "ROS2ControlLaunch: re-running emit_control with enable_gripper=false "
                f"after {time.monotonic() - setup_t0:.2f}s setup"
            )
            return "reemit"
        enable_gripper = False
    elif enable_gripper and usd_ee_names and not hw_ee:
        missing = sorted(set(usd_ee_names) - hw_joints)
        carb.log_error(
            "ROS2ControlLaunch: USD EE joints present but missing from xacro HW "
            f"(usd_ee={usd_ee_names}, missing={missing}). "
            "Hand/gripper activate may fail."
        )
    elif enable_gripper and hw_ee:
        carb.log_info(
            "ROS2ControlLaunch: EE joints in xacro HW: " + ", ".join(sorted(hw_ee))
        )

    namespace = str(db.inputs.namespace or "")
    enable_atm = (
        bool(getattr(db.inputs, "enableArmsTargetManager", True))
        and not _atm_env_disabled()
    )
    yaml_path = payload["yaml_path"]
    hand_controllers = list(payload.get("hand_controllers") or [])
    atm_params = str(payload.get("arms_target_manager_params") or "")
    state._atm_params_path = atm_params if enable_atm else ""
    state._namespace = namespace
    if hand_controllers:
        carb.log_info(
            "ROS2ControlLaunch: hand/gripper controllers (robot_common_launch detect): "
            + ", ".join(hand_controllers)
        )
    elif enable_gripper:
        carb.log_warn(
            "ROS2ControlLaunch: enable_gripper=true but detect_controllers "
            "found no hand/gripper (check type/xacro robot_description joints)"
        )
    if enable_atm and not atm_params:
        carb.log_warn(
            "ROS2ControlLaunch: enableArmsTargetManager=true but emit_control "
            "did not return arms_target_manager_params (VR teleop unavailable)"
        )
    elif enable_atm and atm_params:
        carb.log_info(
            f"ROS2ControlLaunch: ATM params ready ({atm_params}); "
            "will spawn after controller activate"
        )
    if not os.path.isfile(yaml_path):
        raise RuntimeError(f"merged YAML missing: {yaml_path}")

    _orig_cm = _cm_mod.build_full_urdf
    _orig_synth = _urdf_synth.build_full_urdf

    def _build_fixed(stage_arg, target, sensor_overlay_urdf_path=None):
        # Prefer emit xacro; fall back to live synth only for unexpected targets.
        if str(target) in (prim_path, joint_scope, art_path) and sensor_overlay_urdf_path is None:
            return cm_urdf
        carb.log_warn(
            f"ROS2ControlLaunch: unexpected build_full_urdf target={target!r}; "
            "falling back to USD synth"
        )
        scope = _synth_joint_scope_path(stage_arg, str(target))
        raw = _orig_synth(
            stage_arg,
            scope,
            sensor_overlay_urdf_path=sensor_overlay_urdf_path,
        )
        fixed, _, _ = _fix_synth_urdf(stage_arg, scope, raw)
        return fixed

    _cm_mod.build_full_urdf = _build_fixed
    _urdf_synth.build_full_urdf = _build_fixed
    try:
        # Extension reload / ignored Stop-during-activate can leave a live
        # CM while node state is fresh (_prim_path empty). Tear down any
        # stale registration before setup so we never hit "already registered".
        try:
            Ros2ControlManager.teardown(art_path)
        except Exception:
            pass
        # isaac_sim / IsaacSimSystem always follows Isaac /clock (仿真时钟).
        # Pin may be left false by mistake; still force True for in-process CM.
        use_sim_time = True
        if not bool(db.inputs.useSimTime):
            carb.log_warn(
                "ROS2ControlLaunch: inputs:useSimTime=false ignored for "
                "hardware=isaac_sim (ControllerManager requires /clock)"
            )
        Ros2ControlManager.setup(
            prim_path=art_path,
            controller_config=yaml_path,
            urdf_path=None,
            namespace=namespace,
            publish_robot_description=False,
            use_sim_time=use_sim_time,
        )
    finally:
        _cm_mod.build_full_urdf = _orig_cm
        _urdf_synth.build_full_urdf = _orig_synth
    state._prim_path = art_path

    if bool(getattr(db.inputs, "publishRobotDescription", True)):
        # Same xacro feeds CM and /robot_description — no second TopicBased reload.
        urdf_xml = cm_urdf
        state.start_robot_state_publisher(
            urdf_xml,
            namespace=namespace,
            use_sim_time=True,
        )
        ns_prefix = f"/{namespace.strip('/')}" if namespace.strip("/") else ""
        if state._rsp_proc is None:
            state._description_publisher.start(urdf_xml, namespace=namespace)
            source = "fasim latch (rsp unavailable)"
        else:
            source = "robot_state_publisher"
        carb.log_info(
            f"ROS2ControlLaunch: robot_common_launch description on "
            f"{ns_prefix}/robot_description via {source} "
            f"({len(urdf_xml)} bytes, enable_gripper={enable_gripper}, "
            f"hw_joints={sorted(hw_joints)})"
        )

    carb.log_info(
        f"ROS2ControlLaunch: xacro+setup finished for {prim_path!r} "
        f"in {time.monotonic() - setup_t0:.2f}s"
    )
    return None


def _harvest_emit(db: og.Database, state: OgnROS2ControlLaunchInternalState) -> bool:
    """Main-thread synth + CM setup once emit_control has exited."""
    thread = state._emit_thread
    if thread is not None:
        thread.join(timeout=0.0)
    with state._emit_lock:
        payload = state._emit_payload
        error = state._emit_error
        stderr = state._emit_stderr
        emit_t0 = state._emit_t0
    elapsed = time.monotonic() - emit_t0 if emit_t0 else 0.0
    if stderr:
        for line in stderr.splitlines():
            carb.log_info(f"emit_control: {line}")
    if error or payload is None:
        carb.log_error(
            f"ROS2ControlLaunch emit failed ns={state._namespace!r} "
            f"in {elapsed:.2f}s: {error or 'empty payload'}"
        )
        state._failed = True
        state._reset_emit_slot()
        return False
    carb.log_info(
        f"ROS2ControlLaunch: emit finished ns={state._namespace!r} in {elapsed:.2f}s"
    )

    prim_path = ""
    try:
        target_prims = db.inputs.targetPrim
        prim_path = str(target_prims[0]) if target_prims else ""
        if not prim_path:
            raise RuntimeError("ROS2ControlLaunch: targetPrim is required")
        action = _install_controller_manager(db, state, payload, prim_path)
    except Exception as exc:
        carb.log_error(f"ROS2ControlLaunch setup failed for {prim_path!r}: {exc}")
        state.stop_robot_state_publisher()
        state.stop_arms_target_manager()
        state._description_publisher.stop()
        # Always tear down the intended prim — setup may have failed before
        # state._prim_path was assigned (e.g. already-registered after reload).
        for path in {p for p in (prim_path, state._prim_path) if p}:
            try:
                Ros2ControlManager.teardown(path)
            except Exception:
                pass
        state._prim_path = ""
        state._atm_params_path = ""
        state._failed = True
        state._reset_emit_slot()
        return False

    if action == "reemit":
        state._reset_emit_slot()
        return _kick_emit(db, state)

    state.start_activate(list(payload["activate"]), namespace=state._namespace)
    return True


class OgnROS2ControlLaunch:
    @staticmethod
    def internal_state() -> OgnROS2ControlLaunchInternalState:
        return OgnROS2ControlLaunchInternalState()

    @staticmethod
    def compute(db: og.Database) -> bool:
        state = db.per_instance_state
        state.ensure_timeline_subscription()

        if state._needs_reconfigure:
            db.state.configured = False
            state._failed = False
            state._needs_reconfigure = False

        if db.state.configured:
            return True
        if state._failed:
            return False

        # Activation runs off-thread so physics post-step can keep updating the CM.
        if state._activate_thread is not None:
            return _poll_activation(db, state)

        # OnPlaybackTick calls compute every frame until configured. The first
        # tick only forks emit_control (so sibling robots start together); later
        # ticks either wait or run the main-thread synth + CM setup.
        if not state._emit_done:
            if state._emit_thread is None:
                return _kick_emit(db, state)
            return True

        return _harvest_emit(db, state)
