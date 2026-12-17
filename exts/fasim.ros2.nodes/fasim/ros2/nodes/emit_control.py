#!/usr/bin/env python3
"""Merge quick-start ros2_control YAML for Isaac's in-process ControllerManager.

Runs under the host ROS Python (source ros2_ws first). Stdout is a single JSON
object with yaml_path and activate; diagnostics go to stderr.
"""

from __future__ import annotations

import argparse
import copy
import errno
import hashlib
import json
import os
import shutil
import sys
import time


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", required=True, help="Robot name without _description")
    parser.add_argument("--type", default="", dest="robot_type", help="ros2_control type key")
    parser.add_argument(
        "--left-type",
        default="",
        dest="left_type",
        help="Per-side EEF type (robot_common_launch left_type); from Isaac EE_Left",
    )
    parser.add_argument(
        "--right-type",
        default="",
        dest="right_type",
        help="Per-side EEF type (robot_common_launch right_type); from Isaac EE_Right",
    )
    parser.add_argument(
        "--mode",
        default="demo",
        choices=("demo", "split_body", "full_body"),
        help="Which controllers to activate",
    )
    parser.add_argument("--profile", default="", help="Optional robot profile YAML path")
    parser.add_argument(
        "--enable-gripper",
        default="true",
        choices=("true", "false", "1", "0", "yes", "no"),
        help="Include hand/gripper controllers when present",
    )
    parser.add_argument(
        "--enable-body",
        default="true",
        choices=("true", "false", "1", "0", "yes", "no"),
        help="Include body/head controllers in split_body mode",
    )
    parser.add_argument(
        "--namespace",
        default="",
        help="ROS namespace for controller_manager (rewrites YAML key to /ns/controller_manager)",
    )
    parser.add_argument(
        "--update-rate",
        type=int,
        default=0,
        help=(
            "Override controller_manager and controller update_rate (Hz). "
            "Use Isaac physics rate (1/dt). 0 keeps YAML values."
        ),
    )
    parser.add_argument(
        "--enable-arms-target-manager",
        default="true",
        choices=("true", "false", "1", "0", "yes", "no"),
        help="Emit merged params YAML for arms_target_manager_node (VR / marker teleop).",
    )
    parser.add_argument(
        "--arms",
        default="",
        help="robot_common_launch arms xacro key (e.g. piper, h, l, x). Empty: xacro default.",
    )
    parser.add_argument(
        "--info-file",
        default="",
        dest="info_file",
        help=(
            "Override the OCS2 .info basename used by the main controller "
            "(e.g. fixed_base_tcp disables chassis planning in full_body). "
            "Empty keeps the robot description default."
        ),
    )
    parser.add_argument(
        "--cache-dir",
        default="",
        help=(
            "Directory for emit artifacts keyed by args + package mtimes. "
            "Empty disables the cache. Hits print the cached JSON and skip xacro."
        ),
    )
    parser.add_argument(
        "--isaac-prim-path",
        default="",
        help=(
            "USD ArticulationRoot path for isaacsim_ros2_control/IsaacSimSystem "
            "(xacro arg isaac_prim_path). Required for FaSim in-process CM."
        ),
    )
    return parser.parse_args(argv)


def _as_bool(value: str) -> bool:
    return str(value).strip().lower() in ("true", "1", "yes")


def _apply_update_rate(config: dict, rate: int) -> None:
    """Force CM + any controller that declares update_rate to ``rate`` Hz."""
    rate = int(rate)
    if rate <= 0:
        return
    for key, section in config.items():
        if not isinstance(section, dict):
            continue
        params = section.setdefault("ros__parameters", {})
        if not isinstance(params, dict):
            continue
        short = str(key).rstrip("/").split("/")[-1]
        if short == "controller_manager" or "update_rate" in params:
            params["update_rate"] = rate
    print(f"[INFO] Overriding update_rate -> {rate} Hz (Isaac physics aligned)", file=sys.stderr)


def _deep_set_params(config: dict, controller: str, params: dict) -> None:
    section = config.setdefault(controller, {})
    ros_params = section.setdefault("ros__parameters", {})
    ros_params.update(params)


def _resolve_planning_robot_name(
    config: dict,
    controller_key: str,
    robot_name: str,
    robot_variant: str,
    robot_arms: str,
) -> str:
    from robot_common_launch.common.launch_arg_utils import (
        planning_robot_for_arm_family,
        robot_xacro_declares_arg,
    )

    planning_robot_name = robot_name
    try:
        config_robot_name = (
            config.get(controller_key, {}).get("ros__parameters", {}).get("robot_name")
        )
        if config_robot_name:
            planning_robot_name = config_robot_name
    except Exception:
        pass

    if controller_key == "ocs2_arm_controller" and not robot_xacro_declares_arg(
        robot_name, "topology"
    ):
        family_key = str(robot_arms or robot_variant or "").strip()
        variant_robot_name = planning_robot_for_arm_family(family_key)
        if variant_robot_name and variant_robot_name != planning_robot_name:
            print(
                f"[INFO] Arm family '{family_key}' selects planning robot "
                f"'{variant_robot_name}' (config requested: {planning_robot_name})",
                file=sys.stderr,
            )
            planning_robot_name = variant_robot_name
    return planning_robot_name


_DEFAULT_GRIPPER_FORCE_THRESHOLD = 20.0
_DEFAULT_GRIPPER_FORCE_FEEDBACK_RATIO = 0.1


def _urdf_effort_state_joints(urdf_xml: str) -> set[str]:
    """Return joint names that declare ``<state_interface name="effort"/>`` in ``<ros2_control>``."""
    import xml.etree.ElementTree as ET

    if not urdf_xml:
        return set()
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError:
        return set()
    effort_joints: set[str] = set()
    for rc in root.findall("ros2_control"):
        for joint in rc.findall("joint"):
            jname = str(joint.get("name") or "").strip()
            if not jname:
                continue
            for si in joint.findall("state_interface"):
                if str(si.get("name") or "").strip() == "effort":
                    effort_joints.add(jname)
                    break
    return effort_joints


def _soft_stop_env_settings() -> tuple[bool, float, float]:
    """Read ``FASIM_GRIPPER_*`` env overrides for simulation gripper soft-stop defaults."""
    raw_en = os.environ.get("FASIM_GRIPPER_SOFT_STOP", "1").strip().lower()
    enabled = raw_en not in ("0", "false", "no", "off")
    try:
        threshold = float(
            os.environ.get("FASIM_GRIPPER_FORCE_THRESHOLD", str(_DEFAULT_GRIPPER_FORCE_THRESHOLD))
            or _DEFAULT_GRIPPER_FORCE_THRESHOLD
        )
    except ValueError:
        threshold = _DEFAULT_GRIPPER_FORCE_THRESHOLD
    try:
        ratio = float(
            os.environ.get(
                "FASIM_GRIPPER_FORCE_FEEDBACK_RATIO",
                str(_DEFAULT_GRIPPER_FORCE_FEEDBACK_RATIO),
            )
            or _DEFAULT_GRIPPER_FORCE_FEEDBACK_RATIO
        )
    except ValueError:
        ratio = _DEFAULT_GRIPPER_FORCE_FEEDBACK_RATIO
    ratio = max(0.0, min(1.0, ratio))
    return enabled, threshold, ratio


def _apply_sim_gripper_soft_stop_defaults(config: dict, urdf_xml: str) -> list[str]:
    """Inject default soft-stop params for unconfigured AdaptiveGripperControllers."""
    enabled, force_threshold, force_feedback_ratio = _soft_stop_env_settings()
    if not enabled or not isinstance(config, dict):
        return []
    effort_joints = _urdf_effort_state_joints(urdf_xml)
    if not effort_joints:
        return []

    cm_section = None
    for key, val in config.items():
        if key == "controller_manager" or key.endswith("/controller_manager"):
            if isinstance(val, dict):
                cm_section = val
                break
    cm_params = cm_section.get("ros__parameters") if isinstance(cm_section, dict) else None
    if not isinstance(cm_params, dict):
        return []

    modified: list[str] = []
    for ctrl_name, meta in cm_params.items():
        if not isinstance(meta, dict):
            continue
        ctrl_type = str(meta.get("type") or "").strip()
        if not ctrl_type.endswith("AdaptiveGripperController"):
            continue
        section = config.get(ctrl_name)
        if section is None:
            for key, val in config.items():
                if key.rsplit("/", 1)[-1] == ctrl_name and isinstance(val, dict):
                    section = val
                    break
        if not isinstance(section, dict):
            continue
        params = section.setdefault("ros__parameters", {})
        if not isinstance(params, dict):
            continue
        if "force_threshold" in params or "force_feedback_ratio" in params:
            continue
        joint_name = str(params.get("joint") or "gripper_joint").strip()
        if joint_name not in effort_joints:
            continue
        params["use_effort_interface"] = True
        params["force_threshold"] = force_threshold
        params["force_feedback_ratio"] = force_feedback_ratio
        params["require_closing_effort_sign"] = True
        modified.append(str(ctrl_name))
        print(
            f"[INFO] Sim gripper soft-stop default: {ctrl_name} "
            f"(joint={joint_name}, force_threshold={force_threshold:g}, "
            f"force_feedback_ratio={force_feedback_ratio:g})",
            file=sys.stderr,
        )
    return modified


def _ft_sides_enabled(launch_configurations: dict, profile_path: str) -> tuple[bool, bool]:
    import yaml

    ft: dict[str, str] = {}
    for side in ("left", "right"):
        key = f"{side}_ft"
        val = str(launch_configurations.get(f"hardware_{key}", "") or "").strip()
        if val:
            ft[key] = val

    if profile_path and os.path.isfile(profile_path):
        with open(profile_path, encoding="utf-8") as handle:
            raw = yaml.safe_load(handle) or {}
        hw = raw.get("hardware")
        if isinstance(hw, dict):
            for side in ("left", "right"):
                key = f"{side}_ft"
                if key not in ft and hw.get(key) is not None:
                    ft[key] = str(hw[key]).strip()

    def enabled(key: str) -> bool:
        val = str(ft.get(key, "") or "").strip().lower()
        return bool(val) and val != "none"

    return enabled("left_ft"), enabled("right_ft")


def _unwrap_ros_params(data: dict) -> dict:
    """Flatten ``/**`` / ``ros__parameters`` YAML shapes into a flat param dict."""
    if not isinstance(data, dict):
        return {}
    if "/**" in data and isinstance(data["/**"], dict):
        nested = data["/**"]
        params = nested.get("ros__parameters")
        return dict(params) if isinstance(params, dict) else dict(nested)
    if "ros__parameters" in data and isinstance(data["ros__parameters"], dict):
        return dict(data["ros__parameters"])
    for value in data.values():
        if isinstance(value, dict) and isinstance(value.get("ros__parameters"), dict):
            return dict(value["ros__parameters"])
    return dict(data)


def _write_arms_target_manager_params(param_sources: list, extras: dict) -> str:
    """Merge prepare_arms_target_manager_parameters sources + extras into one params file."""
    import tempfile

    import yaml

    merged: dict = {}
    for src in param_sources:
        if isinstance(src, str):
            if not os.path.isfile(src):
                continue
            with open(src, encoding="utf-8") as handle:
                merged.update(_unwrap_ros_params(yaml.safe_load(handle) or {}))
        elif isinstance(src, dict):
            merged.update(src)
    merged.update(extras)
    payload = {"/**": {"ros__parameters": merged}}
    fd, path = tempfile.mkstemp(prefix="arms_target_manager_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as handle:
        yaml.safe_dump(payload, handle, default_flow_style=False, allow_unicode=True)
    return path


def _prepare_arms_target_manager_yaml(
    *,
    config: dict,
    mode: str,
    planning_robot_name: str,
    hand_controllers: list[str],
) -> str | None:
    """Mirror demo/split_body/full_body.launch ATM Node parameters → temp YAML path."""
    from robot_common_launch import (
        extract_info_file_name_from_config,
        get_robot_package_path,
        parse_task_info,
        prepare_arms_target_manager_parameters,
    )

    info_file_name = extract_info_file_name_from_config(config, launch_mode=mode)
    robot_pkg_path = get_robot_package_path(planning_robot_name)
    if not robot_pkg_path:
        print(
            f"[WARN] ATM: no description package for planning robot "
            f"'{planning_robot_name}'",
            file=sys.stderr,
        )
        return None

    task_file_path = os.path.join(
        robot_pkg_path, "config", "ocs2", f"{info_file_name}.info"
    )
    if not os.path.isfile(task_file_path):
        print(f"[WARN] ATM: task file missing: {task_file_path}", file=sys.stderr)
        return None
    print(f"[INFO] ATM task file: {task_file_path}", file=sys.stderr)

    marker_fixed_frame = None
    wbc_available = False
    # Wall clock: ATM is a host process for VR/markers; do not gate on Isaac /clock.
    extras: dict = {"use_sim_time": False}
    if mode == "full_body":
        cm_params = (
            config.get("controller_manager", {}).get("ros__parameters", {})
            if isinstance(config.get("controller_manager"), dict)
            else {}
        )
        wbc_cfg = cm_params.get("ocs2_wbc_controller", {})
        wbc_type = wbc_cfg.get("type", "") if isinstance(wbc_cfg, dict) else ""
        wbc_available = wbc_type == "ocs2_wbc_controller/Ocs2WbcController"
        if wbc_available:
            # WBC EE targets are world-framed. Force both marker + control base so a
            # wrong .info (e.g. arms-only task.info with baseFrame=torso_link) cannot
            # leave ATM publishing chassis-offset continuous targets (G1D/W2 mobile).
            marker_fixed_frame = "world"
            extras["control_base_frame"] = "world"
        else:
            _dual, control_base_frame, auto_marker = parse_task_info(task_file_path)
            marker_fixed_frame = auto_marker or control_base_frame
        extras["enable_movej_cartesian_markers"] = not wbc_available
        extras["enable_wbc_head_tracking_marker"] = wbc_available
        print(
            f"[INFO] ATM full_body: wbc_available={wbc_available} "
            f"marker_fixed_frame={marker_fixed_frame!r} "
            f"control_base_frame_override={extras.get('control_base_frame')!r}",
            file=sys.stderr,
        )

    arms_params = prepare_arms_target_manager_parameters(
        task_file_path=task_file_path,
        config_file_path=None,
        hand_controllers=hand_controllers or None,
        marker_fixed_frame=marker_fixed_frame,
    )
    if not arms_params:
        print("[WARN] ATM: prepare_arms_target_manager_parameters returned empty", file=sys.stderr)
        return None

    path = _write_arms_target_manager_params(arms_params, extras)
    print(f"[INFO] ATM params YAML: {path}", file=sys.stderr)
    return path


def emit(args: argparse.Namespace) -> dict:
    from robot_common_launch import (
        build_planning_urdf_launch_params,
        detect_controllers,
        get_ros2_control_robot_description,
        load_robot_config,
        load_robot_profile,
        resolve_control_patch,
        resolve_control_sides,
        resolve_robot_arms,
        resolve_robot_variant,
        write_temp_ros2_control_yaml,
    )
    from robot_common_launch.common.launch_arg_utils import (
        planning_robot_for_arm_family,
        robot_xacro_declares_arg,
    )

    robot_name = args.robot.strip()
    robot_type = (args.robot_type or "").strip()
    left_type = (getattr(args, "left_type", None) or "").strip()
    right_type = (getattr(args, "right_type", None) or "").strip()
    mode = args.mode
    profile_path = (args.profile or "").strip()
    enable_gripper = _as_bool(args.enable_gripper)
    enable_body = _as_bool(args.enable_body)
    # In-process CM: IsaacSimSystem in xacro (not TopicBased / not USD synth).
    hardware = "isaac_sim"
    # Reuse existing config/ros2_control/isaac.yaml overlays when present.
    hardware_yaml = "isaac"
    isaac_prim_path = (getattr(args, "isaac_prim_path", None) or "").strip()
    if not isaac_prim_path:
        raise RuntimeError(
            "emit_control --isaac-prim-path is required for hardware=isaac_sim "
            "(ArticulationRoot for IsaacSimSystem)"
        )

    arms = (getattr(args, "arms", None) or "").strip()
    launch_configurations: dict[str, str] = {
        "robot": robot_name,
        "type": robot_type,
        "hardware": hardware,
        "isaac_prim_path": isaac_prim_path,
    }
    if left_type:
        launch_configurations["left_type"] = left_type
    if right_type:
        launch_configurations["right_type"] = right_type
    if arms:
        launch_configurations["arms"] = arms
    if profile_path:
        launch_configurations["robot_profile"] = profile_path

    profile = load_robot_profile(profile_path) if profile_path else {}
    control_left, control_right = resolve_control_sides(launch_configurations, profile)
    control_patch = resolve_control_patch(profile)
    robot_arms = resolve_robot_arms(launch_configurations, profile, robot_name=robot_name)
    if robot_arms and not str(launch_configurations.get("arms") or "").strip():
        launch_configurations["arms"] = robot_arms
        print(f"[INFO] Using robot xacro default arms '{robot_arms}'", file=sys.stderr)
    robot_variant = resolve_robot_variant(
        launch_configurations, profile, robot_name=robot_name
    )

    arm_family = robot_arms or robot_variant
    variant_arm_robot = planning_robot_for_arm_family(arm_family)
    if variant_arm_robot and not robot_xacro_declares_arg(robot_name, "topology"):
        control_patch = copy.deepcopy(control_patch)
        arm_params = control_patch.setdefault("ocs2_arm_controller", {}).setdefault(
            "ros__parameters", {}
        )
        arm_params["robot_name"] = variant_arm_robot

    config, _path, _meta = load_robot_config(
        robot_name,
        "ros2_control",
        robot_type,
        control_left=control_left,
        control_right=control_right,
        control_patch=control_patch,
        robot_variant=robot_variant,
        hardware=hardware_yaml,
    )
    if not config:
        raise RuntimeError(f"No ros2_control config for robot '{robot_name}'")

    # Optional override: point the main controller at a different OCS2 .info.
    # ``fixed_base_tcp`` (manipulatorModelType 0) removes the virtual chassis DOFs,
    # so WBC plans body/arms only and the base no longer drifts.
    info_override = str(getattr(args, "info_file", "") or "").strip()
    if info_override:
        target_ctrl = "ocs2_wbc_controller" if mode == "full_body" else "ocs2_arm_controller"
        section = config.get(target_ctrl)
        if not isinstance(section, dict):
            print(
                f"[WARN] --info-file given but config has no {target_ctrl!r} section",
                file=sys.stderr,
            )
        else:
            params = section.setdefault("ros__parameters", {})
            prev = params.get("info_file_name")
            params["info_file_name"] = info_override
            print(
                f"[INFO] OCS2 info override: {target_ctrl}.info_file_name "
                f"{prev!r} -> {info_override!r}",
                file=sys.stderr,
            )
            # 固定基座 info 与 BASE_LOCK 是两套不同的机制，混用会把控制器搞成
            # 「没有底盘自由度却收到锁底盘命令」，表现为 arm enable 永不释放。
            if "fixed_base" in info_override and mode == "full_body":
                print(
                    "[WARN] full_body + fixed_base info: 规划里没有虚拟底盘自由度 "
                    "(basePlan=0)，运行时的 BASE_LOCK 将无所约束，且 MPC 容易输出"
                    "无法收敛的关节速度导致 LEFT/RIGHT_ARM_ENABLE 卡在 "
                    "WAITING_FOR_ENABLE_POLICY。如果只是想锁底盘，请用 "
                    "mobile_base_tcp + BASE_LOCK。",
                    file=sys.stderr,
                )

    if mode in ("demo", "split_body"):
        main_controller = "ocs2_arm_controller"
        planning_scope = "arms"
    else:
        main_controller = "ocs2_wbc_controller"
        planning_scope = "full"

    planning_robot_name = _resolve_planning_robot_name(
        config,
        main_controller,
        robot_name,
        robot_variant,
        robot_arms,
    )
    planning_urdf_params = build_planning_urdf_launch_params(
        planning_robot_name,
        launch_configurations,
        hardware,
        profile_path or None,
        planning_scope=planning_scope,
    )
    plan_path = (planning_urdf_params.get("planning_urdf_path") or "").strip()
    if planning_urdf_params.get("planning_urdf_variant") != "xacro" or not plan_path:
        raise RuntimeError(
            f"OCS2 requires xacro planning URDF for '{planning_robot_name}' "
            f"(scope={planning_scope}). path={plan_path!r}"
        )
    if not os.path.isfile(plan_path):
        raise RuntimeError(f"Planning URDF missing: {plan_path}")

    _deep_set_params(config, main_controller, planning_urdf_params)
    # Isaac: reuse CppAD cache; YAML still overrides info, true forces rebuild.
    _deep_set_params(config, main_controller, {"recompile_libraries": False})
    print(f"[INFO] OCS2 planning URDF: {plan_path}", file=sys.stderr)
    print(
        f"[INFO] Isaac: {main_controller}.recompile_libraries=false",
        file=sys.stderr,
    )

    robot_description = get_ros2_control_robot_description(
        robot_name,
        robot_type=robot_type,
        hardware=hardware,
        launch_configurations=launch_configurations,
        robot_profile=profile_path or None,
    )
    if not isinstance(robot_description, str) or not robot_description.strip():
        raise RuntimeError(
            f"get_ros2_control_robot_description returned empty for '{robot_name}' "
            f"(type={robot_type!r}, hardware={hardware!r})"
        )
    if "isaacsim_ros2_control/IsaacSimSystem" not in robot_description:
        raise RuntimeError(
            f"robot_description for '{robot_name}' is missing IsaacSimSystem "
            f"(hardware={hardware!r}, prim={isaac_prim_path!r}). "
            "Update the robot's ros2_control xacro to use simulation_hardware_plugin "
            "with isaac_sim."
        )
    if f"<param name=\"prim_path\">{isaac_prim_path}</param>" not in robot_description:
        # xacro may pretty-print; accept either form.
        if isaac_prim_path not in robot_description:
            raise RuntimeError(
                f"robot_description missing isaac_prim_path={isaac_prim_path!r}"
            )
    print(
        f"[INFO] IsaacSimSystem robot_description ready prim={isaac_prim_path!r} "
        f"({len(robot_description)} bytes)",
        file=sys.stderr,
    )

    activate = ["joint_state_broadcaster", main_controller]
    hand_controllers: list[str] = []

    # Mirror robot_common_launch setup_hand_controllers / detect_and_spawn_controllers:
    # patterns ["hand", "gripper"] against merged YAML + xacro robot_description.
    if enable_gripper:
        hands = detect_controllers(
            robot_name,
            robot_type,
            ["hand", "gripper"],
            robot_description=robot_description,
            control_left=control_left,
            control_right=control_right,
            control_patch=control_patch,
            ros2_control_config=config,
        )
        # Skip motion_control_handle (RViz interactive marker, not a gripper).
        hands = [c for c in hands if c.get("name") != "motion_control_handle"]
        hand_controllers = [c["name"] for c in hands]
        for controller in hands:
            print(
                f"[INFO] Hand/gripper controller: {controller['name']} "
                f"({controller.get('type', '')})",
                file=sys.stderr,
            )
        if not hand_controllers:
            print(
                "[WARN] enable_gripper=true but no hand/gripper controller detected "
                f"(robot={robot_name!r}, type={robot_type!r})",
                file=sys.stderr,
            )
        activate.extend(hand_controllers)

    if mode == "split_body" and enable_body:
        body = detect_controllers(
            robot_name,
            robot_type,
            ["body", "head"],
            control_left=control_left,
            control_right=control_right,
            control_patch=control_patch,
            ros2_control_config=config,
        )
        activate.extend(c["name"] for c in body)
    elif mode == "full_body":
        cm_params = config.get("controller_manager", {}).get("ros__parameters", {})
        wbc_cfg = cm_params.get("ocs2_wbc_controller", {})
        wbc_type = wbc_cfg.get("type", "") if isinstance(wbc_cfg, dict) else ""
        if wbc_type == "ocs2_arm_controller/Ocs2ArmController":
            head = detect_controllers(
                robot_name,
                robot_type,
                ["head"],
                control_left=control_left,
                control_right=control_right,
                control_patch=control_patch,
                ros2_control_config=config,
            )
            activate.extend(c["name"] for c in head)

    left_ft, right_ft = _ft_sides_enabled(launch_configurations, profile_path)
    if left_ft or right_ft:
        fts = detect_controllers(
            robot_name,
            robot_type,
            ["ft_broadcaster"],
            ros2_control_config=config,
        )
        for controller in fts:
            name = controller["name"]
            if name.startswith("left_") and left_ft:
                activate.append(name)
            elif name.startswith("right_") and right_ft:
                activate.append(name)

    # Preserve order while dropping duplicates.
    seen: set[str] = set()
    unique_activate: list[str] = []
    for name in activate:
        if name in seen:
            continue
        seen.add(name)
        unique_activate.append(name)

    # When gripper is disabled, drop gripper/hand controllers from the YAML so
    # the param file does not advertise joints absent from a no-EE USD synth.
    if not enable_gripper:
        cm_params = (
            config.get("controller_manager", {}).get("ros__parameters", {})
            if isinstance(config.get("controller_manager"), dict)
            else {}
        )
        for key in list(config.keys()):
            if key == "controller_manager":
                continue
            short = key.split("/")[-1]
            if "gripper" in short.lower() or short.endswith("_hand_controller"):
                config.pop(key, None)
                if isinstance(cm_params, dict):
                    cm_params.pop(short, None)
                print(f"[INFO] Stripped controller '{short}' (enable_gripper=false)", file=sys.stderr)

    _apply_sim_gripper_soft_stop_defaults(config, robot_description)

    # ATM params before CM namespace rewrite (extract_info_file_name needs bare keys).
    atm_params_path = None
    if _as_bool(getattr(args, "enable_arms_target_manager", "true")):
        try:
            atm_params_path = _prepare_arms_target_manager_yaml(
                config=config,
                mode=mode,
                planning_robot_name=planning_robot_name,
                hand_controllers=hand_controllers,
            )
        except Exception as exc:
            print(f"[WARN] ATM params failed: {exc}", file=sys.stderr)

    # Isaac's in-process CM expects /<ns>/controller_manager when namespace is set.
    # Controller parameter blocks must also be namespaced so ocs2_arm_controller
    # finds planning_urdf_path under /<ns>/<controller>.
    update_rate = int(getattr(args, "update_rate", 0) or 0)
    if update_rate > 0:
        _apply_update_rate(config, update_rate)

    ns = (args.namespace or "").strip().strip("/")
    if ns:
        if "controller_manager" in config:
            config[f"/{ns}/controller_manager"] = config.pop("controller_manager")
        for key in list(config.keys()):
            if key.startswith("/") or key == f"/{ns}/controller_manager":
                continue
            config[f"/{ns}/{key}"] = config.pop(key)

    yaml_path = write_temp_ros2_control_yaml(config, quiet=False)

    # Persist xacro robot_description for the OG node to latch on /robot_description
    # (same source as ros2_control_node + robot_state_publisher in quick-start).
    import tempfile

    desc_fd, desc_path = tempfile.mkstemp(prefix="robot_description_", suffix=".urdf")
    with os.fdopen(desc_fd, "w", encoding="utf-8") as handle:
        handle.write(robot_description)
    print(
        f"[INFO] robot_description xacro written: {desc_path} ({len(robot_description)} bytes)",
        file=sys.stderr,
    )

    return {
        "yaml_path": yaml_path,
        "activate": unique_activate,
        "hand_controllers": hand_controllers,
        "namespace": ns,
        "update_rate": update_rate or None,
        "robot_description_path": desc_path,
        "arms_target_manager_params": atm_params_path,
    }


# Bump when the cached payload schema or the fingerprint inputs change.
_CACHE_VERSION = 5

# Mesh/texture blobs do not change the xacro text emit writes. Skipping them
# keeps the per-hit fingerprint walk well under the xacro it replaces.
_FINGERPRINT_SKIP_DIRS = frozenset(
    {"__pycache__", "meshes", "mesh", "textures", "texturesets"}
)


def _workspace_prefixes() -> list[str]:
    """Non-underlay AMENT prefixes, absolute and sorted so the key is stable."""
    found: list[str] = []
    seen: set[str] = set()
    for raw in (os.environ.get("AMENT_PREFIX_PATH") or "").split(":"):
        raw = raw.strip().rstrip("/")
        if not raw or raw.startswith("/opt/ros"):
            continue
        prefix = os.path.abspath(raw)
        if prefix in seen or not os.path.isdir(prefix):
            continue
        seen.add(prefix)
        found.append(prefix)
    return sorted(found)


def _package_dirs(prefixes: list[str], pkg: str, *, include_python: bool) -> list[str]:
    dirs: list[str] = []
    for prefix in prefixes:
        share = os.path.join(prefix, "share", pkg)
        if os.path.isdir(share):
            dirs.append(share)
        if not include_python:
            continue
        lib = os.path.join(prefix, "lib")
        if not os.path.isdir(lib):
            continue
        try:
            names = os.listdir(lib)
        except OSError:
            continue
        for name in names:
            if not name.startswith("python"):
                continue
            site = os.path.join(lib, name, "site-packages", pkg)
            if os.path.isdir(site):
                dirs.append(site)
    return dirs


def _tree_fingerprint(root: str) -> tuple[int, int]:
    """Return (max mtime_ns, file count), ignoring bytecode and mesh payloads."""
    latest = 0
    count = 0
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in dirnames if d not in _FINGERPRINT_SKIP_DIRS]
        for name in filenames:
            if name.endswith((".pyc", ".pyo")):
                continue
            try:
                latest = max(latest, os.stat(os.path.join(dirpath, name)).st_mtime_ns)
            except OSError:
                continue
            count += 1
    return latest, count


def _cache_key(args: argparse.Namespace) -> str:
    """sha256 of emit inputs plus the description/launch packages they read.

    Computed with only the stdlib so a hit can return before robot_common_launch
    (and the OCS2/xacro stack behind it) is imported.
    """
    prefixes = _workspace_prefixes()
    robot = (args.robot or "").strip()
    packages: dict[str, list[dict]] = {}
    for pkg, include_python in (
        (f"{robot}_description", False),
        ("robot_common_launch", True),
        ("arms_target_manager", True),
    ):
        stats: list[dict] = []
        for directory in _package_dirs(prefixes, pkg, include_python=include_python):
            mtime_ns, count = _tree_fingerprint(directory)
            stats.append({"path": directory, "mtime_ns": mtime_ns, "files": count})
        packages[pkg] = stats

    profile = (args.profile or "").strip()
    profile_info: dict | None = None
    if profile:
        profile_abs = os.path.abspath(profile)
        try:
            st = os.stat(profile_abs)
            profile_info = {
                "path": profile_abs,
                "mtime_ns": st.st_mtime_ns,
                "size": st.st_size,
            }
        except OSError:
            profile_info = {"path": profile_abs, "missing": True}

    try:
        emit_mtime_ns = os.stat(os.path.abspath(__file__)).st_mtime_ns
    except OSError:
        emit_mtime_ns = 0

    material = {
        "v": _CACHE_VERSION,
        "args": {
            "robot": robot,
            "type": (args.robot_type or "").strip(),
            "left_type": (getattr(args, "left_type", "") or "").strip(),
            "right_type": (getattr(args, "right_type", "") or "").strip(),
            "mode": args.mode,
            "enable_gripper": _as_bool(args.enable_gripper),
            "enable_body": _as_bool(getattr(args, "enable_body", "true")),
            "namespace": (args.namespace or "").strip().strip("/"),
            "update_rate": int(getattr(args, "update_rate", 0) or 0),
            "enable_arms_target_manager": _as_bool(
                getattr(args, "enable_arms_target_manager", "true")
            ),
            "arms": (getattr(args, "arms", "") or "").strip(),
            "info_file": (getattr(args, "info_file", "") or "").strip(),
            "isaac_prim_path": (getattr(args, "isaac_prim_path", "") or "").strip(),
            "profile": profile_info,
            "gripper_soft_stop": _soft_stop_env_settings(),
        },
        "prefixes": prefixes,
        "packages": packages,
        "emit_mtime_ns": emit_mtime_ns,
    }
    blob = json.dumps(material, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(blob).hexdigest()


_CACHE_FILES = (
    ("yaml_path", "controllers.yaml", True),
    ("robot_description_path", "robot_description.urdf", True),
    ("arms_target_manager_params", "arms_target_manager.yaml", False),
)


def _iter_planning_urdf_paths(controllers_yaml: str) -> list[str]:
    """Collect planning_urdf_path values from a controllers YAML (line scan)."""
    paths: list[str] = []
    try:
        with open(controllers_yaml, encoding="utf-8") as handle:
            for line in handle:
                stripped = line.strip()
                if not stripped.startswith("planning_urdf_path:"):
                    continue
                value = stripped.split(":", 1)[1].strip().strip("\"'")
                if value:
                    paths.append(value)
    except OSError:
        return []
    return paths


def _embed_planning_urdfs(staging: str, final: str, controllers_yaml: str) -> None:
    """Copy planning URDFs into the emit cache and rewrite controllers.yaml paths.

    ``/tmp/ocs2_ros2/.../planning_urdf`` is often wiped independently of
    ``/tmp/fasim/emit_control``; embedding keeps cache hits valid. YAML paths
    point at ``final/`` (post-rename); bytes are written under ``staging/``.
    """
    refs = _iter_planning_urdf_paths(controllers_yaml)
    if not refs:
        return
    with open(controllers_yaml, encoding="utf-8") as handle:
        text = handle.read()
    for index, src in enumerate(refs):
        if not os.path.isfile(src):
            raise RuntimeError(f"emit cache: planning_urdf missing: {src}")
        name = "planning_urdf.urdf" if index == 0 else f"planning_urdf_{index}.urdf"
        shutil.copyfile(src, os.path.join(staging, name))
        text = text.replace(src, os.path.join(final, name))
    with open(controllers_yaml, "w", encoding="utf-8") as handle:
        handle.write(text)


def _read_cache(cache_dir: str, key: str) -> dict | None:
    final = os.path.join(cache_dir, key)
    payload_path = os.path.join(final, "payload.json")
    if not os.path.isfile(payload_path):
        return None
    try:
        with open(payload_path, encoding="utf-8") as handle:
            payload = json.load(handle)
    except (OSError, json.JSONDecodeError):
        return None
    if not isinstance(payload, dict) or "activate" not in payload:
        return None
    for field, _name, required in _CACHE_FILES:
        path = payload.get(field) or ""
        if not path:
            if required:
                return None
            continue
        if not os.path.isfile(path):
            return None
    # Stale hit: controllers.yaml still points at a wiped /tmp/ocs2_ros2 planning URDF.
    yaml_path = payload.get("yaml_path") or ""
    for plan_path in _iter_planning_urdf_paths(yaml_path):
        if not os.path.isfile(plan_path):
            return None
    return payload


def _remove_temp_artifacts(payload: dict, cache_dir: str) -> None:
    """Drop mkstemp files once their bytes live in the cache directory."""
    root = os.path.abspath(cache_dir) + os.sep
    for field, _name, _required in _CACHE_FILES:
        src = payload.get(field) or ""
        if not src or not os.path.isfile(src):
            continue
        if os.path.abspath(src).startswith(root):
            continue
        try:
            os.remove(src)
        except OSError:
            pass


def _rename_cache_dir(staging: str, final: str) -> None:
    """Publish a staging dir. Linux uses ENOTEMPTY when ``final`` already exists."""
    try:
        os.rename(staging, final)
    except OSError as exc:
        if exc.errno not in (errno.EEXIST, errno.ENOTEMPTY):
            raise
        raise FileExistsError(exc.errno, exc.strerror) from exc


def _write_cache(cache_dir: str, key: str, payload: dict) -> dict:
    """Copy emit artifacts into ``cache_dir/key`` and return paths that stay there.

    ``os.rename`` of the staging directory is atomic on the same filesystem, so a
    concurrent emit of the same key either publishes a complete entry or leaves
    the previous one in place.
    """
    os.makedirs(cache_dir, exist_ok=True)
    final = os.path.join(cache_dir, key)
    staging = os.path.join(cache_dir, f".{key}.{os.getpid()}.tmp")
    if os.path.isdir(staging):
        shutil.rmtree(staging)
    os.makedirs(staging)
    rewritten = dict(payload)
    try:
        for field, name, required in _CACHE_FILES:
            src = payload.get(field) or ""
            if not src:
                if required:
                    raise RuntimeError(f"emit cache: missing {field}")
                rewritten[field] = None
                continue
            if not os.path.isfile(src):
                if required:
                    raise RuntimeError(f"emit cache: {field} is not a file: {src}")
                rewritten[field] = None
                continue
            shutil.copyfile(src, os.path.join(staging, name))
            rewritten[field] = os.path.join(final, name)
        staged_yaml = os.path.join(staging, "controllers.yaml")
        if os.path.isfile(staged_yaml):
            _embed_planning_urdfs(staging, final, staged_yaml)
        with open(os.path.join(staging, "payload.json"), "w", encoding="utf-8") as handle:
            json.dump(rewritten, handle)
        try:
            _rename_cache_dir(staging, final)
        except FileExistsError:
            shutil.rmtree(staging, ignore_errors=True)
            existing = _read_cache(cache_dir, key)
            if existing is not None:
                _remove_temp_artifacts(payload, cache_dir)
                return existing
            # Leftover partial directory from a crashed writer.
            shutil.rmtree(final, ignore_errors=True)
            os.makedirs(staging)
            for field, name, required in _CACHE_FILES:
                src = payload.get(field) or ""
                if not src or not os.path.isfile(src):
                    if required:
                        raise RuntimeError(f"emit cache: missing {field}")
                    continue
                shutil.copyfile(src, os.path.join(staging, name))
                rewritten[field] = os.path.join(final, name)
            staged_yaml = os.path.join(staging, "controllers.yaml")
            if os.path.isfile(staged_yaml):
                _embed_planning_urdfs(staging, final, staged_yaml)
            with open(os.path.join(staging, "payload.json"), "w", encoding="utf-8") as handle:
                json.dump(rewritten, handle)
            _rename_cache_dir(staging, final)
    except Exception:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    _remove_temp_artifacts(payload, cache_dir)
    return rewritten


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    cache_dir = (getattr(args, "cache_dir", "") or "").strip()
    key = ""
    if cache_dir:
        # Lookup stays above emit() so a hit never imports robot_common_launch.
        try:
            lookup_t0 = time.monotonic()
            key = _cache_key(args)
            hit = _read_cache(cache_dir, key)
            lookup_ms = (time.monotonic() - lookup_t0) * 1000.0
        except Exception as exc:
            print(f"[WARN] emit_control cache lookup failed: {exc}", file=sys.stderr)
            hit = None
            key = ""
            lookup_ms = 0.0
        if hit is not None:
            print(
                f"[INFO] emit_control cache hit {key[:12]} ({lookup_ms:.0f}ms)",
                file=sys.stderr,
            )
            print(json.dumps(hit, separators=(",", ":")))
            return 0
        if key:
            print(
                f"[INFO] emit_control cache miss {key[:12]} ({lookup_ms:.0f}ms)",
                file=sys.stderr,
            )
    try:
        payload = emit(args)
    except Exception as exc:
        print(f"[ERROR] emit_control failed: {exc}", file=sys.stderr)
        return 1
    if cache_dir and key:
        try:
            payload = _write_cache(cache_dir, key, payload)
            print(f"[INFO] emit_control cache stored {key[:12]}", file=sys.stderr)
        except Exception as exc:
            print(f"[WARN] emit_control cache store failed: {exc}", file=sys.stderr)
    print(json.dumps(payload, separators=(",", ":")))
    return 0


if __name__ == "__main__":
    sys.exit(main())
