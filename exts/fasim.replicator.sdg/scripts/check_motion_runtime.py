"""Read-only probe run in the motion-generation venv, never in Isaac's Python."""

import inspect
import sys
from pathlib import Path


def check_project(workspace, robot, task, scene, profile_path, task_path):
    from robot_action_composer.discovery.registry_loader import load_motion_entries

    if "default_robot_key" not in inspect.signature(load_motion_entries).parameters:
        raise RuntimeError("当前 composer 缺少项目发现接口，请核对 SDG Handbook 第 2.3 节的编排版本。")
    entries = load_motion_entries(Path(workspace), default_robot_key=robot)
    entry = entries.get(robot)
    if not entry or Path(entry.get("project_robot_yaml") or "").resolve() != Path(profile_path).resolve():
        raise ValueError(f"composer did not select {profile_path} for robot={robot!r}")
    config = entry["tasks"].get(task)
    if not config or Path(config.get("_config_path") or "").resolve() != Path(task_path).resolve():
        raise ValueError(f"composer did not select {task_path} for task_key={task!r}")
    if scene not in config.get("scene_presets", {}):
        raise ValueError(f"composer cannot select scene={scene!r} for task_key={task!r}")


if __name__ == "__main__":
    # Trigger the same lazy ROS import used by motion-generation, including legacy tasks.
    from robot_action_composer.ros_interface_utils import build_ros2_interface_from_robot_cfg  # noqa: F401

    if sys.argv[1:]:
        check_project(*sys.argv[1:])
