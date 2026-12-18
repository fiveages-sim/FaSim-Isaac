"""Offline coverage for SDG motion and the shared batch launch path."""

import io
import shlex
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fasim.replicator.sdg import auto_collect, config_io, motion_launch as ml


class MotionLaunchTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="sdg motion ")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.repo = self.root / "lerobot"
        (self.repo / "submodules/robot_action_composer").mkdir(parents=True)
        self.ws = self.root / "project & spaces"
        self.motion = {"workspace": self.ws.name, "robot": "arm", "task": "carry"}
        self.tasks = self.root / "configs/sensor/tasks"
        for obj, name, value in (
            (ml, "find_repo", lambda _: self.repo),
            (config_io, "CONFIG_ROOT", self.root / "configs"),
            (config_io, "REPO_ROOT", self.root),
        ):
            change = patch.object(obj, name, value)
            change.start()
            self.addCleanup(change.stop)
        self.write(config_io.CONFIG_ROOT / "_default.yaml", {})

    def write(self, path, data):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(yaml.safe_dump(data), encoding="utf-8")

    def check(self, expected=True, **kwargs):
        self.write(self.tasks / "collect.yaml", {"motion": self.motion, "scene_usda": "test.usda"})
        out = io.StringIO()
        ok, info = ml.preflight(robot_key="sensor", task_key="collect", stream=out, **kwargs)
        self.assertEqual(ok, expected, out.getvalue())
        return info

    def project(self):
        self.write(self.ws / "env/Brand/robot.yaml", {"key": "arm"})
        self.write(self.ws / "env/Other/robot.yaml", {"key": "other"})
        self.write(self.ws / "task_configs/other/one.yaml", {"task_key": "carry"})
        self.write(self.ws / "task_configs/arm/.meta/objects/one.yaml", {"task_key": "carry"})
        self.write(self.ws / "task_configs/arm/group/two.yml", {
            "task_key": "carry", "default_scene": "port2",
            "scene_presets": {"port2": {}, "port3": {}, "default": {}},
        })

    def test_multirobot_same_task_and_scene_priority(self):
        self.project()
        info = self.check()
        self.assertEqual(info["scene"], "port2")
        self.assertEqual(info["profile_path"], str(self.ws / "env/Brand/robot.yaml"))
        self.assertEqual(info["task_path"], str(self.ws / "task_configs/arm/group/two.yml"))
        self.motion["scene"] = "port3"
        self.assertEqual(self.check()["scene"], "port3")
        self.assertEqual(self.check(scene="default")["scene"], "default")
        self.assertIn("unknown scene", self.check(False, scene="wrong")["error"])

    def test_judge_uses_only_named_queue_rules_and_fresh_evidence(self):
        self.project()
        self.motion["require_judge"] = True
        task = self.ws / "task_configs/arm/group/two.yml"
        for rules in (42, [], [{}], [{"name": "lift"}, {"name": "lift"}]):
            self.write(task, {"task_key": "carry", "judge": {"rules": rules}})
            self.assertIn("Judge", self.check(False)["error"])
        self.write(task, {"task_key": "carry", "judge": {"rules": [{"name": "lift"}]}})
        self.assertEqual(self.check()["judge_phases"], ["lift"])
        (self.root / "judge").mkdir()
        with patch.object(auto_collect, "start_capture") as start:
            result = auto_collect.run_round(robot_key="sensor", task_key="collect", out_dir=str(self.root))
            self.assertEqual(result["failed_at"], "judge_output")
            start.assert_not_called()

    def test_missing_robot_or_task_never_uses_neighbor(self):
        self.project()
        self.motion["robot"] = "missing"
        self.assertIn("robot.yaml", self.check(False)["error"])
        self.write(self.ws / "env/Third/robot.yaml", {"key": "missing"})
        self.assertIn("found 0", self.check(False)["error"])

    def test_shared_overlay_tasks_and_per_robot_isolation(self):
        self.write(self.ws / "robot.yaml", {"extends": "other"})
        self.write(self.ws / "env/Brand/robot.yaml", {"extends": "arm"})
        self.write(self.ws / "task_configs/run.yaml", {"task_key": "carry"})
        self.assertEqual(self.check()["layout"], "project")
        self.write(self.ws / "task_configs/other/run.yaml", {"task_key": "carry"})
        self.assertIn("found 0", self.check(False)["error"])

    def test_explicit_task_directory_relative_to_profile(self):
        self.write(self.ws / "env/Brand/robot.yaml", {"key": "arm", "task_configs_dir": "tasks"})
        path = self.ws / "env/Brand/tasks/chain.yaml"
        self.write(path, {"task_key": "carry", "chain": ["first", "second"]})
        self.assertEqual(self.check()["task_path"], str(path))

    def test_duplicate_profiles_and_tasks_fail(self):
        self.project()
        self.write(self.ws / "task_configs/arm/group/dup.yaml", {"task_key": "carry"})
        self.assertIn("found 2", self.check(False)["error"])
        self.write(self.ws / "env/Third/robot.yaml", {"key": "arm"})
        self.assertIn("robot.yaml", self.check(False)["error"])

    def test_legacy_overlay_and_task_override(self):
        (self.ws / "env").mkdir(parents=True)
        self.write(self.ws / "robot.yaml", {"extends": "arm"})
        for key in ("carry", "home_only"):
            self.write(self.ws / f"task_configs/{key}.yaml", {"task_key": key})
        self.assertEqual(self.check()["layout"], "overlay")
        self.assertEqual(self.check()["scene"], "default")
        self.assertEqual(self.check(motion_task="home_only")["task_key"], "home_only")
        self.motion["robot"] = "other"
        self.check(False)

    def test_no_workspace_keeps_example_lookup(self):
        self.motion = {}
        examples = self.repo / "examples/IsaacSim"
        self.write(examples / "robots/Brand/Arm/robot.yaml", {"key": "sensor"})
        self.assertEqual(self.check()["workspace"], str(examples))

    def test_batch_command_preserves_workspace_and_control_flags(self):
        self.project()
        self.check()
        with patch.object(ml.subprocess, "Popen") as proc:
            proc.return_value.wait.return_value = 0
            self.assertEqual(auto_collect.run_orchestration("sensor", "collect"), 0)
        command = shlex.split(proc.call_args.args[0][-1])
        for flag, value in (("--robot", "arm"), ("--task-key", "carry"),
                            ("--workspace", str(self.ws)), ("--scene", "port2")):
            self.assertEqual(command[command.index(flag) + 1], value)
        self.assertIn("--no-reset", command)
        self.assertIn("--no-ensure-ros2-stack", command)

    def test_runtime_failure_is_reported_before_launch(self):
        self.project()
        with patch.object(ml.subprocess, "run") as probe:
            probe.return_value.returncode = 1
            probe.return_value.stderr = "incompatible composer"
            self.assertIn("incompatible composer", self.check(False, check_runtime=True)["error"])
            command = shlex.split(probe.call_args.args[0][-1])
            self.assertEqual(command[-6:-2], [str(self.ws), "arm", "carry", "port2"])


if __name__ == "__main__":
    unittest.main()
