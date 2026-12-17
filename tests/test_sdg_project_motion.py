"""Project motion routing, recovery and shell quoting without ROS or Isaac."""
import io
import subprocess
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'exts/fasim.replicator.sdg'))
from fasim.replicator.sdg import motion_launch, auto_collect

class ProjectMotionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix='project with spaces ')
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.ws = self.root/'project/G1'
        (self.ws/'env').mkdir(parents=True)
        (self.ws/'task_configs').mkdir()
        (self.ws/'robot.yaml').write_text('extends: unitree_g1\n')
        for task in ['pick_tube_full', 'home_only']:
            (self.ws/'task_configs'/f'{task}.yaml').write_text(f'task_key: {task}\n')
        self.motion = {'workspace': 'project/G1', 'robot': 'unitree_g1', 'task': 'pick_tube_full'}

    def preflight(self, **kwargs):
        with patch.object(motion_launch, 'find_repo', return_value=self.root/'lerobot repo'), \
             patch('fasim.replicator.sdg.config_io.REPO_ROOT', self.root), \
             patch('fasim.replicator.sdg.config_io.load_task_config', return_value=SimpleNamespace(motion=self.motion)):
            return motion_launch.preflight(robot_key='unitree_g1', task_key='capture_task', stream=io.StringIO(), **kwargs)

    def test_project_routing_and_quoted_command(self):
        ok, info = self.preflight()
        self.assertTrue(ok)
        self.assertEqual(info['workspace'], str(self.ws))
        args = motion_launch.build_command(workspace=Path(info['workspace']),robot=info['robot'],task_key=info['task_key'])
        command = motion_launch._wrap_shell(info,args)[2]
        self.assertIn("export LEROBOT_ROOT='", command)
        self.assertIn('--no-reset',command)
        self.assertIn('--no-ensure-ros2-stack',command)
        self.assertIn("--workspace '"+str(self.ws)+"'",command)

    def test_runtime_probe_uses_motion_environment(self):
        activate = self.root / "venv path/bin/activate"
        with patch.object(motion_launch, "find_activate", return_value=activate), \
             patch.object(subprocess, "run", return_value=subprocess.CompletedProcess([], 0)) as run:
            ok, info = self.preflight(check_runtime=True)
        self.assertTrue(ok)
        cmd = run.call_args.args[0]
        self.assertEqual(cmd[:2], ["bash", "-lc"])
        self.assertIn(f"cd '{info['repo']}'", cmd[2])
        self.assertIn(f"source '{activate}'", cmd[2])
        self.assertIn("robot_action_composer.ros_interface_utils", cmd[2])
        self.assertNotIn("--robot", cmd[2])

    def test_runtime_probe_reports_lazy_import_failure_or_timeout(self):
        error = "AttributeError: WbcCurrentState.BASE_TRACKING"
        with patch.object(subprocess, "run", side_effect=[
            subprocess.CompletedProcess([], 1, "", error),
            subprocess.TimeoutExpired("bash", 20),
        ]):
            for expected in [error, "超时"]:
                ok, info = self.preflight(check_runtime=True)
                self.assertFalse(ok)
                self.assertIn(expected, info["error"])

    def test_home_uses_same_project(self):
        ok,info=self.preflight(motion_task='home_only')
        self.assertTrue(ok)
        self.assertEqual(info['task_key'],'home_only')
        self.assertEqual(info['workspace'],str(self.ws))
        with patch.object(motion_launch,'run_motion',return_value=0) as run:
            auto_collect.recover_home('unitree_g1','capture_task',motion_launch_mod=motion_launch)
            self.assertEqual(run.call_args.kwargs['task_key'],'capture_task')
            self.assertEqual(run.call_args.kwargs['motion_task'],'home_only')

    def test_missing_task_does_not_fall_back_to_legacy(self):
        (self.ws/'task_configs/pick_tube_full.yaml').unlink()
        self.assertFalse(self.preflight()[0])

    def test_wrong_robot_is_rejected(self):
        (self.ws/'robot.yaml').write_text('extends: unitree_g1d\n')
        self.assertFalse(self.preflight()[0])

if __name__=='__main__': unittest.main()
