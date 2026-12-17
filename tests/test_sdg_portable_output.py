"""Task/snapshot output must follow the same per-user root as live capture."""
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'exts/fasim.replicator.sdg'))
from fasim.replicator.sdg.config_io import load_task_config
from fasim.replicator.sdg import runtime


class PortableOutputTests(unittest.TestCase):
    def test_shipped_tasks_follow_another_users_home_and_data_override(self):
        with tempfile.TemporaryDirectory(prefix='sdg colleague ') as tmp:
            for configured in ('', str(Path(tmp) / 'data disk')):
                with patch.dict(os.environ, {'HOME': tmp, 'FASIM_SDG_DATA': configured}):
                    for robot in ('unitree_g1', 'unitree_g1d'):
                        task = load_task_config(robot, 'sinopec_test_tube')
                        self.assertEqual(task.output_dir,
                                         runtime.data_root() / robot / 'sinopec_test_tube')
                        self.assertNotIn('/home/fiveages/', str(task.output_dir))

    def test_explicit_output_override_expands_home_and_wins(self):
        with tempfile.TemporaryDirectory() as tmp:
            with patch.dict(os.environ, {'HOME': tmp, 'FASIM_SDG_DATA': '/unused'}):
                task = load_task_config('unitree_g1d', 'sinopec_test_tube',
                                        output_override=Path('~/custom'))
                self.assertEqual(task.output_dir,
                                 Path(tmp) / 'custom/unitree_g1d/sinopec_test_tube')


if __name__ == '__main__':
    unittest.main()
