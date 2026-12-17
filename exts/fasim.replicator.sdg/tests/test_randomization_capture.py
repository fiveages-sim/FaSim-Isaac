"""No Isaac/capture process: verify the v2 layout handoff and failure gate."""
import json
import sys
import tempfile
import unittest
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fasim.replicator.sdg import auto_collect, randomization_v2


class LayoutCaptureTests(unittest.TestCase):
    def run_mock_round(self, directory, response, disk_failure=False):
        with ExitStack() as stack:
            def mock(name, **kwargs):
                return stack.enter_context(patch.object(auto_collect, name, **kwargs))
            mock('_log')
            mock('_resolve_task_ctx', return_value={'cfg': None})
            mock('ensure_snapshot', return_value=True)
            mock('randomize_once', return_value=(True, response))
            mock('start_capture', return_value=(True, directory))
            stop = mock('stop_capture', return_value=(True, {'frames_saved': 0}))
            motion = mock('run_orchestration', return_value=0)
            if disk_failure:
                stack.enter_context(patch.object(randomization_v2, '_atomic', side_effect=OSError('disk full')))
            result = auto_collect.run_round(robot_key='test', task_key='test', out_dir=directory,
                                            do_trim=False, do_pack=False)
            return result, stop.call_count, motion.call_count

    def test_exact_v2_manifest_attached_to_actual_capture_directory(self):
        with tempfile.TemporaryDirectory() as d:
            layout = {'schema_version': 2, 'status': 'committed', 'seed': 7, 'targets': []}
            result, stopped, motions = self.run_mock_round(d, {'layout': layout})
            self.assertEqual(json.loads((Path(d)/'randomization_layout.json').read_text()), layout)
            self.assertEqual((stopped, motions), (1, 1))
            self.assertIn('randomization_layout', result)

    def test_manifest_failure_stops_capture_before_motion(self):
        with tempfile.TemporaryDirectory() as d:
            result, stopped, motions = self.run_mock_round(d, {'layout': {'schema_version': 2}}, True)
            self.assertEqual(result['failed_at'], 'layout_manifest')
            self.assertEqual((stopped, motions), (1, 0))

    def test_legacy_result_does_not_create_v2_manifest(self):
        with tempfile.TemporaryDirectory() as d:
            _, stopped, motions = self.run_mock_round(d, {'seed': 7, 'applied': []})
            self.assertFalse((Path(d)/'randomization_layout.json').exists())
            self.assertEqual((stopped, motions), (1, 1))
