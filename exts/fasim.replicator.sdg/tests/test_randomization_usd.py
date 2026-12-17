"""Run with an OpenUSD Python environment; no Isaac process needed."""
import sys
import unittest
from pathlib import Path

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from pxr import Gf, Usd, UsdGeom
except ImportError:
    Usd = None
from fasim.replicator.sdg.randomization_backend import read_xform_world, write_xform_world


@unittest.skipIf(Usd is None, 'OpenUSD Python environment required')
class XformTests(unittest.TestCase):
    def test_scaled_rotated_parent_session_only_roundtrip(self):
        stage = Usd.Stage.CreateInMemory()
        parent = UsdGeom.Xform.Define(stage, '/Parent')
        parent.AddTranslateOp().Set((1, 2, 3))
        parent.AddRotateZOp().Set(35)
        parent.AddScaleOp().Set((2, 1, 1))
        child = UsdGeom.Xform.Define(stage, '/Parent/Child')
        child.AddTranslateOp().Set((.1, .2, .3))
        child.AddRotateZOp().Set(10)
        root = stage.GetRootLayer().ExportToString()
        before = read_xform_world(stage, '/Parent/Child')
        linear = np.array(child.ComputeLocalToWorldTransform(0))[:3, :3]
        target = {'pos': [2, 3, 4], 'quat': [1, 0, 0, 0]}
        write_xform_world(stage, '/Parent/Child', target)
        got = read_xform_world(stage, '/Parent/Child')
        np.testing.assert_allclose(got['pos'], target['pos'], atol=1e-8)
        np.testing.assert_allclose(got['quat'], target['quat'], atol=1e-8)
        after = np.array(child.ComputeLocalToWorldTransform(0))[:3, :3]
        np.testing.assert_allclose(linear @ linear.T, after @ after.T, atol=1e-8)
        self.assertEqual(root, stage.GetRootLayer().ExportToString())
        write_xform_world(stage, '/Parent/Child', before)
        np.testing.assert_allclose(read_xform_world(stage, '/Parent/Child')['quat'], before['quat'], atol=1e-8)

    def test_reset_xform_stack(self):
        stage = Usd.Stage.CreateInMemory()
        parent = UsdGeom.Xform.Define(stage, '/Parent')
        parent.AddTranslateOp().Set((10, 20, 30))
        child = UsdGeom.Xform.Define(stage, '/Parent/Child')
        child.SetResetXformStack(True)
        write_xform_world(stage, '/Parent/Child', {'pos': [1, 2, 3], 'quat': [1, 0, 0, 0]})
        np.testing.assert_allclose(read_xform_world(stage, '/Parent/Child')['pos'], [1, 2, 3])
        self.assertTrue(child.GetResetXformStack())

class RuntimeGuardTests(unittest.TestCase):
    def test_capture_replay_motion_and_nested_transactions_are_rejected(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        from fasim.replicator.sdg import randomization_backend as backend
        adapter = backend.IsaacLayoutBackend.__new__(backend.IsaacLayoutBackend)
        for motion, capture, replay in [(True, False, False), (False, True, False), (False, False, True)]:
            modules = {
                'fasim.replicator.sdg.motion_launch': SimpleNamespace(is_running=lambda: motion),
                'live_capture': SimpleNamespace(_S={'armed': capture}),
                'fasim.replicator.sdg.live_replay': SimpleNamespace(status=lambda: {'playing': replay}),
            }
            with patch.dict(sys.modules, modules):
                with self.assertRaises(RuntimeError): adapter.begin()
        with patch.object(backend, '_ACTIVE', True):
            with self.assertRaises(RuntimeError): adapter.begin()


if __name__ == '__main__':
    unittest.main()
