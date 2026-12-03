"""Trim must retain control targets distinct from measured joint positions."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np

path = Path(__file__).resolve().parents[1] / 'exts/fasim.replicator.sdg/fasim/replicator/sdg/trim.py'
spec = importlib.util.spec_from_file_location('sdg_trim', path)
trim = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trim)

class TrimCommandsTests(unittest.TestCase):
    def test_frame_slice_preserves_commands_and_measurements(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); (root/'frames').mkdir()
            (root/'session.json').write_text(json.dumps({'physics_dt': .005}))
            for i in range(4):
                np.savez(root/'frames'/f'frame_{i:06d}.npz', sim_step=i*10,
                         joint_names=np.array(['j0','j1']), joint_pos=[[i,i+1]],
                         joint_pos_cmd=[[i+.2,i+1.3]])
            data = trim.load_tracks(root)
            out = trim._write_segment(data, 1, 2, root/'trim.npz')
            with np.load(out) as z:
                np.testing.assert_allclose(z['joint_pos_cmd'], [[1.2,2.3],[2.2,3.3]])
                np.testing.assert_array_equal(z['joint_pos'], [[1,2],[2,3]])
                np.testing.assert_allclose(z['t'], [0,.05])

if __name__ == '__main__':
    unittest.main()
