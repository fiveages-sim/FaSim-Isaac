"""Cache regression tests; no Isaac or ROS installation required."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

SOURCE = Path(__file__).resolve().parents[1] / 'exts/fasim.ros2.nodes/fasim/ros2/nodes/emit_control.py'
spec = importlib.util.spec_from_file_location('emit_control', SOURCE)
emit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(emit)


class CacheTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.cache = self.root / 'cache'
        self.plan = self.root / 'planning.urdf'
        self.plan.write_text('<robot name="test"/>')
        self.yaml = self.root / 'controllers.yaml'
        self.yaml.write_text(f'controller:\n  planning_urdf_path: "{self.plan}"\n')
        self.urdf = self.root / 'robot.urdf'
        self.urdf.write_text('<robot/>')
        self.payload = dict(yaml_path=str(self.yaml), robot_description_path=str(self.urdf), activate=['wbc'])

    def test_cache_survives_external_planning_urdf_removal(self):
        result = emit._write_cache(str(self.cache), 'key', self.payload)
        self.plan.unlink()
        self.assertEqual(emit._read_cache(str(self.cache), 'key'), result)
        refs = emit._iter_planning_urdf_paths(result['yaml_path'])
        self.assertEqual(Path(refs[0]).read_text(), '<robot name="test"/>')
        self.assertEqual(Path(refs[0]).parent, self.cache / 'key')

    def test_cache_rejects_missing_embedded_planning_urdf(self):
        result = emit._write_cache(str(self.cache), 'key', self.payload)
        Path(emit._iter_planning_urdf_paths(result['yaml_path'])[0]).unlink()
        self.assertIsNone(emit._read_cache(str(self.cache), 'key'))

    def test_missing_source_does_not_publish_partial_cache(self):
        self.plan.unlink()
        with self.assertRaises(RuntimeError):
            emit._write_cache(str(self.cache), 'key', self.payload)
        self.assertFalse((self.cache / 'key').exists())

    def test_incomplete_destination_is_rebuilt(self):
        (self.cache / 'key').mkdir(parents=True)
        (self.cache / 'key' / 'payload.json').write_text('{}')
        result = emit._write_cache(str(self.cache), 'key', self.payload)
        self.assertEqual(emit._read_cache(str(self.cache), 'key'), result)
        self.assertTrue(Path(emit._iter_planning_urdf_paths(result['yaml_path'])[0]).is_file())


if __name__ == '__main__':
    unittest.main()
