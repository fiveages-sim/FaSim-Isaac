"""Exercise capture's real detector setup without loading Isaac rendering modules."""
import ast
import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1] / 'exts/fasim.replicator.sdg'
spec = importlib.util.spec_from_file_location('completion', ROOT / 'fasim/replicator/sdg/completion.py')
completion = importlib.util.module_from_spec(spec)
spec.loader.exec_module(completion)
tree = ast.parse((ROOT / 'scripts/live_capture.py').read_text())
arm = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'arm_capture')
start = next(i for i, n in enumerate(arm.body) if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'done_checker' for t in n.targets))
end = next(i for i in range(start + 1, len(arm.body)) if isinstance(arm.body[i], ast.Import))
function = ast.FunctionDef(name='_setup_detector', args=ast.arguments(posonlyargs=[], args=[], kwonlyargs=[], kw_defaults=[], defaults=[]), body=arm.body[start:end]+[ast.Return(value=ast.Name(id='done_checker', ctx=ast.Load()))], decorator_list=[])
setup = compile(ast.fix_missing_locations(ast.Module(body=[function], type_ignores=[])), '<capture detector setup>', 'exec')

class DetectorStartupTests(unittest.TestCase):
    def check_setup(self, current, previous, automatic=False):
        package = ModuleType('fasim.replicator.sdg'); package.completion = completion
        env = {'task': SimpleNamespace(done_when={'object': 'tube', 'rack': 'rack'}),
               'evaluate_on_stop': automatic, 'obj_views': current, '_S': {'obj_views': previous}, '_log': lambda msg: None}
        with patch.dict(sys.modules, {'fasim.replicator.sdg': package}):
            exec(setup, env)
            return env['_setup_detector']()

    def check_placement(self, current_static, capture_ee=True):
        sys.path.insert(0, str(ROOT))
        try:
            from fasim.replicator.sdg.placement_completion import PlacementSequenceChecker
        finally:
            sys.path.pop(0)
        import yaml
        cfg = yaml.safe_load((ROOT / 'configs/fiveages_w2/tasks/parcel_relay.yaml').read_text())['done_when']
        failures = []
        env = {'task': SimpleNamespace(done_when=cfg), 'evaluate_on_stop': True,
               'obj_views': {'parcel': object()}, 'static_objects': current_static,
               'ee_links': {'right': object(), 'left': object()} if capture_ee else {},
               'dof_names': ['right_gripper_joint', 'left_gripper_joint'],
               '_log': lambda msg: None, '_mark_failed': failures.append}
        exec(setup, env)
        return env['_setup_detector'](), failures

    def test_placement_uses_static_references_and_actual_tools(self):
        c, errors = self.check_placement(dict.fromkeys(['source_zone','handover_zone','destination_zone']))
        self.assertIsNotNone(c)
        self.assertEqual(errors, [])
        self.assertFalse(c.stop_on_complete)

    def test_placement_refuses_missing_capture_dependencies(self):
        c, errors = self.check_placement({})
        self.assertIsNone(c)
        self.assertEqual(len(errors), 1)
        c, errors = self.check_placement(dict.fromkeys(['source_zone','handover_zone','destination_zone']), False)
        self.assertIsNone(c)
        self.assertEqual(len(errors), 1)

    def test_first_capture_uses_current_objects(self):
        self.assertIsNotNone(self.check_setup({'tube': object(), 'rack': object()}, {}))

    def test_automatic_capture_forces_final_evaluation_for_any_robot(self):
        c = self.check_setup({'tube': object(), 'rack': object()}, {}, automatic=True)
        self.assertTrue(c.evaluate_on_stop)
        self.assertFalse(c.stop_on_complete)

    def test_previous_task_does_not_disable_new_task(self):
        self.assertIsNotNone(self.check_setup({'tube': object(), 'rack': object()}, {'old': object()}))

    def test_stale_objects_cannot_enable_missing_current_objects(self):
        self.assertIsNone(self.check_setup({}, {'tube': object(), 'rack': object()}))

if __name__ == '__main__':
    unittest.main()
