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
setup = compile(ast.Module(body=arm.body[start:end], type_ignores=[]), '<capture detector setup>', 'exec')

class DetectorStartupTests(unittest.TestCase):
    def check_setup(self, current, previous, automatic=False):
        package = ModuleType('fasim.replicator.sdg'); package.completion = completion
        env = {'task': SimpleNamespace(done_when={'object': 'tube', 'rack': 'rack'}),
               'evaluate_on_stop': automatic, 'obj_views': current, '_S': {'obj_views': previous}, '_log': lambda msg: None}
        with patch.dict(sys.modules, {'fasim.replicator.sdg': package}):
            exec(setup, env)
        return env['done_checker']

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
