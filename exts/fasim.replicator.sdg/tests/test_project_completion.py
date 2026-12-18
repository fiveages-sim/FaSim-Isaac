"""SDG geometry is evaluated independently of optional queue Judge reports."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fasim.replicator.sdg import auto_collect, motion_launch
from fasim.replicator.sdg.placement_completion import PlacementSequenceChecker


class PoseTargetTests(unittest.TestCase):
    def setUp(self):
        self.rule = dict(id="place", reference="bench", target_xy_m=[.22, .3],
                         xy_tol_m=.01, up_axis="+y", max_tilt_deg=5,
                         z_range=[.1, .25], consecutive_frames=2)

    def evaluate(self, position, quaternion):
        checker = PlacementSequenceChecker(dict(type="placement_sequence", object="part", final=self.rule))
        for i in range(2):
            checker.update({"frame": i, "sim_time": i * .05,
                            "obj/bench_pos": [1, 2, 0], "obj/bench_quat": [.707107, 0, 0, .707107],
                            "obj/part_pos": position, "obj/part_quat": quaternion})
        return checker.finalize()

    def test_offset_and_axis_in_rotated_reference(self):
        # Rz(90) * Rx(90) maps local +Y up and bench offset to [-.30, .22].
        verdict = self.evaluate([.7, 2.22, .2], [.5, .5, .5, .5])
        self.assertAlmostEqual(verdict["metrics"]["xy_m"], 0)
        self.assertAlmostEqual(verdict["metrics"]["tilt_deg"], 0, places=5)

    def test_wrong_side_and_wrong_offset_rejected(self):
        self.assertIsNone(self.evaluate([.7, 2.22, .2], [.5, -.5, -.5, .5]))
        self.assertIsNone(self.evaluate([1, 2, .2], [.5, .5, .5, .5]))

    def test_invalid_rules_rejected(self):
        for changes in (dict(target_xy_m=[1, np.nan]), dict(up_axis="y"), dict(up_axis="+x", yaw_tol_deg=5)):
            with self.assertRaises(ValueError):
                PlacementSequenceChecker(dict(type="placement_sequence", object="part",
                                              final={**self.rule, **changes}))


class JudgeReportTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "judge/run/report.json"
        self.path.parent.mkdir(parents=True)
        self.binding = dict(task_key="carry", scene="A", judge_phases=["lift", "place"])
        self.report = dict(task_key="carry", scene="A", status="PASS",
                           checks=[dict(phase=p, status="PASS") for p in self.binding["judge_phases"]])

    def verify(self):
        return auto_collect._judge_result(self.path.parents[1], self.binding)["ok"]

    def test_export_requires_execution_geometry_and_current_report(self):
        cfg = SimpleNamespace(motion={"require_judge": True}, done_when={"type": "placement_sequence"})
        ctx = {"cfg": cfg, "has_randomize": False}
        for index, (rc, completed, report_ok, expected) in enumerate([
            (0, True, True, True), (0, True, False, False),
            (0, False, True, False), (1, True, True, False),
        ]):
            out = str(self.path.parents[2] / f"episode_{index}")

            def execute(*args, judge_dir, **kwargs):
                self.assertEqual(judge_dir, Path(out) / "judge")
                if report_ok:
                    path = judge_dir / "run/report.json"
                    path.parent.mkdir(parents=True)
                    path.write_text(json.dumps(self.report))
                return rc

            stop = dict(frames_saved=20, stop_reason="task_completed" if completed else "manual")
            with (
                patch.object(auto_collect, "_resolve_task_ctx", return_value=ctx),
                patch.object(motion_launch, "preflight", return_value=(True, self.binding)),
                patch.object(auto_collect, "start_capture", return_value=(True, out)),
                patch.object(auto_collect, "run_orchestration", side_effect=execute),
                patch.object(auto_collect, "stop_capture", return_value=(True, stop)),
                patch.object(auto_collect, "trim_and_pack", return_value={}) as pack,
            ):
                result = auto_collect.run_round(robot_key="robot", task_key="task", out_dir=out, do_export=True)
                self.assertTrue(result["ok"])
                self.assertEqual(result["task_success"], expected)
                self.assertEqual(pack.call_args.kwargs["do_export"], expected)

    def test_requires_actual_complete_success(self):
        self.assertFalse(self.verify())
        self.path.write_text("{")
        self.assertFalse(self.verify())
        for override in (dict(scene="B"), dict(task_key="other"), dict(status="FAIL"),
                         dict(execution_error="interrupted"), dict(checks=[]),
                         dict(checks=self.report["checks"][:1]),
                         dict(checks=self.report["checks"] + [dict(phase="lift", status="WARN")])):
            self.path.write_text(json.dumps({**self.report, **override}))
            self.assertFalse(self.verify(), override)
        self.path.write_text(json.dumps(self.report))
        self.assertTrue(self.verify())
        duplicate = self.path.parents[1] / "another/report.json"
        duplicate.parent.mkdir()
        duplicate.write_text(self.path.read_text())
        self.assertFalse(self.verify())
