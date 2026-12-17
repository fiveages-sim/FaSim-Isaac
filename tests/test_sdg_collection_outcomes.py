import importlib.util
from pathlib import Path
import sys
import pytest
from types import SimpleNamespace as NS

ROOT = Path(__file__).resolve().parents[1]
EXT = ROOT / 'exts/fasim.replicator.sdg'
sys.path.insert(0, str(EXT))
from fasim.replicator.sdg import auto_collect, motion_launch


def test_menu_does_not_call_saved_failures_successes():
    spec = importlib.util.spec_from_file_location('menu_outcomes', EXT/'scripts/sdg_menu.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    lines = module.collection_summary_lines([{'ok': True, 'task_success': False}] * 2)
    assert '2/2' in lines[0]
    assert '成功 0 轮，失败 2 轮' in lines[1]
    assert '全部成功' not in ''.join(lines)
    assert '未判定 1 轮' in module.collection_summary_lines([{'ok': True}])[1]


@pytest.mark.parametrize('robot', ['unitree_g1', 'unitree_g1d', 'custom_robot'])
def test_task_failure_finishes_each_round_without_sdg_motion(monkeypatch, tmp_path, robot):
    # Even legacy stop configuration must not let an outcome control motion.
    monkeypatch.setattr(auto_collect, '_resolve_task_ctx', lambda *a:
                        {'cfg': NS(motion={'failure_recovery': 'stop'}, done_when={'enabled': True})})
    events = []
    monkeypatch.setattr(auto_collect, 'ensure_snapshot', lambda *a: True)
    monkeypatch.setattr(auto_collect, 'randomize_once', lambda *a: (events.append('randomize') or True, {}))
    monkeypatch.setattr(auto_collect, 'start_capture', lambda *a, **kw:
                        (events.append('capture_start') or True, str(tmp_path)))
    def motion(*a, **kw):
        events.extend(['actions', 'HOME'])
        return 0
    monkeypatch.setattr(auto_collect, 'run_orchestration', motion)
    monkeypatch.setattr(auto_collect, 'stop_capture', lambda:
                        (events.append('capture_stop_and_evaluate') or True,
                         {'frames_saved': 5, 'stop_reason': 'manual'}))
    monkeypatch.setattr(auto_collect, 'trim_and_pack', lambda *a, **kw: {})
    def forbidden(*a, **kw):
        raise AssertionError('SDG must not add motion or terminate standing')
    monkeypatch.setattr(auto_collect, 'recover_home', forbidden)
    results = auto_collect.run_batch(robot_key=robot, task_key='custom_task', rounds=3, do_export=False)
    assert len(results) == 3
    assert all(r['ok'] and not r['task_success'] and r['motion_completed'] for r in results)
    assert events == ['randomize', 'capture_start', 'actions', 'HOME', 'capture_stop_and_evaluate'] * 3


def test_default_batch_continues_infrastructure_failures_without_extra_attempts(monkeypatch):
    calls = []
    monkeypatch.setattr(auto_collect, 'run_round', lambda **kw: calls.append(kw) or
                        {'ok': False, 'failed_at': 'randomize'})
    results = auto_collect.run_batch(robot_key='any', task_key='any', rounds=3, do_export=False)
    assert len(calls) == len(results) == 3


def test_user_interrupt_stops_even_with_saved_frames_and_retries(monkeypatch, tmp_path):
    monkeypatch.setattr(auto_collect, '_resolve_task_ctx', lambda *a:
                        {'cfg': NS(done_when={'enabled': True})})
    monkeypatch.setattr(auto_collect, 'start_capture', lambda *a, **kw: (True, str(tmp_path)))
    calls = []
    monkeypatch.setattr(auto_collect, 'run_orchestration', lambda *a, **kw: calls.append('interrupt') or 130)
    monkeypatch.setattr(auto_collect, 'stop_capture', lambda:
                        (True, {'frames_saved': 5, 'stop_reason': 'task_completed'}))
    monkeypatch.setattr(auto_collect, 'trim_and_pack', lambda *a, **kw: {})
    results = auto_collect.run_batch(robot_key='any', task_key='any', rounds=3,
                                    retries=2, skip_randomize=True, do_export=False)
    assert calls == ['interrupt']
    assert results[0]['interrupted'] and not results[0]['task_success']


def test_task_without_geometry_detector_uses_motion_completion(monkeypatch, tmp_path):
    monkeypatch.setattr(auto_collect, '_resolve_task_ctx', lambda *a: {'cfg': NS(done_when={})})
    monkeypatch.setattr(auto_collect, 'start_capture', lambda *a, **kw: (True, str(tmp_path)))
    monkeypatch.setattr(auto_collect, 'run_orchestration', lambda *a, **kw: 0)
    monkeypatch.setattr(auto_collect, 'stop_capture', lambda:
                        (True, {'frames_saved': 5, 'stop_reason': 'manual'}))
    monkeypatch.setattr(auto_collect, 'trim_and_pack', lambda *a, **kw: {})
    result = auto_collect.run_round(robot_key='custom_robot', task_key='custom_task', skip_randomize=True)
    assert result['task_success'] and result['motion_completed']


def test_foreground_motion_log_preserves_output_and_exit_code(monkeypatch, tmp_path, capsys):
    info = {'workspace':str(tmp_path), 'robot':'r', 'task_key':'t', 'sdg_robot':'r',
            'sdg_task':'t', 'repo':str(tmp_path), 'activate':''}
    monkeypatch.setattr(motion_launch, 'preflight', lambda **kw: (True, info))
    monkeypatch.setattr(motion_launch, '_wrap_shell', lambda *a: [sys.executable, '-c',
        'import sys; print("specific failure"); sys.exit(7)'])
    log = tmp_path/'motion.log'
    assert motion_launch.run_motion(robot_key='r', task_key='t', log_path=str(log)) == 7
    assert 'specific failure' in log.read_text()
    assert 'specific failure' in capsys.readouterr().out
