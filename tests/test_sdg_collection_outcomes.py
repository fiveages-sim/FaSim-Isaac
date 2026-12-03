import importlib.util
from pathlib import Path
import sys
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


def test_failure_stop_saves_without_home_and_blocks_next_round(monkeypatch, tmp_path):
    monkeypatch.setattr(auto_collect, '_resolve_task_ctx', lambda *a: {'cfg': NS(motion={'failure_recovery':'stop'}, done_when={'enabled':True})})
    monkeypatch.setattr(auto_collect, 'start_capture', lambda *a, **kw: (True, str(tmp_path)))
    monkeypatch.setattr(auto_collect, 'run_orchestration', lambda *a, **kw: 1)
    monkeypatch.setattr(auto_collect, 'stop_capture', lambda: (True, {'frames_saved':5, 'stop_reason':'manual'}))
    monkeypatch.setattr(auto_collect, 'trim_and_pack', lambda *a, **kw: {})
    def forbidden(*a, **kw):
        raise AssertionError('must not execute automatic HOME')
    monkeypatch.setattr(auto_collect, 'recover_home', forbidden)
    result = auto_collect.run_round(robot_key='any', task_key='any', out_dir=str(tmp_path), skip_randomize=True)
    assert result['ok'] and result['task_success'] is False
    assert result['requires_scene_reset']
    assert result['motion_log'] == str(tmp_path/'motion.log')
    calls = []
    monkeypatch.setattr(auto_collect, 'run_round', lambda **kw: calls.append(kw) or result)
    auto_collect.run_batch(robot_key='any', task_key='any', rounds=2, do_export=False)
    assert len(calls) == 1


def test_scene_reset_requirement_blocks_retry_even_without_saved_frames(monkeypatch):
    calls = []
    monkeypatch.setattr(auto_collect, 'run_round', lambda **kw: calls.append(kw) or
                        {'ok': False, 'requires_scene_reset': True})
    auto_collect.run_batch(robot_key='any', task_key='any', rounds=2, retries=2,
                           do_export=False)
    assert len(calls) == 1


def test_default_failure_recovery_keeps_home(monkeypatch, tmp_path):
    monkeypatch.setattr(auto_collect, '_resolve_task_ctx', lambda *a:
                        {'cfg': NS(motion={}, done_when={'enabled': True})})
    monkeypatch.setattr(auto_collect, 'start_capture', lambda *a, **kw: (True, str(tmp_path)))
    monkeypatch.setattr(auto_collect, 'run_orchestration', lambda *a, **kw: 1)
    monkeypatch.setattr(auto_collect, 'stop_capture', lambda:
                        (True, {'frames_saved': 5, 'stop_reason': 'manual'}))
    monkeypatch.setattr(auto_collect, 'trim_and_pack', lambda *a, **kw: {})
    calls = []
    monkeypatch.setattr(auto_collect, 'recover_home', lambda *a, **kw: calls.append(kw) or 0)
    result = auto_collect.run_round(robot_key='any', task_key='any',
                                    out_dir=str(tmp_path), skip_randomize=True)
    assert len(calls) == 1
    assert not result.get('requires_scene_reset')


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
