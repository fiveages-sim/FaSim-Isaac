from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'exts/fasim.replicator.sdg'))
from fasim.replicator.sdg.completion import CompletionChecker


def frame(ok=True):
    return {'obj/test_tube_pos': [0, 0, -.1] if ok else [1, 0, -.1],
            'obj/test_tube_quat': [1, 0, 0, 0],
            'obj/test_tube_rack_pos': [0, 0, 0],
            'obj/test_tube_rack_quat': [1, 0, 0, 0]}


def checker():
    return CompletionChecker(dict(evaluate_on_stop=True, stop_on_complete=True,
                                  consecutive_frames=3, hole_offset=[0, 0, 0]))


def test_early_success_then_drop_is_final_failure():
    c = checker()
    assert not c.stop_on_complete
    for ok in [True] * 5 + [False] * 3:
        assert c.update(frame(ok)) is None
        assert not c.status()['done']
    assert c.finalize() is None
    assert not c.status()['done']


def test_early_failure_then_complete_finish_is_success():
    c = checker()
    for ok in [False] * 3 + [True] * 3:
        assert c.update(frame(ok)) is None
    assert c.finalize()['reason'] == 'task_completed'
    assert c.status()['done']
    assert len(c._final_window) == 3


@pytest.mark.parametrize('bad', ['missing', 'nan', 'shape', 'tilt'])
def test_invalid_final_frame_cannot_be_success(bad):
    c = checker()
    c.update(frame()); c.update(frame())
    f = frame()
    if bad == 'missing':
        del f['obj/test_tube_quat']
    elif bad == 'nan':
        f['obj/test_tube_quat'] = [np.nan, 0, 0, 0]
    elif bad == 'shape':
        f['obj/test_tube_pos'] = [0, 0]
    else:
        f['obj/test_tube_quat'] = [0, 1, 0, 0]
    c.update(f)
    assert c.finalize() is None


def test_short_round_cannot_satisfy_final_window():
    c = checker()
    c.update(frame()); c.update(frame())
    assert c.finalize() is None


@pytest.mark.parametrize('robot', ['unitree_g1', 'unitree_g1d'])
def test_registered_robot_configs_support_final_evaluation(robot):
    from fasim.replicator.sdg.config_io import load_task_config
    cfg = load_task_config(robot, 'sinopec_test_tube')
    c = CompletionChecker(dict(cfg.done_when, evaluate_on_stop=True))
    p = frame()
    # Use each task's configured local hole; no robot name in the checker.
    p['obj/test_tube_pos'] = c.hole_offset + np.array([0, 0, -.1])
    for _ in range(c.min_consecutive):
        assert c.update(p) is None
    assert c.finalize() is not None
    assert not c.stop_on_complete


def test_custom_object_labels_and_hole_are_configurable():
    c = CompletionChecker(dict(evaluate_on_stop=True, object='part', rack='fixture',
                               hole_offset=[.2, .3, 0], consecutive_frames=1))
    p = {'obj/part_pos': [.2, .3, -.1], 'obj/part_quat': [1, 0, 0, 0],
         'obj/fixture_pos': [0, 0, 0], 'obj/fixture_quat': [1, 0, 0, 0]}
    assert c.update(p) is None
    assert c.finalize()['object'] == 'part'
