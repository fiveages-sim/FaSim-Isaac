"""Mixed camera sizes must survive filtering and LeRobot feature construction."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'exts/fasim.replicator.sdg'))
from fasim.replicator.sdg import capture_profile as cp, export_lerobot as ex
from fasim.replicator.sdg import _lerobot_export_worker as worker


@pytest.fixture(autouse=True)
def mocked_exports_do_not_write_real_dataset_provenance(monkeypatch):
    from fasim.replicator.sdg import archive
    monkeypatch.setattr(archive, 'record_export', lambda *args: None)


def make_session(path, sizes=None, count=5, metadata=True):
    sizes = sizes if sizes is not None else {'head': (32, 18), 'wrist': (16, 12)}
    (path / 'frames').mkdir(parents=True)
    meta = dict(robot_key='test', task_key='test', every=10, physics_hz_setting=200,
                cameras=[dict(name=k, size=list(v)) for k, v in sizes.items()],
                what=['joint'] + (['camera'] if sizes else []))
    if metadata:
        (path / 'session.json').write_text(json.dumps(meta))
    for i in range(count):
        values = {f'{k}_rgb': np.zeros((h, w, 4), dtype=np.uint8)
                  for k, (w, h) in sizes.items()}
        values.update(joint_pos=np.zeros(2, dtype=np.float32),
                      joint_pos_cmd=np.ones(2, dtype=np.float32))
        np.savez(path / 'frames' / f'frame_{i:06d}.npz', **values)
    return path


def change_frame(session, index, key, value):
    p = session / 'frames' / f'frame_{index:06d}.npz'
    with np.load(p) as z:
        values = dict(z)
    if value is None:
        del values[key]
    else:
        values[key] = value
    np.savez(p, **values)


@pytest.mark.parametrize('sizes', [
    {'head': (1280, 720), 'wrist_left': (640, 480), 'wrist_right': (640, 480)},
    {'head': (640, 480), 'wrist_left': (640, 480), 'wrist_right': (640, 480)},
    {'custom_camera': (32, 18)}, {},
])
def test_valid_camera_layouts(tmp_path, sizes):
    s = make_session(tmp_path / 'run', sizes, count=1)
    assert not cp.is_failed_session(s)
    assert cp.camera_shapes(s) == {k: (h, w) for k, (w, h) in sizes.items()}


@pytest.mark.parametrize('value', [None, np.zeros((18, 32, 4), np.uint8),
                                  np.zeros((0, 16, 4), np.uint8),
                                  np.zeros((12, 16, 1), np.uint8)])
@pytest.mark.parametrize('index', [0, 2, 4])
def test_missing_swapped_empty_or_invalid_image_rejected(tmp_path, value, index):
    s = make_session(tmp_path / 'run')
    change_frame(s, index, 'wrist_rgb', value)
    assert cp.is_failed_session(s)


def test_legacy_without_metadata_checks_per_camera_consistency(tmp_path):
    s = make_session(tmp_path / 'run', metadata=False)
    assert not cp.is_failed_session(s)
    change_frame(s, 4, 'wrist_rgb', np.zeros((18, 32, 4), np.uint8))
    assert cp.is_failed_session(s)


def test_empty_failed_and_corrupt_sessions(tmp_path):
    s = make_session(tmp_path / 'empty', count=0)
    assert cp.is_failed_session(s)
    s = make_session(tmp_path / 'failed')
    (s / '.capture_failed.json').write_text('{}')
    assert cp.is_failed_session(s)
    s = make_session(tmp_path / 'corrupt')
    (s / 'frames/frame_000000.npz').write_bytes(b'broken')
    assert cp.is_failed_session(s)


def test_invalid_metadata_and_declared_missing_camera(tmp_path):
    s = make_session(tmp_path / 'run')
    p = s / 'session.json'
    meta = json.loads(p.read_text())
    meta['cameras'][0]['size'] = [0, 18]
    p.write_text(json.dumps(meta))
    assert cp.is_failed_session(s)
    meta['cameras'] = []
    p.write_text(json.dumps(meta))
    for i in range(5):
        for key in ('head_rgb', 'wrist_rgb'):
            change_frame(s, i, key, None)
    assert cp.is_failed_session(s)


@pytest.mark.parametrize('videos', [True, False])
def test_export_builds_each_camera_feature(tmp_path, monkeypatch, videos):
    s = make_session(tmp_path / 'run')
    requests = []
    def run(args):
        requests.append(json.loads(Path(args[-1]).read_text()))
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr(ex.subprocess, 'run', run)
    result = ex.export_session(s, tmp_path / 'out', lerobot_python=sys.executable,
                               use_videos=videos)
    assert result['frames'] == 5
    features = requests[0]['features']
    assert features['observation.images.head']['shape'] == [18, 32, 3]
    assert features['observation.images.wrist']['shape'] == [12, 16, 3]
    assert features['observation.images.head']['dtype'] == ('video' if videos else 'image')


def test_cross_episode_mismatch_rejected_even_via_direct_export(tmp_path):
    a = make_session(tmp_path / 'a')
    b = make_session(tmp_path / 'b', {'head': (16, 12), 'wrist': (16, 12)})
    assert not cp.compare([a, b]).ok
    with pytest.raises(ValueError, match='跨会话相机配置不同'):
        ex.export_session([a, b], tmp_path / 'out', lerobot_python=sys.executable)


@pytest.mark.parametrize('failure', ['missing', 'shape', 'save', 'finalize', None])
def test_worker_rejects_unsampled_corruption_and_write_failures(tmp_path, monkeypatch, failure):
    s = make_session(tmp_path / 'run')
    if failure in ('missing', 'shape'):
        change_frame(s, 1, 'wrist_rgb', None if failure == 'missing'
                     else np.zeros((18, 32, 4), np.uint8))
        assert not cp.is_failed_session(s)  # frame 1 is outside the quick sample
    calls = []
    class Dataset:
        @classmethod
        def create(cls, **kwargs):
            obj = cls()
            obj.features = kwargs['features']
            return obj
        def add_frame(self, frame):
            calls.append(frame)
        def save_episode(self):
            if failure == 'save':
                raise RuntimeError('save failed')
        def finalize(self):
            if failure == 'finalize':
                raise RuntimeError('finalize failed')
    monkeypatch.setitem(sys.modules, 'lerobot.datasets.lerobot_dataset',
                        SimpleNamespace(LeRobotDataset=Dataset))
    def run(args):
        return SimpleNamespace(returncode=worker.main(args[-1]))
    monkeypatch.setattr(ex.subprocess, 'run', run)
    if failure:
        with pytest.raises(RuntimeError):
            ex.export_session(s, tmp_path / 'out', lerobot_python=sys.executable)
    else:
        ex.export_session(s, tmp_path / 'out', lerobot_python=sys.executable)
        assert len(calls) == 5
        assert calls[0]['observation.images.wrist'].shape == (12, 16, 3)
