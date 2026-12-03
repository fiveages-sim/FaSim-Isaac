"""Regression coverage for moved batches, explicit paths and model isolation."""
import importlib.util
import json
from pathlib import Path
import shutil
import sys

import numpy as np
import pytest

EXT = Path(__file__).resolve().parents[1] / 'exts/fasim.replicator.sdg'
sys.path.insert(0, str(EXT))
from fasim.replicator.sdg.episode_context import frames_for_episode, model_for_episode, snapshot_model
from fasim.replicator.sdg.fk import resolve_urdf_from_config
from fasim.replicator.sdg.config_io import planning_paths


def test_fk_diagnostic_uses_moving_base_for_final_verdict(tmp_path):
    from fasim.replicator.sdg.fk import TcpFK, analyze_episode, rpy_to_matrix
    urdf = tmp_path / 'model.urdf'
    urdf.write_text('''<robot name="moving_base">
      <link name="base_link"/><link name="tip"/>
      <joint name="slide" type="prismatic"><parent link="base_link"/>
        <child link="tip"/><origin xyz="0.4 0 0"/><axis xyz="1 0 0"/>
      </joint></robot>''')
    fk = TcpFK(urdf, ee_frames={'left': 'tip'})
    q = np.zeros((3, 1))
    track = (np.array([[0., 0., 0.], [.02, 0., 0.], [.04, 0., 0.]]),
             np.array([rpy_to_matrix(0., angle, 0.) for angle in [0., .04, .08]]))
    pos, quat = fk.tcp_poses_with_base(q, ['slide'], track)['left']
    fk.base_t, fk.base_R = track[0][0], track[1][0]
    assert not fk.validate_against({'left': pos}, {}, q, ['slide'])['ok']
    assert fk.validate_against({'left': pos}, {}, q, ['slide'], base_track=track)['ok']
    assert not fk.validate_against({'left': pos + .01}, {}, q, ['slide'], base_track=track)['ok']
    ep = tmp_path / 'episode.npz'
    np.savez(ep, joint_names=['slide'], joint_pos=q, t=[0., .05, .10],
             left_pos=pos, left_quat=quat)
    result = analyze_episode(ep, urdf_path=urdf, ee_frames={'left': 'tip'})
    assert result['validate']['ok']
    assert result['validate']['per_side']['left']['max_mm'] == 0.


def test_moved_batch_paths_and_pinned_model(tmp_path):
    batch = tmp_path / 'batch'
    raw = batch / 'raw/run_001'
    processed = batch / 'npz/run_001'
    (raw / 'frames').mkdir(parents=True)
    processed.mkdir(parents=True)
    urdf = tmp_path / 'source.urdf'
    urdf.write_text('<robot name="test"/>')
    pinned = snapshot_model(raw, urdf, {'tool': 'custom_tip'}, selected_at='capture_arm')
    meta = dict(robot_key='unknown_robot', planning={}, fk_model=pinned, source_session=str(raw))
    (raw/'session.json').write_text(json.dumps(meta))
    (processed/'episode.npz').touch()
    (raw/'episode.npz').symlink_to('../../npz/run_001/episode.npz')
    moved = tmp_path/'moved'
    batch.rename(moved)
    urdf.unlink()
    for ep in (moved/'raw/run_001/episode.npz', moved/'npz/run_001/episode.npz'):
        assert frames_for_episode(ep, meta) == moved/'raw/run_001/frames'
        model, frames, _ = model_for_episode(ep, meta)
        assert model.read_text() == '<robot name="test"/>'
        assert frames == {'tool': 'custom_tip'}
    model.write_text('tampered')
    with pytest.raises(ValueError, match='SHA256'):
        model_for_episode(ep, meta)


def test_explicit_overrides_are_authoritative(tmp_path):
    frame_dir = tmp_path/'custom_images'
    frame_dir.mkdir()
    assert frames_for_episode(tmp_path/'elsewhere.npz', frames_dir=frame_dir) == frame_dir
    with pytest.raises(FileNotFoundError):
        frames_for_episode(tmp_path/'elsewhere.npz', frames_dir=tmp_path/'missing')
    with pytest.raises(FileNotFoundError):
        resolve_urdf_from_config({'urdf': str(tmp_path/'missing.urdf')}, 'anything')
    urdf = tmp_path/'robot.urdf'
    urdf.touch()
    assert model_for_episode(tmp_path/'episode.npz', {'robot_key': 'not_installed'}, urdf=urdf)[0] == urdf
    with pytest.raises(ValueError, match='拒绝跨机器人'):
        model_for_episode(tmp_path/'episode.npz', {})


def test_robot_scoped_cache_and_relative_config(tmp_path):
    for robot in ('robot_a', 'robot_b'):
        directory = tmp_path/robot/'planning_urdf'
        directory.mkdir(parents=True)
        (directory/'planning.urdf').touch()
    ep = tmp_path/'episode.npz'
    model, frames, report = model_for_episode(ep, dict(robot_key='robot_a', planning={
        'urdf': 'auto', 'cache_dir': str(tmp_path), 'ee_frames': {'left':'tool0'}}))
    assert model == tmp_path/'robot_a/planning_urdf/planning.urdf'
    assert frames == {'left':'tool0'}
    cfg = planning_paths({'urdf':'assets/model.urdf','cache_dir':'cache'}, tmp_path/'robot.yaml')
    assert cfg['urdf'] == str(tmp_path/'assets/model.urdf')


def test_camera_missing_frames_and_depth_denominator(tmp_path):
    spec = importlib.util.spec_from_file_location('camera_shots_test', EXT/'scripts/camera_shots.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    np.savez(tmp_path/'frame_0.npz', any_rgb=np.full((2,2,3), 100), any_depth=[[0,1],[1,1]])
    np.savez(tmp_path/'frame_1.npz', unrelated=[1])
    (tmp_path/'frame_2.npz').write_text('not a zip')
    report = module.check_frames(sorted(tmp_path.glob('*.npz')), 'any')
    assert report['depth_invalid_frac'] == .25
    assert report['missing_rgb'] == 1
    assert report['unreadable_frames'] == 1
    assert report['errors']


def test_diag_marks_unperformed_checks_incomplete(tmp_path, capsys):
    spec = importlib.util.spec_from_file_location('sdg_cli_diag_test', EXT/'scripts/cli.py')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    ep = tmp_path/'episode.npz'
    p = np.array([[0.,0.,0.], [.02,0.,0.]])
    np.savez(ep, joint_names=['j'], joint_pos=[[0.],[.1]], joint_pos_cmd=[[0.],[.1]],
             t=[0.,.05], left_pos=p, right_pos=p, meta=json.dumps({}))
    args = module.build_parser().parse_args(['diag',str(ep)])
    assert module.cmd_diag(args) == 3
    output = capsys.readouterr().out
    assert '检查未完成' in output
    assert '全部通过' not in output


def test_pack_archives_model_and_custom_tip_for_offline_diagnosis(tmp_path):
    from fasim.replicator.sdg.pack import pack_episode
    raw = tmp_path/'session'
    (raw/'frames').mkdir(parents=True)
    urdf = tmp_path/'model.urdf'
    urdf.write_text('''<robot name="generic">
      <link name="base"/><link name="custom_tip"/>
      <joint name="slide" type="prismatic"><parent link="base"/><child link="custom_tip"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
      </joint></robot>''')
    (raw/'session.json').write_text(json.dumps(dict(robot_key='not_installed', physics_dt=.005,
        every=10, planning=dict(urdf=str(urdf), ee_frames={'left':'custom_tip'}))))
    for i in range(3):
        np.savez(raw/'frames'/f'frame_{i:06}.npz', joint_names=['slide'], joint_pos=[[i*.01]],
                 joint_pos_cmd=[[i*.01+.001]], sim_step=i*10,
                 left_pos=[i*.01,0,0], left_quat=[1.,0,0,0])
    out = pack_episode(raw)
    with np.load(out) as z:
        meta = json.loads(str(z['meta']))
        assert meta['fk_model']['selected_at'] == 'pack'
        assert 'left_cmd_pos' in z.files
    urdf.unlink()
    model, frames, _ = model_for_episode(out, meta)
    assert model.is_file() and frames == {'left':'custom_tip'}
