"""Full source-to-LeRobot check, executed in the training Python environment."""
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from fasim.replicator.sdg.export_lerobot import _load_ee_actions, _image_to_hwc_u8
from fasim.replicator.sdg._lerobot_export_worker import _quat_delta
from fasim.replicator.sdg.export_contract import transform_pose, validate, select_contracts


def verify(request):
    import av
    import pyarrow.parquet as pq
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    root = Path(request['dataset'])
    manifest = request['manifest']
    sources = manifest['sources']
    info = json.loads((root/'meta/info.json').read_text())
    features = info['features']
    asp = manifest['action_space']
    if asp not in ('absolute', 'delta', 'ee_delta', 'ee_absolute', 'ee_absolute_gripper'):
        raise ValueError(f'尚未支持验证的 action_space: {asp}')
    if info['total_episodes'] != len(sources) or info['total_frames'] != sum(s['frames'] for s in sources):
        raise ValueError('来源与导出的 episode/帧数不一致')
    rows = []
    for p in sorted((root/'data').rglob('*.parquet')):
        rows.extend(pq.read_table(p).to_pylist())
    rows.sort(key=lambda r: r['index'])
    if len(rows) != info['total_frames'] or [r['index'] for r in rows] != list(range(len(rows))):
        raise ValueError('数据索引不完整或有重复')
    episodes = []
    for p in sorted((root/'meta/episodes').rglob('*.parquet')):
        episodes.extend(pq.read_table(p).to_pylist())
    episodes.sort(key=lambda r: r['episode_index'])
    if len(episodes) != len(sources):
        raise ValueError('episode 元数据不完整')
    frame_lists = []
    unretained = set()
    offset = 0
    for ep_i, source in enumerate(sources):
        session = Path(source['path'])
        frames = sorted((session/'frames').glob('frame_*.npz'))
        if len(frames) != source['frames'] or episodes[ep_i]['length'] != len(frames):
            raise ValueError(f'{session.name}: 缺失原始帧或 episode 长度不符')
        frame_lists.append(frames)
        contracts = info.get('sdg_export', {}).get('contracts')
        contract = validate(contracts[ep_i]) if contracts else {}
        select_contracts([json.loads((session/'session.json').read_text())], contract)
        ee = (_load_ee_actions(session/'episode.npz', len(frames), asp.endswith('_gripper'), contract)
              if asp.startswith('ee_absolute') else None)
        if ee is not None and len(ee) != len(frames):
            raise ValueError('FK 指令帧数不完整')
        for i, path in enumerate(frames):
            row = rows[offset+i]
            if row['episode_index'] != ep_i or row['frame_index'] != i:
                raise ValueError('episode 顺序与来源不一致')
            if abs(row['timestamp'] - i/info['fps']) > 1e-4:
                raise ValueError('导出时间轴不一致')
            with np.load(path, allow_pickle=False) as z:
                expected = {'observation.state': np.asarray(z['joint_pos']).reshape(-1)}
                retained = {'joint_pos'}
                if ee is not None:
                    expected['action'] = ee[i]
                elif asp == 'absolute':
                    key = 'joint_pos_cmd' if 'joint_pos_cmd' in z.files else 'joint_pos'
                    expected['action'] = np.asarray(z[key]).reshape(-1)
                    retained.add(key)
                elif asp == 'delta':
                    expected['action'] = np.zeros_like(expected['observation.state'])
                    if i+1 < len(frames):
                        with np.load(frames[i+1]) as nxt:
                            expected['action'] = nxt['joint_pos'].reshape(-1)-expected['observation.state']
                else:
                    action = []
                    if i+1 < len(frames):
                        with np.load(frames[i+1]) as nxt:
                            for side in ('left', 'right'):
                                action.extend(nxt[f'{side}_pos'].reshape(-1)[:3]-z[f'{side}_pos'].reshape(-1)[:3])
                                action.extend(_quat_delta(z[f'{side}_quat'], nxt[f'{side}_quat']))
                    expected['action'] = action or np.zeros(14)
                for key, suffix in [('observation.ee', ''), ('observation.ee_cmd', '_cmd')]:
                    if key in features:
                        keys = [f'{side}{suffix}_{field}' for side in ('left', 'right')
                                for field in ('pos', 'quat') if f'{side}{suffix}_{field}' in z.files]
                        values = []
                        for j in range(0, len(keys), 2):
                            pos, quat = transform_pose(z[keys[j]].reshape(-1), z[keys[j+1]].reshape(-1), contract)
                            values.extend([pos, quat])
                        expected[key] = np.concatenate(values)
                        retained.update(keys)
                for key in features:
                    if key.startswith('observation.objects.'):
                        label = key[len('observation.objects.'):]
                        keys = [f'obj/{label}_{field}' for field in ('pos', 'quat')]
                        values = []
                        for j in range(0, len(keys), 2):
                            pos, quat = transform_pose(z[keys[j]].reshape(-1), z[keys[j+1]].reshape(-1), contract)
                            values.extend([pos, quat])
                        expected[key] = np.concatenate(values)
                        retained.update(keys)
                    elif key.startswith('observation.images.'):
                        retained.add(key[len('observation.images.'):]+'_rgb')
                for key, value in expected.items():
                    actual = np.asarray(row[key], dtype=np.float32)
                    value = np.asarray(value, dtype=np.float32)
                    if (actual.shape != value.shape or not np.isfinite(actual).all()
                            or not np.isfinite(value).all()
                            or not np.allclose(actual, value, atol=2e-6, rtol=1e-6)):
                        raise ValueError(f'{session.name}/{i}: {key} 不匹配或含非法数值')
                unretained.update(set(z.files)-retained)
        offset += len(frames)
        print(f'[archive-check] {session.name}: 全部 {len(frames)} 帧数值一致', flush=True)
    # Decode each physical video file once. v3 may concatenate several episodes.
    video_results = {}
    for key, feature in features.items():
        if not key.startswith('observation.images.'):
            continue
        if feature['dtype'] != 'video':
            raise ValueError('当前清理验证仅支持 video 图像导出；image 导出请保留原始数据')
        cam = key[len('observation.images.'):]
        groups = {}
        for ep_i, ep in enumerate(episodes):
            path = root/info['video_path'].format(video_key=key,
                chunk_index=ep[f'videos/{key}/chunk_index'], file_index=ep[f'videos/{key}/file_index'])
            mapping = groups.setdefault(path, {})
            start = round(ep[f'videos/{key}/from_timestamp']*info['fps'])
            for i, raw in enumerate(frame_lists[ep_i]):
                if start+i in mapping:
                    raise ValueError('视频 episode 时间范围重叠')
                mapping[start+i] = raw
        count = 0
        worst_mae = 0.
        for path, mapping in groups.items():
            seen = set()
            with av.open(str(path)) as video:
                for frame in video.decode(video=0):
                    index = round(float(frame.time)*info['fps'])
                    if index not in mapping or index in seen:
                        raise ValueError(f'视频帧索引缺失/重复/超出范围: {path}/{index}')
                    seen.add(index)
                    rgb = frame.to_ndarray(format='rgb24')
                    with np.load(mapping[index], allow_pickle=False) as raw:
                        original = _image_to_hwc_u8(raw[cam+'_rgb'])
                    if tuple(rgb.shape) != tuple(feature['shape']) or rgb.shape != original.shape:
                        raise ValueError(f'{cam}: 图像尺寸不一致')
                    mae = float(np.abs(rgb.astype(np.int16)-original.astype(np.int16)).mean())
                    if mae > 8:
                        raise ValueError(f'{cam}/{index}: 编码后图像与源图差异过大 MAE={mae:.3f}')
                    worst_mae = max(worst_mae, mae)
                    count += 1
            if seen != set(mapping):
                raise ValueError(f'视频缺帧: {path}')
        video_results[cam] = dict(frames=count, shape=feature['shape'], max_rgb_mae=worst_mae)
        print(f'[archive-check] {cam}: {count} 帧解码完整，最大 RGB MAE={worst_mae:.3f}', flush=True)
    # Exercise the same public loader used by training as well as the sequential check.
    ds = LeRobotDataset('local/sdg_archive_check', root=root, video_backend='pyav', download_videos=False)
    for i in sorted({0, len(ds)//2, len(ds)-1}):
        ds[i]
    return dict(ok=True, frames=len(rows), episodes=len(sources), video=video_results,
                action_space=asp, features=sorted(features), raw_only_fields=sorted(unretained),
                image_comparison='full decode; RGB mean absolute error <= 8/255 (lossy video)')


if __name__ == '__main__':
    request = json.loads(Path(sys.argv[1]).read_text())
    result = verify(request)
    Path(request['output']).write_text(json.dumps(result, ensure_ascii=False, indent=2))
