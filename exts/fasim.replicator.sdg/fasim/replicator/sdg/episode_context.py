"""Resolve offline inputs without guessing a robot from a globally newest URDF.

Keep the lexical episode path: raw/<run>/episode.npz may link to npz/<run>.
Explicit paths are authoritative; invalid overrides must not silently fall back.
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path

import yaml


def read_json(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def episode_metadata(data):
    return json.loads(str(data['meta'])) if 'meta' in data else {}


def expand_path(value):
    return Path(os.path.expandvars(str(value))).expanduser().absolute()


def session_for_episode(episode, meta=None, session_dir=None):
    if session_dir:
        p = expand_path(session_dir)
        if not p.is_dir():
            raise FileNotFoundError(f'--session-dir 不存在: {p}')
        return p
    path = expand_path(episode)
    candidates = [path.parent]
    for p in (path, path.resolve()):
        if p.parent.parent.name == 'npz':
            candidates.append(p.parent.parent.parent / 'raw' / p.parent.name)
    if (meta or {}).get('source_session'):
        candidates.append(expand_path(meta['source_session']))
    for p in candidates:
        if (p / 'session.json').is_file() or (p / 'frames').is_dir():
            return p
    return None


def frames_for_episode(episode, meta=None, *, session_dir=None, frames_dir=None):
    if frames_dir:
        p = expand_path(frames_dir)
    else:
        session = session_for_episode(episode, meta, session_dir)
        p = session / 'frames' if session else None
    if p is None or not p.is_dir():
        raise FileNotFoundError(f'找不到原始相机帧目录: {p}; 可用 --frames-dir 或 --session-dir 指定')
    return p


def model_for_episode(episode, meta=None, *, robot_key=None, urdf=None,
                      ee_frames=None, session_dir=None):
    from .config_io import load_robot_config, planning_paths
    from .fk import resolve_urdf_from_config

    meta = dict(meta or {})
    session = session_for_episode(episode, meta, session_dir)
    session_meta = read_json(session / 'session.json') if session else {}
    combined = {**session_meta, **meta}
    batch = session.parent.parent if session and session.parent.name == 'raw' else None
    batch_meta = read_json(batch / 'batch.json') if batch else {}
    robot = robot_key or combined.get('robot_key') or batch_meta.get('robot')
    planning = combined.get('planning')
    source = '采集配置快照'
    if planning is None and batch and (batch / 'config/robot.yaml').is_file() and not robot_key:
        planning = (yaml.safe_load((batch / 'config/robot.yaml').read_text()) or {}).get('planning', {})
        planning = planning_paths(planning, batch / 'config/robot.yaml')
        source = '批次配置快照'
    if planning is None or robot_key:
        try:
            planning = dict(load_robot_config(robot).planning) if robot else {}
        except Exception:
            if not urdf:
                raise
            planning = {}  # Explicit offline URDF works even without an installed robot package.
        source = '当前机器人配置'
    planning = dict(planning)
    frames = dict(ee_frames or planning.get('ee_frames') or {}) or None
    pinned = combined.get('fk_model')
    if urdf:
        path = expand_path(urdf)
        source = '--urdf 显式覆盖'
        frames = ee_frames or (pinned or {}).get('ee_frames') or frames
    elif combined.get('fk_model_error') and not robot_key:
        raise ValueError('采集时模型快照失败: ' + combined['fk_model_error'] + '; 请显式 --urdf')
    elif pinned and not robot_key:
        frames = ee_frames or pinned.get('ee_frames') or frames
        if not session:
            raise FileNotFoundError('模型快照需要原始会话；请用 --session-dir 或 --urdf 指定')
        path = session / pinned['session_relative_path']
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != pinned['sha256']:
            raise ValueError(f'模型快照缺失或 SHA256 不匹配: {path}; 请恢复快照或显式 --urdf')
        source = f"固定模型快照（{pinned.get('selected_at', 'unknown')}）"
    else:
        raw = str(planning.get('urdf') or 'auto')
        if raw.lower() in ('auto', 'cache', 'cached') and not robot:
            raise ValueError('缺少 robot_key，拒绝跨机器人猜 URDF；请给 --robot 或 --urdf')
        path = resolve_urdf_from_config(planning, robot_key=robot)
        if raw.lower() in ('auto', 'cache', 'cached'):
            source += ' / 同机器人缓存最新文件（未证明是采集时版本；可用 --urdf 固定）'
    if path is None:
        raise FileNotFoundError('FK 已禁用或没有匹配模型；检查 planning.urdf/cache_dir 或 --urdf')
    if not path.is_file():
        raise FileNotFoundError(f'URDF 不存在: {path}')
    return path, frames, {'robot': robot, 'source': source, 'urdf': str(path)}


def snapshot_model(session, urdf, ee_frames, *, selected_at):
    """Archive the exact file used, independent of another machine's /tmp cache."""
    content = Path(urdf).read_bytes()
    digest = hashlib.sha256(content).hexdigest()
    relative = Path('model') / f'planning_{digest[:16]}.urdf'
    dest = Path(session) / relative
    dest.parent.mkdir(parents=True, exist_ok=True)
    if dest.exists() and dest.read_bytes() != content:
        raise ValueError(f'模型快照内容冲突: {dest}')
    if not dest.exists():
        dest.write_bytes(content)
    return dict(session_relative_path=str(relative), sha256=digest,
                ee_frames=dict(ee_frames), selected_at=selected_at)
