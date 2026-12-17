"""Verified removal of exported source sessions, independent of robot identity."""
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

SOURCE_MANIFEST = 'meta/sdg_sources.json'


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(8 * 1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def record_export(sessions, dataset, action_space):
    """Record ordered provenance only after the exporter has completed."""
    dataset = Path(dataset).resolve()
    sources = []
    for path in sessions:
        path = Path(path).resolve()
        sources.append(dict(path=str(path), relative_path=os.path.relpath(path, dataset), name=path.name,
                            frames=len(list((path/'frames').glob('frame_*.npz'))),
                            session_sha256=digest(path/'session.json'),
                            episode_sha256=digest(path/'episode.npz') if (path/'episode.npz').is_file() else None))
    target = dataset/SOURCE_MANIFEST
    target.write_text(json.dumps(dict(version=1, action_space=action_space, sources=sources),
                                 ensure_ascii=False, indent=2))


def _batch_paths(root, names):
    root = Path(root).resolve()
    if not (root/'batch.json').is_file() or not names or len(set(names)) != len(names):
        raise ValueError('需要有效批次及不重复的会话名称')
    paths = []
    for part in ('raw', 'npz', 'lerobot'):
        if (root/part).is_symlink():
            raise ValueError(f'批次 {part} 不能是符号链接')
    for name in names:
        if not re.fullmatch(r'run_\d+', name):
            raise ValueError('无效会话名')
        p = root/'raw'/name
        if p.is_symlink() or not p.is_dir():
            raise ValueError(f'原始会话不存在或为符号链接: {p}')
        if (root/'npz'/name).is_symlink():
            raise ValueError('拒绝清理符号链接 NPZ 目录')
        paths.append(p)
    return root, paths


def assert_idle(root):
    from . import runtime, auto_collect
    if runtime.socket_path().exists():
        state = auto_collect._request({'cmd': 'status'})
        if not state.get('ok') or state.get('armed') or state.get('capturing') or state.get('status') == 'capturing':
            raise ValueError('正在采集或状态不明，不能清理原始数据')
    for p in (Path(root)/'raw').glob('*/session.json'):
        if json.loads(p.read_text()).get('status') == 'capturing':
            raise ValueError(f'会话仍标记为 capturing: {p.parent.name}')


def inventory(base, paths, *, allow_npz_links=False):
    """Hash files, rejecting paths/links outside the intended source tree."""
    base = Path(base).resolve()
    result = {}
    for top in paths:
        top = Path(top)
        if not top.exists():
            continue
        for p in sorted(top.rglob('*')):
            rel = str(p.relative_to(base))
            if p.is_symlink():
                # organize() uses raw/run/episode.npz -> ../../npz/run/episode.npz.
                name = top.name
                target = base/'npz'/name/p.name
                if (not allow_npz_links or top.parent != base/'raw' or p.parent != top
                        or p.suffix != '.npz' or target.is_symlink()
                        or not target.resolve().is_relative_to(base/'npz'/name)
                        or p.resolve() != target.resolve() or not target.is_file()):
                    raise ValueError(f'不支持的符号链接: {p}')
                result[rel] = dict(link=os.readlink(p))
            elif p.is_file():
                result[rel] = dict(size=p.stat().st_size, sha256=digest(p))
    return result


def _dataset(root, dataset):
    path = Path(dataset).resolve()
    if not path.is_relative_to(root/'lerobot') or path == root/'lerobot':
        raise ValueError('清理只接受当前批次 lerobot 下的独立数据集')
    # Reject symlink ancestors too, even if their target happens to be in-batch.
    raw = Path(dataset).absolute()
    if any(p.is_symlink() for p in [raw, *raw.parents] if p != root):
        raise ValueError('数据集路径不能包含符号链接')
    if not (path/'meta/info.json').is_file() or not (path/SOURCE_MANIFEST).is_file():
        raise ValueError('数据集缺少完整导出或来源清单，请重新导出后验证')
    return path


def prepare(root, names, dataset, *, lerobot_python=None):
    """Read-only validation of data; writes an audit receipt, never deletes sources."""
    root, paths = _batch_paths(root, names)
    assert_idle(root)
    dataset = _dataset(root, dataset)
    manifest = json.loads((dataset/SOURCE_MANIFEST).read_text())
    source_names = [s['name'] for s in manifest['sources']]
    if not set(names) <= set(source_names) or len(set(source_names)) != len(source_names):
        raise ValueError('所选会话没有被此数据集逐一覆盖')
    for source in manifest['sources']:
        source_path = ((dataset/source['relative_path']).resolve() if source.get('relative_path')
                       else Path(source['path']).resolve())
        if source_path != root/'raw'/source['name']:
            raise ValueError('导出来源不属于当前批次')
        source['path'] = str(source_path)
    dataset_files = inventory(root, [dataset])
    checks = root/'archive_checks'
    checks.mkdir(exist_ok=True)
    selected = inventory(root, paths + [root/'npz'/n for n in names], allow_npz_links=True)
    # A verified dataset may serve several successive subset cleanups.
    for old in sorted(checks.glob('*.json'), reverse=True):
        previous = json.loads(old.read_text())
        if (previous.get('dataset_files') == dataset_files
                and previous.get('dataset') == str(dataset.relative_to(root))
                and all(previous.get('source_files', {}).get(k) == v for k, v in selected.items())
                and set(names) <= set(previous.get('verified_sources', []))):
            return dict(previous, root=str(root), selected=names, selected_files=selected,
                        bytes=sum(v.get('size', 0) for v in selected.values()))
    # Validate all episodes before authorizing any deletion, not merely the chosen subset.
    _, all_paths = _batch_paths(root, source_names)
    for source, path in zip(manifest['sources'], all_paths):
        if digest(path/'session.json') != source['session_sha256']:
            raise ValueError(f'导出后来源元数据已改变: {path.name}')
        if source['episode_sha256'] and digest(path/'episode.npz') != source['episode_sha256']:
            raise ValueError(f'导出后 episode 已改变: {path.name}')
    remaining = [n for n in source_names if n not in names]
    all_files = dict(selected)
    all_files.update(inventory(root, [root/part/n for part in ('raw', 'npz') for n in remaining],
                               allow_npz_links=True))
    from .export_lerobot import find_lerobot_python
    python = lerobot_python or find_lerobot_python()
    if not python:
        raise ValueError('找不到 LeRobot 验证环境')
    with tempfile.TemporaryDirectory(prefix='sdg-archive-') as tmp:
        request = Path(tmp)/'request.json'
        output = Path(tmp)/'result.json'
        request.write_text(json.dumps(dict(dataset=str(dataset), manifest=manifest, output=str(output))))
        env = dict(os.environ)
        env.pop('PYTHONPATH', None)
        env['HF_DATASETS_CACHE'] = str(Path(tmp)/'hf-cache')
        env['HF_HUB_OFFLINE'] = '1'
        subprocess.run([str(python), str(Path(__file__).with_name('_archive_verify_worker.py')), str(request)],
                       check=True, env=env)
        verification = json.loads(output.read_text())
    if not verification.get('ok'):
        raise ValueError('数据集验证未通过')
    if inventory(root, [dataset]) != dataset_files:
        raise ValueError('验证期间数据集发生变化')
    result = dict(version=1, root=str(root), dataset=str(dataset.relative_to(root)),
                  verified_sources=source_names, selected=names, selected_files=selected,
                  dataset_files=dataset_files, source_files=all_files, verification=verification,
                  bytes=sum(v.get('size', 0) for v in selected.values()))
    receipt = checks/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
    result['receipt'] = str(receipt.relative_to(root))
    receipt.write_text(json.dumps(result, ensure_ascii=False, indent=2))
    return result


def apply(plan):
    """Apply an explicitly approved plan, rechecking files and live capture state."""
    root, paths = _batch_paths(plan['root'], plan['selected'])
    assert_idle(root)
    receipt_path = root/plan['receipt']
    if not receipt_path.resolve().is_relative_to(root/'archive_checks'):
        raise ValueError('无效验证报告路径')
    receipt = json.loads(receipt_path.read_text())
    if not receipt.get('verification', {}).get('ok'):
        raise ValueError('缺少通过的完整验证')
    if not set(plan['selected']) <= set(receipt['verified_sources']):
        raise ValueError('所选会话未验证')
    dataset = _dataset(root, root/receipt['dataset'])
    if inventory(root, [dataset]) != receipt['dataset_files']:
        raise ValueError('验证后 LeRobot 数据已改变，拒绝清理')
    current = inventory(root, paths + [root/'npz'/n for n in plan['selected']], allow_npz_links=True)
    expected = {k: v for k, v in receipt['source_files'].items()
                if any(k.startswith(f'{part}/{n}/') for part in ('raw', 'npz') for n in plan['selected'])}
    if current != expected:
        raise ValueError('验证后原始数据已改变，拒绝清理')
    audit = root/'archive_records'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    audit.mkdir(parents=True)
    for p in paths:
        dest = audit/p.name
        dest.mkdir()
        for filename in ('session.json', 'motion.log'):
            if (p/filename).is_file():
                shutil.copy2(p/filename, dest/filename)
        if (p/'model').is_dir():
            shutil.copytree(p/'model', dest/'model')
    result = dict(dataset=receipt['dataset'], runs=plan['selected'], receipt=plan['receipt'],
                  bytes=sum(v.get('size', 0) for v in current.values()), status='deleting')
    report = audit/'cleanup.json'
    report.write_text(json.dumps(result, ensure_ascii=False, indent=2))
    from .batches import delete_sessions
    delete_sessions(root, plan['selected'])
    result['status'] = 'complete'
    report.write_text(json.dumps(result, ensure_ascii=False, indent=2))
    return result
