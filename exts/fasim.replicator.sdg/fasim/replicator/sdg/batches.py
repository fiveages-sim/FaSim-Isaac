"""Batch organization; legacy sessions remain accessible through relative links."""
import json
import os
from pathlib import Path
import re


def active(robot=None, task=None):
    value = os.environ.get('FASIM_SDG_BATCH', '')
    if not value:
        return None
    root = Path(value).expanduser()
    manifest = json.loads((root / 'batch.json').read_text())
    if robot and manifest['robot'] != robot or task and manifest['task'] != task:
        raise ValueError('当前批次与机器人/任务不匹配，请重新选择批次')
    return root


def create(root, robot, task, name, settings, config_root):
    if not re.fullmatch(r'[\w.-]+', name) or name in ('.', '..'):
        raise ValueError('批次名仅支持中文、字母、数字、下划线、短横线和点')
    dest = Path(root) / robot / task / name
    dest.mkdir(parents=True, exist_ok=False)
    for part in ('raw', 'npz', 'lerobot', 'config'):
        (dest / part).mkdir()
    import shutil
    shutil.copy2(config_root / robot / 'robot.yaml', dest / 'config/robot.yaml')
    shutil.copy2(config_root / robot / 'tasks' / (task + '.yaml'), dest / 'config/task.yaml')
    if (config_root / '_default.yaml').exists():
        shutil.copy2(config_root / '_default.yaml', dest / 'config/_default.yaml')
    (dest / 'batch.json').write_text(json.dumps(dict(version=1, robot=robot, task=task, settings=settings), ensure_ascii=False, indent=2))
    return dest


def organize(root=None):
    """Move only processed top-level NPZs; never touch frames or overwrite results."""
    root = root or active()
    if not root:
        return
    for session in (root / 'raw').iterdir():
        if not session.is_dir():
            continue
        for source in session.glob('*.npz'):
            if source.is_symlink():
                continue
            target = root / 'npz' / session.name / source.name
            target.parent.mkdir(parents=True, exist_ok=True)
            if target.exists():
                raise FileExistsError(f'拒绝覆盖已有产物: {target}')
            source.rename(target)
            source.symlink_to(os.path.relpath(target, source.parent))


def export_root(name):
    root = active()
    base = root / 'lerobot' if root else Path.home() / 'lerobot_datasets'
    candidate = base / name
    i = 2
    while candidate.exists():
        candidate = base / f'{name}_{i}'
        i += 1
    return candidate


def delete_sessions(root, names):
    """Explicit deletion of completed runs; record a high-water mark first."""
    import shutil
    root = Path(root).resolve()
    if not (root / 'batch.json').is_file():
        raise ValueError('不是有效批次')
    paths=[]
    for name in names:
        if not re.fullmatch(r'run_\d+', name):
            raise ValueError('无效会话名')
        p=root/'raw'/name
        if p.is_symlink() or not p.is_dir():
            raise ValueError('只允许删除当前批次的真实会话目录')
        if json.loads((p/'session.json').read_text()).get('status') == 'capturing':
            raise ValueError('会话仍在采集，请先结束采集')
        paths.append(p)
    numbers=[int(p.name[4:]) for p in (root/'raw').glob('run_*') if p.name[4:].isdigit()]
    high=root/'.run_high_water'
    value=max(numbers+[int(high.read_text()) if high.exists() else 0])
    high.write_text(str(value))
    with (root/'deletions.jsonl').open('a') as log:
        import datetime
        log.write(json.dumps({'time':datetime.datetime.now().isoformat(),'runs':names})+'\n')
    for p in paths:
        shutil.rmtree(p)
        processed=root/'npz'/p.name
        if processed.is_symlink():
            processed.unlink()
        elif processed.exists():
            shutil.rmtree(processed)
