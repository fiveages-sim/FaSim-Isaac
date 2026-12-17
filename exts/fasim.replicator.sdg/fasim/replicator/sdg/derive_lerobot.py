"""Version an existing local LeRobot v3 dataset with sign-only EE action changes.

Run in the training environment. Does not re-encode videos, relabel grippers,
reapply coordinate transforms, or mutate the source dataset.
"""
from pathlib import Path
import hashlib
import json
import shutil
import uuid
import numpy as np


def derive(source, destination, config):
    import pyarrow as pa
    import pyarrow.parquet as pq
    from lerobot.datasets.compute_stats import get_feature_stats
    from fasim.replicator.sdg.export_contract import validate, continuous_action_quaternions
    cfg = validate(config)
    if set(cfg) != {'schema_version', 'quaternions'}:
        raise ValueError('Derivation accepts only quaternion policy, never frame/gripper overrides')
    source, destination = Path(source).resolve(), Path(destination).resolve()
    if (source/'QA_REJECTED.json').exists():
        raise ValueError('Source dataset is marked QA_REJECTED; inspect it before deriving')
    if destination.exists() or source == destination or source in destination.parents or destination in source.parents:
        raise ValueError('Destination must be new and outside the source tree')
    info = json.loads((source/'meta/info.json').read_text())
    if info.get('codebase_version') != 'v3.0':
        raise ValueError('Only local LeRobot v3.0 layout is supported')
    names = info['features']['action'].get('names')
    files = sorted((source/'data').rglob('*.parquet'))
    tables = [pq.read_table(f) for f in files]
    table = pa.concat_tables(tables).sort_by([('index', 'ascending')])
    index = table['index'].to_numpy()
    if not np.array_equal(index, np.arange(info['total_frames'])):
        raise ValueError('Source must have unique contiguous global frame indices')
    episodes = table['episode_index'].to_numpy()
    if set(episodes) != set(range(info['total_episodes'])):
        raise ValueError('Source episode indices do not match metadata')
    original = np.asarray(table['action'].to_pylist(), dtype=np.float32)
    updated = original.copy()
    episode_stats = {}
    for ep in range(info['total_episodes']):
        ids = np.flatnonzero(episodes == ep)
        if not np.all(np.diff(ids) == 1):
            raise ValueError('Episode rows must be contiguous')
        updated[ids] = continuous_action_quaternions(original[ids], names, cfg['quaternions'])
        episode_stats[ep] = get_feature_stats(updated[ids].astype(np.float64), axis=0, keepdims=False)
    stats = json.loads((source/'meta/stats.json').read_text())
    stats['action'] = {k:v.tolist() for k,v in get_feature_stats(updated.astype(np.float64), axis=0, keepdims=False).items()}
    provenance = {'schema_version': 1, 'operation': 'continuous_absolute_action_quaternions',
                  'config': cfg, 'source': str(source),
                  'source_info_sha256': hashlib.sha256((source/'meta/info.json').read_bytes()).hexdigest(),
                  'source_stats_sha256': hashlib.sha256((source/'meta/stats.json').read_bytes()).hexdigest(),
                  'changed_action_rows': int(np.any(updated != original, axis=1).sum()),
                  'video_handling': 'byte-preserving copy', 'requires_new_training_statistics': True}
    info.setdefault('sdg_derivations', []).append(provenance)
    temporary = destination.with_name(destination.name+'.partial-'+uuid.uuid4().hex[:8])
    temporary.mkdir(parents=True)
    # A failed operation leaves a clearly named partial directory, never a valid final dataset.
    for directory in ('data','meta','videos'):
        if (source/directory).exists():
            shutil.copytree(source/directory, temporary/directory)
    for file, data in zip(files, tables):
        column = data.schema.field('action')
        values = pa.array(updated[data['index'].to_numpy()].tolist(), type=column.type)
        data = data.set_column(data.schema.get_field_index('action'), column, values)
        pq.write_table(data, temporary/file.relative_to(source))
    seen = set()
    for file in sorted((temporary/'meta/episodes').rglob('*.parquet')):
        data = pq.read_table(file)
        eps = data['episode_index'].to_pylist()
        if seen.intersection(eps) or len(set(eps)) != len(eps):
            raise ValueError('Duplicate episode metadata')
        seen.update(eps)
        for key in episode_stats[eps[0]]:
            name = 'stats/action/'+key
            if name not in data.column_names:
                raise ValueError('Missing per-episode action statistics: '+name)
            column = data.schema.field(name)
            values = pa.array([episode_stats[e][key].tolist() for e in eps], type=column.type)
            data = data.set_column(data.schema.get_field_index(name), column, values)
        pq.write_table(data, file)
    if seen != set(range(info['total_episodes'])):
        raise ValueError('Incomplete episode metadata')
    (temporary/'meta/info.json').write_text(json.dumps(info, ensure_ascii=False, indent=2)+'\n')
    (temporary/'meta/stats.json').write_text(json.dumps(stats, indent=2)+'\n')
    (temporary/'SDG_DERIVATION.json').write_text(json.dumps(provenance, indent=2)+'\n')
    temporary.rename(destination)
    return provenance


if __name__ == '__main__':
    import sys
    import yaml
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
    source, destination, config_file = sys.argv[1:]
    result = derive(source, destination, yaml.safe_load(Path(config_file).read_text()))
    print(json.dumps(result, ensure_ascii=False, indent=2))
