"""Opt-in layout randomization: pure sampling plus a transactional backend protocol.

No Isaac imports here. Missing schema_version remains v1 in randomize.py.
Positions are metres; quaternions are wxyz; region yaw is degrees in its frame.
"""
from __future__ import annotations

import copy
import fnmatch
import hashlib
import json
import math
from pathlib import Path

import numpy as np

SNAPSHOT_NAME = 'scene_initial_poses.json'
LAYOUT_NAME = 'layout.json'


def _hash(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def _keys(value, allowed, where):
    if not isinstance(value, dict):
        raise ValueError(f'{where}: expected mapping')
    extra = set(value) - set(allowed)
    if extra:
        raise ValueError(f'{where}: unknown fields {sorted(extra)}')


def _number(value, where):
    if isinstance(value, bool) or not isinstance(value, (int, float, np.number)):
        raise ValueError(f'{where}: expected finite number')
    v = float(value)
    if not math.isfinite(v):
        raise ValueError(f'{where}: expected finite number')
    return v


def _integer(value, where, minimum=0, maximum=2**63-1):
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)):
        raise ValueError(f'{where}: expected integer')
    n = int(value)
    if not minimum <= n <= maximum:
        raise ValueError(f'{where}: expected integer in [{minimum}, {maximum}]')
    return n


def _vec(value, size, where):
    if not isinstance(value, (list, tuple, np.ndarray)) or len(value) != size:
        raise ValueError(f'{where}: expected {size} numbers')
    return np.array([_number(v, where) for v in value])


def _bounds(value, where):
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        v = _number(value, where)
        if v < 0:
            raise ValueError(f'{where}: half-range must be nonnegative')
        return [-v, v]
    a, b = _vec(value, 2, where)
    if a > b:
        raise ValueError(f'{where}: minimum exceeds maximum')
    return [float(a), float(b)]


def _path(p):
    if not isinstance(p, str) or not p.startswith('/') or any(x in p for x in ('*','?','[','..')) or '//' in p:
        raise ValueError(f'Expected absolute literal prim path: {p!r}')
    return p.rstrip('/') or '/'


def _q(q):
    q = _vec(q, 4, 'quaternion wxyz')
    n = np.linalg.norm(q)
    if n < 1e-9:
        raise ValueError('Zero quaternion')
    return q/n


def multiply(a, b):
    w,x,y,z = a; v,i,j,k = b
    return np.array([w*v-x*i-y*j-z*k, w*i+x*v+y*k-z*j,
                     w*j-x*k+y*v+z*i, w*k+x*j-y*i+z*v])


def rotate(q, v):
    q = _q(q); v = np.array(v, dtype=float)
    t = 2*np.cross(q[1:], v)
    return v+q[0]*t+np.cross(q[1:],t)


def pose(rec):
    return _vec(rec['pos'],3,'position'), _q(rec['quat'])


def validate_config(cfg):
    _keys(cfg, {'schema_version','seed','episode_index','regions','objects','execution'}, 'randomize v2')
    if type(cfg.get('schema_version')) is not int or cfg['schema_version'] != 2:
        raise ValueError('This sampler requires schema_version: 2')
    _integer(cfg.get('seed',0),'seed')  # Unlike v1, zero is a reproducible seed.
    if 'episode_index' in cfg:
        _integer(cfg['episode_index'],'episode_index')
    regions = cfg.get('regions',{})
    if not isinstance(regions,dict):
        raise ValueError('regions must be a mapping')
    for name,r in regions.items():
        _keys(r,{'frame','center','size'},f'region {name}')
        if r.get('frame','world') != 'world': _path(r['frame'])
        _vec(r.get('center',[0,0,0]),3,'region center')
        if np.any(_vec(r['size'],2,'region size') <= 0):
            raise ValueError('Region size must be positive')
    objects = cfg.get('objects')
    if not isinstance(objects,list) or not objects:
        raise ValueError('objects must be a nonempty list')
    ids=set()
    for o in objects:
        _keys(o,{'id','prim','select','kind','footprint','sample'},'object')
        ident=o.get('id')
        if not isinstance(ident,str) or not ident or ident in ids:
            raise ValueError('Every object group needs a unique nonempty id')
        ids.add(ident)
        if ('prim' in o) == ('select' in o):
            raise ValueError(f'{ident}: specify exactly one of prim/select')
        if 'prim' in o: _path(o['prim'])
        else:
            sel=o['select'];_keys(sel,{'root','glob','exclude','max_matches'},'select')
            if _path(sel['root']) == '/': raise ValueError('Selector root must be narrower than /')
            if not isinstance(sel.get('glob'),str) or not sel['glob']:raise ValueError('select.glob required')
            if not isinstance(sel.get('exclude',[]),list) or not all(isinstance(v,str) for v in sel.get('exclude',[])):
                raise ValueError('select.exclude must be a list of patterns')
            _integer(sel.get('max_matches',32),'max_matches',1,1024)
        if o.get('kind','auto') not in ('auto','rigid_body','xform'):raise ValueError('Unsupported object kind')
        sample=o.get('sample');_keys(sample,{'region','offset','z','yaw_deg','margin'},f'{ident}.sample')
        if ('region' in sample) == ('offset' in sample):raise ValueError('Specify exactly one of sample.region/offset')
        _bounds(sample.get('yaw_deg',[0,0]),'yaw_deg')
        if 'footprint' in o and np.any(_vec(o['footprint'],2,'footprint')<=0):raise ValueError('footprint must be positive')
        if 'region' in sample:
            if sample['region'] not in regions:raise ValueError('Unknown region')
            if 'footprint' not in o:raise ValueError('Region sampling requires explicit footprint (metres)')
            _number(sample['z'],'sample.z')
            if _number(sample.get('margin',0),'margin')<0:raise ValueError('margin must be nonnegative')
        else:
            if 'z' in sample or 'margin' in sample:raise ValueError('z/margin belong to region sampling')
            _keys(sample['offset'],{'x','y','z'},'offset')
            if not sample['offset']:raise ValueError('offset must name at least one axis')
            for axis,v in sample['offset'].items():_bounds(v,axis)
    ex=cfg.get('execution',{});_keys(ex,{'settle_steps','position_tolerance','orientation_tolerance_deg'},'execution')
    _integer(ex.get('settle_steps',30),'settle_steps',0,1000)
    for k,default in [('position_tolerance',.005),('orientation_tolerance_deg',2.0)]:
        if _number(ex.get(k,default),k)<=0:raise ValueError(f'{k} must be positive')


def resolve(cfg, backend):
    validate_config(cfg)
    resolved=[];seen=set()
    for o in cfg['objects']:
        if 'prim' in o:paths=[o['prim']]
        else:
            sel=o['select'];root=sel['root'].rstrip('/')
            paths=sorted(p for p in backend.paths(root) if p.startswith(root+'/')
                         and fnmatch.fnmatchcase(p[len(root)+1:],sel['glob'])
                         and not any(fnmatch.fnmatchcase(p[len(root)+1:],pat) for pat in sel.get('exclude',[])))
            if not paths or len(paths)>sel.get('max_matches',32):raise ValueError(f'{o["id"]}: selector matched {len(paths)}; narrow the selector')
        for path in paths:
            if path in seen or any(path.startswith(p+'/') or p.startswith(path+'/') for p in seen):
                raise ValueError(f'Overlapping or duplicate target selection: {path}')
            seen.add(path)
            kind=backend.describe(path,o.get('kind','auto'))
            resolved.append({**copy.deepcopy(o),'prim':path,'kind':kind})
    for r in cfg.get('regions',{}).values():
        frame=r.get('frame','world')
        if any(frame==p or frame.startswith(p+'/') for p in seen):
            raise ValueError('Region frames must be independent of randomized targets in v2')
    return sorted(resolved,key=lambda x:x['prim'])


def binding(resolved):
    return [{'id':o['id'],'prim':o['prim'],'kind':o['kind']} for o in resolved]


def _atomic(path, value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_name(path.name+'.tmp')
    tmp.write_text(json.dumps(value,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf8')
    tmp.replace(path)


def snapshot(cfg, backend):
    objects=resolve(cfg,backend)
    frames={}
    for r in cfg.get('regions',{}).values():
        frame=r.get('frame','world')
        if frame!='world':
            backend.describe(frame,'frame')
            frames[frame]=backend.read(frame,'frame');pose(frames[frame])
    values={}
    for o in objects:
        rec=backend.read(o['prim'],o['kind']);pose(rec)
        values[o['prim']]={**rec,'id':o['id'],'kind':o['kind']}
    return {'schema_version':2,'scene_signature':backend.scene_signature(),'bindings':binding(objects),
            'objects':values,'frames':frames}


def validate_snapshot(cfg, snap, backend=None):
    try:
        validate_config(cfg)
        if snap.get('schema_version')!=2:raise ValueError('v2 requires a v2 baseline snapshot')
        for rec in snap['objects'].values():pose(rec)
        for rec in snap['frames'].values():pose(rec)
        if backend is not None:
            if snap['scene_signature']!=backend.scene_signature():raise ValueError('Scene/asset files changed; establish a fresh baseline')
            if snap['bindings']!=binding(resolve(cfg,backend)):raise ValueError('Selected prims or kinds changed; establish a fresh baseline')
        for r in cfg.get('regions',{}).values():
            frame = r.get('frame', 'world')
            if frame != 'world':
                if frame not in snap['frames']:raise ValueError('Region frame missing from baseline')
                if backend is not None:
                    backend.describe(frame, 'frame')
                    p, q = pose(backend.read(frame, 'frame')); bp, bq = pose(snap['frames'][frame])
                    if not np.allclose(p, bp, atol=1e-6, rtol=0) or abs(float(np.dot(q, bq))) < 1-1e-8:
                        raise ValueError('Region frame moved since baseline; establish a fresh baseline')
    except (ValueError,KeyError,TypeError) as exc:return [str(exc)]
    return []


def sample_layout(cfg, snap, objects, episode_index):
    """Pure deterministic sampling; no stage edits, physics queries or shared RNG."""
    seed=_integer(cfg.get('seed',0),'seed');episode_index=_integer(episode_index,'episode_index')
    targets=[]
    for o in objects:
        key=o['prim'];rec=snap['objects'][key];base_p,base_q=pose(rec);s=o['sample']
        digest=hashlib.sha256(f'{seed}:{episode_index}:{o["id"]}:{key}'.encode()).digest()
        rng=np.random.default_rng(int.from_bytes(digest[:16],'big'))
        yaw=math.radians(float(rng.uniform(*_bounds(s.get('yaw_deg',[0,0]),'yaw_deg'))))
        yq=np.array([math.cos(yaw/2),0,0,math.sin(yaw/2)])
        if 'region' in s:
            r=cfg['regions'][s['region']];frame=r.get('frame','world')
            fp,fq=pose(snap['frames'][frame]) if frame!='world' else (np.zeros(3),np.array([1.,0,0,0]))
            if not np.allclose(rotate(fq,[0,0,1]),[0,0,1],atol=1e-5):raise ValueError('v2 regions require an upright plane (yaw rotation supported)')
            half=np.array(o['footprint'])/2;c=abs(math.cos(yaw));sn=abs(math.sin(yaw))
            projected=np.array([c*half[0]+sn*half[1],sn*half[0]+c*half[1]])
            limits=np.array(r['size'])/2-projected-float(s.get('margin',0))
            if np.any(limits < -1e-12):raise ValueError(f'{key}: footprint does not fit region at sampled yaw; no scene changes applied')
            xy=rng.uniform(-np.maximum(limits,0),np.maximum(limits,0))
            local=np.array(r.get('center',[0,0,0]),dtype=float)+[xy[0],xy[1],s['z']]
            p=fp+rotate(fq,local);q=multiply(fq,yq)
        else:
            delta=np.array([rng.uniform(*_bounds(s['offset'].get(ax,0),ax)) for ax in 'xyz'])
            p=base_p+delta;q=multiply(yq,base_q)
        targets.append({'id':o['id'],'prim':key,'kind':o['kind'],'pos':p.tolist(),'quat':_q(q).tolist()})
    return {'schema_version':2,'sampler_version':1,'seed':seed,'episode_index':episode_index,
            'config_hash':_hash(cfg),'baseline_hash':_hash(snap),'scene_signature':snap['scene_signature'],
            'targets':targets,'regions':copy.deepcopy(cfg.get('regions',{}))}


def run(cfg, backend, data_dir, *, preview=False, episode_index=None, settle_fn=None, restore=False):
    """Sample all first; apply while paused; rollback poses AND velocities on failure."""
    data_dir=Path(data_dir);before={};entered=False;written=[];files_before={}
    try:
        objects=resolve(cfg,backend)
        snap=json.loads((data_dir/SNAPSHOT_NAME).read_text())
        problems=validate_snapshot(cfg,snap,backend)
        if problems:raise ValueError('; '.join(problems))
        state_path=data_dir/'randomization_v2_state.json'
        state=json.loads(state_path.read_text()) if state_path.exists() else {'next_episode_index':0}
        index=_integer(episode_index if episode_index is not None else cfg.get('episode_index',state['next_episode_index']), 'episode_index')
        if restore:
            layout = {'schema_version': 2, 'sampler_version': 1, 'operation': 'restore_baseline',
                      'seed': cfg.get('seed', 0), 'episode_index': int(index),
                      'config_hash': _hash(cfg), 'baseline_hash': _hash(snap),
                      'scene_signature': snap['scene_signature'],
                      'targets': [{k: snap['objects'][o['prim']][k] for k in ('id','kind','pos','quat')} |
                                  {'prim': o['prim']} for o in objects]}
        else:
            layout=sample_layout(cfg,snap,objects,index)
        if preview:return {'ok':True,'preview':True,'layout':layout,'applied':[],'seed':layout['seed']}
        backend.begin();entered=True
        before={o['prim']:backend.read(o['prim'],o['kind']) for o in objects}
        for rec in before.values():
            pose(rec)
            if 'velocity' in rec: _vec(rec['velocity'],6,'velocity')
        for t in layout['targets']:
            written.append(t)
            backend.write(t['prim'],t['kind'],{**t,'velocity':[0.]*6})
        steps=cfg.get('execution',{}).get('settle_steps',30)
        backend.settle(steps,settle_fn)
        actual={};applied=[];ex=cfg.get('execution',{})
        for t in layout['targets']:
            rec=backend.read(t['prim'],t['kind']);p,q=pose(rec)
            err=float(np.linalg.norm(p-np.array(t['pos'])))
            angle=math.degrees(2*math.acos(min(1.,abs(float(np.dot(q,t['quat']))))))
            if err>ex.get('position_tolerance',.005) or angle>ex.get('orientation_tolerance_deg',2.):
                raise ValueError(f'{t["prim"]}: readback differs by {err:.6f} m / {angle:.3f} deg')
            actual[t['prim']]={**rec,'kind':t['kind'],'id':t['id']}
            applied.append({'prim':t['prim'],'target':t['pos'],'verify_err_m':err})
        layout.update(actual=actual,status='committed',settle_steps=steps)
        # Episode files preserve history; latest layout is convenient for preview/replay.
        prefix = 'restore' if restore else 'episode'
        manifest=data_dir/'layouts'/f'{prefix}_{layout["episode_index"]:06d}_{_hash(layout)[:12]}.json'
        outputs = [(manifest, layout), (data_dir/LAYOUT_NAME, layout)]
        if not restore:
            outputs.append((state_path, {'next_episode_index': max(state['next_episode_index'], int(index)+1)}))
        for path,value in outputs:
            files_before[path]=path.read_bytes() if path.exists() else None
            _atomic(path,value)
        return {'ok':True,'seed':layout['seed'],'episode_index':index,'applied':applied,'warnings':[],
                'layout':layout,'manifest':str(manifest)}
    except Exception as exc:
        rollback=[]
        for t in reversed(written):
            try:backend.write(t['prim'],t['kind'],before[t['prim']])
            except Exception as re:rollback.append(f'{t["prim"]}: {re}')
        for path,content in reversed(list(files_before.items())):
            try:
                if content is None: path.unlink(missing_ok=True)
                else:
                    tmp=path.with_name(path.name+'.rollback');tmp.write_bytes(content);tmp.replace(path)
            except Exception as re:rollback.append(f'{path}: {re}')
        return {'ok':False,'applied':[],'warnings':[str(exc)],'error':str(exc),
                'rollback_errors':rollback,'rolled_back':bool(written) and not rollback}
    finally:
        if entered:
            try: backend.end()
            except Exception as exc:
                message = f'Failed to restore timeline state: {exc}'
                return {'ok': False, 'error': message, 'warnings': [message],
                        'layout_committed': bool(files_before), 'applied': []}


def save_snapshot(cfg, data_dir, backend=None):
    if backend is None:
        from .randomization_backend import IsaacLayoutBackend
        backend=IsaacLayoutBackend()
    # Snapshot is explicit, and must not race capture or motion either.
    backend.begin()
    try:
        snap=snapshot(cfg,backend)
    finally:
        backend.end()
    paths = [Path(data_dir)/SNAPSHOT_NAME, Path(data_dir)/'randomization_v2_state.json',
             Path(data_dir)/LAYOUT_NAME]
    before = {p: p.read_bytes() if p.exists() else None for p in paths}
    try:
        _atomic(paths[0], snap)
        _atomic(paths[1], {'next_episode_index': 0})
        paths[2].unlink(missing_ok=True)
    except Exception:
        for path, content in before.items():
            if content is None: path.unlink(missing_ok=True)
            else:
                tmp = path.with_name(path.name+'.rollback')
                tmp.write_bytes(content); tmp.replace(path)
        raise
    return snap


def execute(cfg, data_dir, *, preview=False, episode_index=None, settle_fn=None, restore=False):
    from .randomization_backend import IsaacLayoutBackend
    return run(cfg,IsaacLayoutBackend(),data_dir,preview=preview,episode_index=episode_index,settle_fn=settle_fn,restore=restore)
