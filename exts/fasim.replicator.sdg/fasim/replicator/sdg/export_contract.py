"""Opt-in export semantics. Raw poses remain in USD world; quaternions are wxyz.

No simulator or LeRobot imports: shared by capture, CLI and export worker.
"""
from copy import deepcopy
import numpy as np


def _keys(value, allowed, label):
    if not isinstance(value, dict) or set(value) - set(allowed):
        raise ValueError(f"Invalid {label} keys: {value!r}")


def _vector(value, size):
    a = np.asarray(value, dtype=float)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(f"Expected {size} finite numbers: {value!r}")
    return a


def validate(config, *, resolved=True):
    """Return a JSON-safe copy; empty mapping deliberately selects legacy behavior."""
    c = deepcopy(config or {})
    if not c:
        return c
    _keys(c, ('schema_version', 'grippers', 'pose_frame'), 'export')
    if c.get('schema_version') != 1:
        raise ValueError('export.schema_version must be 1')
    if 'grippers' in c:
        _keys(c['grippers'], ('left', 'right'), 'grippers')
        if set(c['grippers']) != {'left', 'right'}:
            raise ValueError('Explicit grippers must define both left and right')
        for g in c['grippers'].values():
            _keys(g, ('joint', 'position_at_zero', 'position_at_one', 'idle_position',
                      'idle_tolerance', 'initial_state'), 'gripper')
            if not isinstance(g.get('joint'), str) or not g['joint']:
                raise ValueError('gripper.joint is required')
            ends = _vector([g.get('position_at_zero'), g.get('position_at_one')], 2)
            if abs(ends[1] - ends[0]) < 1e-9:
                raise ValueError('Gripper endpoints must differ')
            if 'idle_position' in g:
                idle, tol = _vector([g['idle_position'], g.get('idle_tolerance', 1e-6)], 2)
                if tol <= 0 or np.min(np.abs(ends - idle)) <= tol:
                    raise ValueError('Idle must be distinct from both gripper endpoints')
                if g.get('initial_state', 1) not in (0, 1):
                    raise ValueError('initial_state must be 0 or 1')
            elif 'idle_tolerance' in g or 'initial_state' in g:
                raise ValueError('Idle options require idle_position')
    if 'pose_frame' in c:
        f = c['pose_frame']
        _keys(f, ('source', 'target', 'reference_prim', 'target_in_source'), 'pose_frame')
        if f.get('source') != 'usd_world' or not isinstance(f.get('target'), str) or not f['target']:
            raise ValueError('pose_frame requires source: usd_world and a target frame name')
        if 'reference_prim' in f and not str(f['reference_prim']).startswith('/'):
            raise ValueError('reference_prim must be an absolute USD path')
        if 'target_in_source' in f:
            t = f['target_in_source']
            _keys(t, ('position', 'quaternion_wxyz'), 'target_in_source')
            t['position'] = _vector(t.get('position'), 3).tolist()
            q = _vector(t.get('quaternion_wxyz'), 4)
            if abs(np.linalg.norm(q) - 1) > 1e-3:
                raise ValueError('target_in_source quaternion must be unit length')
            t['quaternion_wxyz'] = (q / np.linalg.norm(q)).tolist()
        elif resolved or 'reference_prim' not in f:
            raise ValueError('pose_frame requires a resolved target_in_source transform')
    return c


def resolve(config, read_pose):
    c = validate(config, resolved=False)
    f = c.get('pose_frame', {})
    if 'reference_prim' in f:
        p, q = read_pose(f['reference_prim'])
        f['target_in_source'] = dict(position=list(p), quaternion_wxyz=list(q))
    return validate(c)


def select_contracts(metas, override=None):
    """Never silently mix legacy and explicit semantics, or override recorded facts."""
    chosen = []
    override = validate(override) if override is not None else None
    for m in metas:
        saved = validate(m.get('export_config', {}))
        if saved and override is not None and not equivalent(saved, override):
            raise ValueError('Export override disagrees with captured export_config')
        chosen.append(override if override is not None else saved)
    if chosen and any(not equivalent(chosen[0], c) for c in chosen[1:]):
        raise ValueError('Incompatible export contracts across episodes')
    return chosen


def equivalent(a, b):
    a, b = deepcopy(a), deepcopy(b)
    for c in (a, b):
        c.get('pose_frame', {}).pop('reference_prim', None)
    # Pose snapshots contain floating point USD conversion noise.
    fa, fb = a.get('pose_frame', {}), b.get('pose_frame', {})
    ta, tb = fa.pop('target_in_source', None), fb.pop('target_in_source', None)
    if a != b or (ta is None) != (tb is None):
        return False
    if ta is None:
        return True
    qa, qb = np.array(ta['quaternion_wxyz']), np.array(tb['quaternion_wxyz'])
    return bool(np.allclose(ta['position'], tb['position'], atol=1e-6, rtol=0)
                and min(np.linalg.norm(qa-qb), np.linalg.norm(qa+qb)) < 1e-6)


def transform_pose(position, quaternion, config):
    """T_target_object = inverse(T_source_target) * T_source_object (wxyz)."""
    p, q = np.asarray(position), np.asarray(quaternion)
    f = (config or {}).get('pose_frame')
    if not f:
        return p, q
    t = f['target_in_source']
    origin = np.asarray(t['position'])
    r = np.asarray(t['quaternion_wxyz']) * [1, -1, -1, -1]
    v = p - origin
    uv = np.cross(r[1:], v)
    p_out = v + 2 * (r[0] * uv + np.cross(r[1:], uv))
    q_out = np.concatenate((
        (r[0] * q[..., :1] - np.sum(r[1:] * q[..., 1:], axis=-1, keepdims=True)),
        r[0] * q[..., 1:] + q[..., :1] * r[1:] + np.cross(r[1:], q[..., 1:])
    ), axis=-1)
    if not np.isfinite(p_out).all() or not np.isfinite(q_out).all():
        raise ValueError('Non-finite pose in configured export')
    return p_out, q_out


def gripper_switches(names, commands, n, config):
    q = np.asarray(commands)
    if q.ndim != 2 or len(q) < n:
        raise ValueError('Missing/misaligned gripper command samples')
    out = np.empty((n, 2), dtype=float)
    for col, side in enumerate(('left', 'right')):
        g = config[side]
        if names.count(g['joint']) != 1:
            raise ValueError(f"Missing/ambiguous gripper joint: {g['joint']}")
        seq = q[:n, names.index(g['joint'])]
        if not np.isfinite(seq).all():
            raise ValueError('Non-finite gripper commands')
        prev = g.get('initial_state', 1)
        for i, v in enumerate(seq):
            if 'idle_position' not in g or abs(v-g['idle_position']) > g.get('idle_tolerance', 1e-6):
                prev = float(abs(v-g['position_at_one']) < abs(v-g['position_at_zero']))
            out[i, col] = prev
    return out.tolist()
