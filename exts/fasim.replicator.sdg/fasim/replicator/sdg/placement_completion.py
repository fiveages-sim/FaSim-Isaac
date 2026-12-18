"""Configuration-driven ordered placement evidence; no robot/task name branches.

Never controls motion or stops capture. Intermediate stages latch in order, but the
final placement must hold in the last consecutive recorded frames at finalize().
"""
from __future__ import annotations

import copy
import math
import numpy as np

from .randomization_v2 import _keys, _number, _integer, _vec, _q, multiply, rotate


_AXES = {sign + name: direction * axis
         for name, axis in zip("xyz", np.eye(3))
         for sign, direction in (("+", 1), ("-", -1))}


def _pose(payload, prefix):
    return _vec(payload[prefix+'_pos'], 3, prefix), _q(payload[prefix+'_quat'])


def _inverse(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


class PlacementSequenceChecker:
    evaluate_on_stop = True
    stop_on_complete = False

    def __init__(self, cfg):
        self.cfg = copy.deepcopy(cfg)
        _keys(cfg, {'type', 'object', 'tools', 'stages', 'final', 'evaluate_on_stop', 'stop_on_complete'}, 'done_when')
        if cfg.get('type') != 'placement_sequence':
            raise ValueError('Expected placement_sequence')
        if cfg.get('stop_on_complete', False):
            raise ValueError('placement_sequence evaluates only after full orchestration')
        self.object_label = cfg['object']
        if not isinstance(self.object_label, str) or not self.object_label:
            raise ValueError('object label required')
        self.tools = cfg.get('tools', {})
        if not isinstance(self.tools, dict):
            raise ValueError('tools must be a mapping')
        for name, tool in self.tools.items():
            _keys(tool, {'pose_prefix', 'joint', 'tip_offset'}, f'tool {name}')
            for key in ('pose_prefix', 'joint'):
                if not isinstance(tool.get(key), str) or not tool[key]:
                    raise ValueError(f'tool {name}: {key} required')
            _vec(tool.get('tip_offset', [0, 0, 0]), 3, 'tip_offset')
        stages = cfg.get('stages', [])
        if not isinstance(stages, list):
            raise ValueError('stages must be a list')
        self.rules = stages + [cfg['final']]
        ids = set()
        for rule in self.rules:
            _keys(rule, {'id', 'reference', 'z_range', 'target_xy_m', 'xy_tol_m',
                         'up_axis', 'max_tilt_deg', 'yaw_tol_deg',
                         'yaw_symmetry_deg', 'max_speed_m_s', 'max_angular_speed_deg_s',
                         'tools', 'consecutive_frames'}, 'placement rule')
            for key in ('id', 'reference'):
                if not isinstance(rule.get(key), str) or not rule[key]:
                    raise ValueError(f'{key} required')
            if rule['id'] in ids:
                raise ValueError('Duplicate stage id')
            ids.add(rule['id'])
            if 'target_xy_m' in rule:
                _vec(rule['target_xy_m'], 2, 'target_xy_m')
                if 'xy_tol_m' not in rule:
                    raise ValueError('target_xy_m requires xy_tol_m')
            axis = rule.get('up_axis', '+z')
            if not isinstance(axis, str) or axis not in _AXES:
                raise ValueError('up_axis must be one of +x, -x, +y, -y, +z, -z')
            if 'up_axis' in rule and 'max_tilt_deg' not in rule:
                raise ValueError('up_axis requires max_tilt_deg')
            if axis in ('+x', '-x') and 'yaw_tol_deg' in rule:
                raise ValueError('Cannot measure yaw of local X when X is vertical')
            z = _vec(rule['z_range'], 2, 'z_range')
            if z[0] > z[1]:
                raise ValueError('z_range minimum exceeds maximum')
            _integer(rule['consecutive_frames'], 'consecutive_frames', 1, 10000)
            for key in ('xy_tol_m', 'max_tilt_deg', 'yaw_tol_deg', 'max_speed_m_s', 'max_angular_speed_deg_s'):
                if key in rule and _number(rule[key], key) < 0:
                    raise ValueError(f'{key} must be nonnegative')
            if 'yaw_tol_deg' in rule:
                symmetry = _number(rule.get('yaw_symmetry_deg', 360), 'yaw_symmetry_deg')
                if not 0 < symmetry <= 360 or not math.isclose(360/symmetry, round(360/symmetry)):
                    raise ValueError('yaw_symmetry_deg must divide 360')
            for name, checks in rule.get('tools', {}).items():
                if name not in self.tools:
                    raise ValueError(f'Unknown tool {name}')
                _keys(checks, {'gripper_min', 'gripper_max', 'distance_min', 'distance_max'}, 'tool checks')
                if not checks:
                    raise ValueError('Empty tool checks')
                for key, val in checks.items():
                    if _number(val, key) < 0 and key.startswith('distance'):
                        raise ValueError('Distance must be nonnegative')
        self.required_objects = {self.object_label} | {r['reference'] for r in self.rules}
        self.phase = 0
        self.streak = 0
        self.evidence = []
        self.previous = None
        self.last_metrics = {}
        self.last_error = None
        self.last_frame = None
        self.done = False
        self.samples = 0

    def validate_sources(self, objects, ee_sides, joints):
        missing = self.required_objects - set(objects)
        if missing:
            raise ValueError(f'Completion requires captured objects/static references: {sorted(missing)}')
        for name, tool in self.tools.items():
            if tool['pose_prefix'] not in ee_sides or tool['joint'] not in joints:
                raise ValueError(f'Completion tool {name} requires EE and joint capture')

    def _evaluate(self, rule, payload, pos, quat, speed, angular_speed):
        rp, rq = _pose(payload, 'obj/'+rule['reference'])
        relative = rotate(_inverse(rq), pos-rp)
        orientation = multiply(_inverse(rq), quat)
        up = rotate(orientation, _AXES[rule.get('up_axis', '+z')])
        forward = rotate(orientation, [1, 0, 0])
        tilt = math.degrees(math.acos(float(np.clip(up[2], -1, 1))))
        yaw = math.degrees(math.atan2(forward[1], forward[0]))
        period = float(rule.get('yaw_symmetry_deg', 360))
        yaw_error = abs((yaw+period/2) % period-period/2)
        error_xy = relative[:2] - rule.get('target_xy_m', [0., 0.])
        metrics = {'xy_m': float(np.linalg.norm(error_xy)), 'z_m': float(relative[2]),
                   'tilt_deg': tilt, 'yaw_error_deg': yaw_error,
                   'speed_m_s': speed, 'angular_speed_deg_s': angular_speed, 'tools': {}}
        passed = rule['z_range'][0] <= relative[2] <= rule['z_range'][1]
        for config, measured in [('xy_tol_m','xy_m'), ('max_tilt_deg','tilt_deg'),
                                 ('yaw_tol_deg','yaw_error_deg'), ('max_speed_m_s','speed_m_s'),
                                 ('max_angular_speed_deg_s','angular_speed_deg_s')]:
            if config in rule:
                passed = passed and metrics[measured] is not None and metrics[measured] <= rule[config]
        names = list(np.asarray(payload.get('joint_names', [])).reshape(-1))
        positions = np.asarray(payload.get('joint_pos', [])).reshape(-1)
        for name, checks in rule.get('tools', {}).items():
            tool = self.tools[name]
            p, q = _pose(payload, tool['pose_prefix'])
            tip = p+rotate(q, tool.get('tip_offset', [0,0,0]))
            distance = float(np.linalg.norm(tip-pos))
            joint = float(positions[names.index(tool['joint'])])
            if not np.isfinite(joint):
                raise ValueError('Non-finite gripper position')
            metrics['tools'][name] = {'gripper': joint, 'distance_m': distance}
            for key, limit in checks.items():
                value = distance if key.startswith('distance') else joint
                passed = passed and (value >= limit if key.endswith('_min') else value <= limit)
        return bool(passed), metrics

    def update(self, payload):
        self.samples += 1
        try:
            pos, quat = _pose(payload, 'obj/'+self.object_label)
            now = _number(float(np.asarray(payload['sim_time']).reshape(())), 'sim_time')
            frame = int(payload['frame'])
            speed = angular = None
            if self.previous is not None:
                before, p, q, last_frame = self.previous
                dt = now-before
                if dt <= 0 or frame != last_frame+1:
                    raise ValueError('Non-monotonic time or discontinuous captured frames')
                speed = float(np.linalg.norm(pos-p)/dt)
                angular = math.degrees(2*math.acos(min(1., abs(float(np.dot(quat,q))))))/dt
            self.previous = (now, pos, quat, frame)
            self.last_frame = frame
            rule = self.rules[self.phase]
            ok, metrics = self._evaluate(rule, payload, pos, quat, speed, angular)
            self.last_metrics = metrics
            self.last_error = None
            self.streak = self.streak+1 if ok else 0
            if self.phase < len(self.rules)-1 and self.streak >= rule['consecutive_frames']:
                self.evidence.append({'id': rule['id'], 'frame': frame, 'sim_time': now, 'metrics': metrics})
                self.phase += 1
                self.streak = 0
        except (ValueError, KeyError, TypeError, IndexError) as exc:
            self.streak = 0
            self.previous = None
            self.last_error = str(exc)
            self.last_metrics = {}
        # Always wait for stop; no intermediate or transient final success latches.
        return None

    def finalize(self):
        final = self.rules[-1]
        self.done = self.phase == len(self.rules)-1 and self.streak >= final['consecutive_frames']
        if not self.done:
            return None
        return {'reason': 'task_completed', 'type': 'placement_sequence',
                'object': self.object_label, 'target': final['reference'],
                'frame': self.last_frame, 'consecutive_frames': self.streak,
                'metrics': self.last_metrics, 'stages': copy.deepcopy(self.evidence)}

    def status(self):
        return {'enabled': True, 'type': 'placement_sequence', 'evaluate_on_stop': True,
                'object': self.object_label, 'done': self.done, 'samples': self.samples,
                'active_stage': self.rules[self.phase]['id'], 'streak': self.streak,
                'required_streak': self.rules[self.phase]['consecutive_frames'],
                'stages': copy.deepcopy(self.evidence), 'last_metrics': self.last_metrics,
                'last_error': self.last_error, 'config': self.cfg}
