"""Robot/task replay contract and offline preflight (no Isaac or ROS imports)."""
from copy import deepcopy
from fnmatch import fnmatchcase
import numpy as np


def merge(base, override):
    result = deepcopy(base)
    for key, value in override.items():
        result[key] = merge(result[key], value) if isinstance(value, dict) and isinstance(result.get(key), dict) else deepcopy(value)
    return result


def configured_contract(robot, task):
    """Copy effective replay configuration for this run, without changing capture metadata."""
    return dict(version=1, robot_key=robot.robot_key, task_key=task.task_key,
                articulation_prim=robot.articulation_prim,
                tracked_prims=dict(task.tracked_prims),
                profile=merge(getattr(robot, 'replay', {}), getattr(task, 'replay', {})))


def resolve_contract(episode, robot, task):
    meta = episode.meta or {}
    for key, expected in [('robot_key', robot.robot_key), ('task_key', task.task_key)]:
        if meta.get(key) and meta[key] != expected:
            raise ValueError(f'episode {key}={meta[key]} 与所选 {expected} 不一致')
    contract = configured_contract(robot, task)
    source = 'current_robot_task_config'
    profile = contract['profile']
    if not isinstance(profile, dict) or profile.get('version') != 1:
        raise ValueError('请在 robot.yaml / task.yaml 配置 replay.version: 1；不猜测控制权或话题')
    profile.setdefault('namespace', '')
    profile.setdefault('homing_seconds', 2.0)
    profile.setdefault('prepare_timeout_sec', 15.0)
    profile.setdefault('stall_timeout_sec', 15.0)
    profile.setdefault('reset_objects', bool(contract['tracked_prims']))
    profile.setdefault('controllers', {})
    profile.setdefault('joints', {})
    profile.setdefault('ee', {})
    profile.setdefault('grippers', {})
    for key in ('homing_seconds', 'prepare_timeout_sec', 'stall_timeout_sec'):
        value = float(profile[key])
        if not np.isfinite(value) or value < 0 or (key != 'homing_seconds' and value == 0):
            raise ValueError(f'replay.{key} 非法')
        profile[key] = value
    return contract, source


def ros_name(namespace, name):
    if not isinstance(name, str) or not name.strip():
        raise ValueError('ROS 名称不能为空')
    if name.startswith('/'):
        return name
    return '/' + '/'.join(x.strip('/') for x in (namespace, name) if x.strip('/'))


def joint_selection(names, config):
    include = config.get('include')
    exclude = config.get('exclude', [])
    if not isinstance(include, list) or not include or not all(isinstance(x, str) and x for x in include):
        raise ValueError('replay.joints.include 必须明确列出允许驱动的关节或 glob')
    if not isinstance(exclude, list) or not all(isinstance(x, str) for x in exclude):
        raise ValueError('replay.joints.exclude 必须是列表')
    for pattern in include:
        if not any(fnmatchcase(n, pattern) for n in names):
            raise ValueError(f'回放关节规则 {pattern!r} 在数据/场景中无匹配')
    selected = [i for i, n in enumerate(names) if any(fnmatchcase(n, p) for p in include)
                and not any(fnmatchcase(n, p) for p in exclude)]
    if not selected:
        raise ValueError('没有被配置允许驱动的关节')
    return np.array(selected, dtype=np.int64)


def finite_array(value, shape, name):
    a = np.asarray(value, dtype=np.float64)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f'{name}: 形状应为 {shape} 且不能包含 NaN/Inf')
    return a


def quaternion_array(value, n, name):
    a = finite_array(value, (n, 4), name)
    norms = np.linalg.norm(a, axis=1)
    if np.any(np.abs(norms - 1) > .01):
        raise ValueError(f'{name}: 非单位四元数（episode 约定 wxyz）')
    return a / norms[:, None]


def gripper_commands(episode, profile):
    """Fixed actuator calibration, never normalize against this episode's extrema."""
    out = {}
    n = len(episode)
    for label, cfg in profile.get('grippers', {}).items():
        joint = cfg['joint']
        if joint not in episode.joint_names:
            raise ValueError(f'夹爪 {label} 缺少关节 {joint}')
        if episode.joint_pos_cmd is None:
            raise ValueError('夹爪回放需要 joint_pos_cmd；不静默退回实测开合')
        raw = np.asarray(episode.joint_pos_cmd, dtype=np.float64)
        if raw.shape != (n, len(episode.joint_names)):
            raise ValueError('joint_pos_cmd 维度不正确')
        q = finite_array(raw[:, episode.joint_names.index(joint)], (n,), joint)
        zero, one = float(cfg['position_at_zero']), float(cfg['position_at_one'])
        lo, hi = min(zero, one), max(zero, one)
        if not np.isfinite([lo, hi]).all() or hi <= lo:
            raise ValueError(f'夹爪 {label} 的行程配置非法')
        if np.any(q < lo - 1e-5) or np.any(q > hi + 1e-5):
            raise ValueError(f'夹爪 {label} 指令超出配置行程')
        out[label] = np.clip((q - zero) / (one - zero), 0, 1)
        ros_name(profile['namespace'], cfg['topic'])
    return out


def prepare_plan(episode, robot, task, *, drive='joints', start=0, end=None, speed=1.,
                 joint_src=None, reset_objects=None, home_frames=None,
                 restore_cm=None, pause_cm=None, left_topic=None, right_topic=None):
    if drive not in ('joints', 'ee'):
        raise ValueError('drive 必须是 joints 或 ee')
    if not np.isfinite(speed) or speed <= 0:
        raise ValueError('speed 必须是有限正数')
    t = finite_array(episode.t, (len(episode),), 't')
    if len(t) < 1 or np.any(np.diff(t) <= 0):
        raise ValueError('episode 时间轴必须严格递增')
    start, end = int(start), int(end or len(t))
    if not 0 <= start < end <= len(t):
        raise ValueError('无效回放区间')
    contract, origin = resolve_contract(episode, robot, task)
    p = contract['profile']
    overrides = {}
    if reset_objects is not None:
        overrides['reset_objects'] = p['reset_objects'] = bool(reset_objects)
    if home_frames is not None:
        if home_frames < 0:
            raise ValueError('home_frames 不能为负')
        overrides['homing_seconds'] = p['homing_seconds'] = home_frames / 60.
    cm = p['controllers']
    for key in ('joint_pause', 'ee_required'):
        names = cm.get(key, [])
        if not isinstance(names, list) or not all(isinstance(n, str) and n for n in names) or len(set(names)) != len(names):
            raise ValueError(f'replay.controllers.{key} 必须是无重复的控制器名称列表')
    if restore_cm is not None:
        overrides['restore_after_joints'] = cm['restore_after_joints'] = bool(restore_cm)
    if pause_cm is False:
        overrides['joint_pause'] = cm['joint_pause'] = []
    if cm.get('joint_pause') or cm.get('ee_required'):
        ros_name(p['namespace'], cm.get('manager', 'controller_manager'))
    plan = dict(contract=contract, config_source=origin, overrides=overrides, drive=drive,
                start=start, end=end, times=(t[start:end] - t[start]) / speed,
                last_interval=(float(t[end-1]-t[end-2]) if end-start>1 else .05) / speed,
                ee={}, grippers={})
    if drive == 'joints':
        cols = joint_selection(episode.joint_names, p['joints'])
        source = joint_src or p['joints'].get('source', 'cmd')
        if source not in ('cmd', 'actual'):
            raise ValueError('joint source 必须是 cmd / actual')
        q = episode.joint_pos_cmd if source == 'cmd' else episode.joint_pos
        if q is None:
            raise ValueError('数据缺少 joint_pos_cmd；显式选 --joint-src actual 才允许实测回放')
        q = np.asarray(q, dtype=np.float64)
        if q.shape != (len(t), len(episode.joint_names)) or not np.isfinite(q[start:end, cols]).all():
            raise ValueError('待驱动的关节指令缺失或含非法数值')
        plan.update(joint_columns=cols, joint_names=[episode.joint_names[i] for i in cols],
                    q=q[:, cols], command_source=source)
    else:
        ee = p['ee']
        target = ee.get('target_frame')
        if not isinstance(target, str) or not target or not episode.frame_id:
            raise ValueError('EE 回放必须明确 episode.frame_id 和 replay.ee.target_frame')
        if ee.get('transport', 'pose') != 'pose':
            raise ValueError('连续回放仅使用 Pose 接口；PoseStamped 可能触发单段规划，不能隐式替代')
        topics = ee.get('topics', {})
        if not topics or not isinstance(topics, dict):
            raise ValueError('replay.ee.topics 不能为空')
        source = ee.get('source', 'fk_command')
        if source not in ('fk_command', 'measured'):
            raise ValueError('EE source 必须是 fk_command / measured')
        for side, topic in topics.items():
            if side not in ('left', 'right'):
                raise ValueError('当前 episode schema 的 EE 通道为 left / right（可只配置其中一个）')
            override = left_topic if side == 'left' else right_topic
            if override:
                overrides[f'{side}_topic'] = topics[side] = topic = override
            ros_name(p['namespace'], topic)
            suffix = '_cmd' if source == 'fk_command' else ''
            pos = getattr(episode, f'{side}{suffix}_pos', None)
            quat = getattr(episode, f'{side}{suffix}_quat', None)
            if pos is None or quat is None:
                raise ValueError(f'{side}: 缺少 {source} 位姿，请按采集模型重新 pack；不自动回退实测')
            plan['ee'][side] = (finite_array(pos, (len(t), 3), side+suffix+'_pos'),
                                quaternion_array(quat, len(t), side+suffix+'_quat'))
            if not (ee.get('tcp_frames') or {}).get(side):
                raise ValueError(f'replay.ee.tcp_frames 缺少 {side}，无法检查初态/归位')
        age = float(ee.get('max_tf_age_sec', .25))
        if not np.isfinite(age) or age <= 0:
            raise ValueError('max_tf_age_sec 必须是有限正数')
        ee['max_tf_age_sec'] = age
        for key, default in [('feedback_timeout_sec', 3.), ('mode_settle_sec', .5)]:
            value = float(ee.get(key, default))
            if not np.isfinite(value) or value < 0 or (key == 'feedback_timeout_sec' and value == 0):
                raise ValueError(f'replay.ee.{key} 非法')
            ee[key] = value
        for side, topic in ee.get('feedback_topics', {}).items():
            if side not in topics:
                raise ValueError(f'feedback_topics.{side} 没有对应 EE 目标通道')
            ros_name(p['namespace'], topic)
        ros_name(p['namespace'], ee.get('joint_state_topic', 'joint_states'))
        fsm = ee.get('fsm')
        if fsm:
            for key in ('state_topic', 'command_topic'):
                ros_name(p['namespace'], fsm[key])
            int(fsm['required_state'])
            if not isinstance(fsm.get('transitions'), list) or not fsm['transitions'] or fsm['transitions'][-1] != fsm['required_state']:
                raise ValueError('FSM transitions 必须以 required_state 结束')
        if ee.get('mode_commands'):
            ros_name(p['namespace'], ee['mode_topic'])
        plan['grippers'] = gripper_commands(episode, p)
        plan['command_source'] = 'joint_pos_cmd -> FK (not original planner EE messages)' if source == 'fk_command' else 'measured EE (explicit diagnostic choice)'
    if p['reset_objects']:
        for label in contract['tracked_prims']:
            if label not in (episode.objects or {}):
                raise ValueError(f'复位物体 {label} 缺少录制位姿；显式 --no-reset-objects 才跳过')
            pos, quat = episode.objects[label]
            finite_array(pos, (len(t), 3), label+'_pos')
            quaternion_array(quat, len(t), label+'_quat')
    return plan


def plan_summary(plan):
    return {key: plan[key] for key in ('contract', 'config_source', 'overrides', 'drive', 'start', 'end', 'command_source')} | {
        'joint_names': plan.get('joint_names', []), 'ee_channels': list(plan['ee']),
        'frames': plan['end']-plan['start'], 'duration_sim_sec': float(plan['times'][-1]+plan['last_interval']),
        'warning': 'Playback completion is not task success or proof of original command identity.'}
