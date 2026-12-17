"""Configured auxiliary replay in the current Isaac stage; no capture/training changes.

ROS preparation advances asynchronously from Kit updates. Joint replay writes only
configured DOFs and preserves stage gains; EE replay transforms each recorded pose
into the controller's frame and uses its continuous Pose input. Playback completion
is distinct from task success and from exact reproduction of original planner commands.
"""
from datetime import datetime
import json
from pathlib import Path
import time
from typing import Any, Callable
import numpy as np

from .episode import Episode
from .replay_profile import prepare_plan, plan_summary, joint_selection

_STATE: dict[str, Any] = {'playing': False, 'paused': False, 'last_result': None}
_HOOK = {'sub': None}


def _log(msg):
    print(f'[live] {msg}', flush=True)


def is_playing():
    return bool(_STATE['playing'])


def status():
    ctx = _STATE.get('ctx') or {}
    plan = ctx.get('plan') or {}
    frame = ctx.get('last_frame', plan.get('start', 0))
    episode = ctx.get('episode')
    return dict(playing=is_playing(), paused=_STATE.get('paused', False),
                phase=ctx.get('phase', 'idle'), frame=frame, total=plan.get('end', 0),
                t=float(episode.t[frame]) if episode is not None else 0.,
                frames_done=ctx.get('frames_done',0), app_dt_ms=round(ctx.get('app_dt',0)*1000,2),
                last_result=_STATE.get('last_result'))


def pause():
    _STATE['paused'] = True


def resume():
    _STATE['paused'] = False


def stop():
    if is_playing():
        _STATE['cancel'] = True


def load_plan(episode_path, robot_key='', task_key='', **options):
    """Also used by live --check: no Isaac or ROS imports, no mutations."""
    from .config_io import load_robot_config, load_task_config
    ep = Episode.load(episode_path)
    robot_key = robot_key or (ep.meta or {}).get('robot_key', '')
    task_key = task_key or (ep.meta or {}).get('task_key', '')
    if not robot_key or not task_key:
        raise ValueError('旧数据没有 robot/task 身份，请显式指定 --robot 和 --task')
    robot, task = load_robot_config(robot_key), load_task_config(robot_key,task_key)
    return ep, prepare_plan(ep,robot,task,**options)


def play_episode(episode_path: str | Path, robot_key='', drive='joints', speed=1.,
                 start=0, end=None, loop=False, on_frame: Callable | None=None,
                 left_topic=None, right_topic=None, pause_cm=None, home_frames=None,
                 waist_gain=None, joint_api='target', reset_objects=None, task_key='',
                 joint_src=None, restore_cm=None):
    """Start nonblocking playback; never reload a stage, start/stop a policy, or reset all DOFs."""
    if is_playing():
        return {'ok':False,'error':'已有回放运行，先停止该回放'}
    ctx = None
    try:
        if waist_gain is not None:
            raise ValueError('回放保留当前场景的 drive gains，不再使用硬编码 --waist-gain')
        if joint_api not in ('target','teleport'):
            raise ValueError('joint_api 必须是 target 或 teleport')
        ep, plan = load_plan(episode_path,robot_key,task_key,drive=drive,speed=speed,start=start,end=end,
            joint_src=joint_src,reset_objects=reset_objects,home_frames=home_frames,
            restore_cm=restore_cm,pause_cm=pause_cm,left_topic=left_topic,right_topic=right_topic)
        import omni.usd
        import omni.timeline
        stage = omni.usd.get_context().get_stage()
        tl = omni.timeline.get_timeline_interface()
        if stage is None or not tl.is_playing():
            raise ValueError('先打开对应场景并 Play；双足先启动独立站立策略')
        contract = plan['contract']
        if not stage.GetPrimAtPath(contract['articulation_prim']):
            raise ValueError('当前场景没有配置的 articulation: '+contract['articulation_prim'])
        now = time.monotonic()
        ctx = dict(episode=ep,plan=plan,stage=stage,timeline=tl,phase='preparing',started=now,
                   phase_wall=now,last_sim=float(tl.get_current_time()),last_progress=now,
                   frames_done=0,last_frame=plan['start'],next_frame=plan['start'],loop=loop,
                   cycle=0,joint_api=joint_api,on_frame=on_frame,ros=None,objects={},
                   errors=[],q_frames=[],q_targets=[],q_actuals=[],joint_max=0.,joint_errors=[],
                   last_target=None,pending_frame=None)
        if drive == 'joints':
            from isaacsim.core.experimental.prims import Articulation
            art = Articulation(contract['articulation_prim'])
            dofs = list(art.dof_names)
            actual_selection = [dofs[i] for i in joint_selection(dofs,contract['profile']['joints'])]
            if set(actual_selection) != set(plan['joint_names']):
                raise ValueError('场景允许驱动的关节与 episode 不一致，拒绝部分回放')
            ctx.update(art=art,indices=np.array([dofs.index(n) for n in plan['joint_names']],dtype=np.int64))
            _log(f"关节白名单 {len(plan['joint_names'])}: {plan['joint_names']}；保留当前 drive gains")
        if contract['profile']['reset_objects']:
            from isaacsim.core.experimental.prims import RigidPrim
            for label,prim in contract['tracked_prims'].items():
                if not stage.GetPrimAtPath(prim):
                    raise ValueError(f'复位物体 prim 不存在: {prim}')
                ctx['objects'][label] = RigidPrim(prim)
        if drive == 'ee' or contract['profile']['controllers'].get('joint_pause'):
            from .replay_ros import ReplayROS
            ctx['ros'] = ReplayROS(plan,ep)
        _STATE.update(playing=True,paused=False,cancel=False,ctx=ctx,last_result=None)
        _install_update_hook()
        _log(f"配置: {contract['robot_key']}/{contract['task_key']} ({plan['config_source']})")
        _log(f"指令来源: {plan['command_source']}；{plan['end']-plan['start']} 帧")
        if drive == 'ee':
            _log(f"EE {ep.frame_id} → {contract['profile']['ee']['target_frame']}，连续 Pose；等待控制器/TF/反馈就绪")
        return dict(ok=True,frames=plan['end']-plan['start'],drive=drive,
                    driven_joints=len(plan.get('joint_names',[])),profile=plan_summary(plan))
    except Exception as exc:
        if ctx and ctx.get('ros'):
            ctx['ros'].close()
        _uninstall_update_hook()
        _STATE.update(playing=False,ctx=None)
        return {'ok':False,'error':str(exc)}


def _install_update_hook():
    import omni.kit.app
    _HOOK['sub'] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(_on_update,name='fasim.sdg.live_replay')


def _uninstall_update_hook():
    sub = _HOOK.get('sub')
    _HOOK['sub'] = None
    if sub is not None:
        sub.unsubscribe()


def _quat_mix(a, b, ratio):
    a,b = np.asarray(a),np.asarray(b)
    if np.dot(a,b)<0:
        b=-b
    q=(1-ratio)*a+ratio*b
    return q/np.linalg.norm(q)


def _write_joints(ctx, values):
    values = np.asarray(values,dtype=np.float32).reshape(1,-1)
    if not np.isfinite(values).all():
        raise RuntimeError('非法关节目标')
    art, indices = ctx['art'],ctx['indices']
    if ctx['joint_api']=='teleport':
        art.set_dof_positions(values,dof_indices=indices)
    art.set_dof_position_targets(values,dof_indices=indices)
    ctx['last_target'] = values.reshape(-1).copy()


def _sample_joints(ctx):
    if ctx['pending_frame'] is None:
        return
    actual = np.asarray(ctx['art'].get_dof_positions(dof_indices=ctx['indices']),dtype=float).reshape(-1)
    if actual.shape != ctx['last_target'].shape or not np.isfinite(actual).all():
        raise RuntimeError('关节反馈无效')
    target = ctx['last_target'].copy()
    error = float(np.max(np.abs(actual-target)))
    ctx['joint_max'] = max(ctx['joint_max'],error)
    ctx['joint_errors'].append(error)
    ctx['q_frames'].append(ctx['pending_frame'])
    ctx['q_targets'].append(target)
    ctx['q_actuals'].append(actual)
    ctx['pending_frame'] = None


def _begin_home(ctx, now):
    p = ctx['plan']
    if p['drive']=='joints':
        ctx['home_from'] = np.asarray(ctx['art'].get_dof_positions(dof_indices=ctx['indices']),dtype=float).reshape(-1)
        if not np.isfinite(ctx['home_from']).all():
            raise RuntimeError('归位前关节状态无效')
    else:
        ctx['home_from'] = {s:ctx['ros'].actual_pose(s) for s in p['ee']}
        ctx['ros'].sent_grips.clear()
        ctx['ros'].publish_grippers(p['start'])
    ctx.update(phase='homing',home_start=now,phase_wall=time.monotonic())


def _home(ctx, now):
    plan=ctx['plan'];duration=plan['contract']['profile']['homing_seconds']
    ratio=min(1.,max(0.,(now-ctx['home_start'])/duration)) if duration else 1.
    ratio=.5-.5*np.cos(np.pi*ratio)
    if plan['drive']=='joints':
        goal=plan['q'][plan['start']]
        _write_joints(ctx,ctx['home_from']+(goal-ctx['home_from'])*ratio)
    else:
        poses={}
        for side,(pos,quat) in plan['ee'].items():
            a,q=ctx['home_from'][side]
            poses[side]=(a+(pos[plan['start']]-a)*ratio,_quat_mix(q,quat[plan['start']],ratio))
        ctx['ros'].publish_poses(poses)
    if ratio >= 1.-1e-12:
        # Restore after the approach, so homing cannot disturb the initial object layout.
        for label,view in ctx['objects'].items():
            pos,quat=ctx['episode'].objects[label]
            view.set_world_poses(np.asarray(pos[plan['start']],dtype=np.float32).reshape(1,3),
                                np.asarray(quat[plan['start']],dtype=np.float32).reshape(1,4))
            view.set_velocities(linear_velocities=np.zeros((1,3),dtype=np.float32),
                                angular_velocities=np.zeros((1,3),dtype=np.float32))
        ctx.update(phase='playing',epoch=now,next_frame=plan['start'],pending_frame=None)
        _log('准备完成，开始轨迹；物体按本次 start 帧复位')


def _on_update(_event):
    if not is_playing():
        return
    ctx=_STATE['ctx'];profile=ctx['plan']['contract']['profile'];wall=time.monotonic()
    try:
        import omni.usd
        if omni.usd.get_context().get_stage()!=ctx['stage']:
            raise RuntimeError('场景已变化，停止旧场景回放')
        if not ctx['timeline'].is_playing():
            raise RuntimeError('仿真不在 Play；停止回放但不操作仿真/站立策略')
        now=float(ctx['timeline'].get_current_time())
        dt=now-ctx['last_sim']
        ctx['last_sim']=now
        if dt < -1e-8:
            raise RuntimeError('仿真时间回退，拒绝沿用旧回放时间轴')
        if dt>0:
            ctx['app_dt']=dt;ctx['last_progress']=wall
        if _STATE.get('cancel'):
            _finish('cancelled')
            return
        ros=ctx['ros']
        if ctx['phase']=='restoring':
            if ros.poll_restore():
                _finish(ctx['finish_status'],ctx.get('finish_error'),allow_restore=False)
            elif wall-ctx['phase_wall']>profile['prepare_timeout_sec']:
                raise RuntimeError('恢复控制器超时')
            return
        if _STATE.get('paused'):
            if ros:
                ros.spin()
            for key in ('epoch','home_start'):
                if key in ctx:ctx[key]+=dt
            ctx['phase_wall']=wall;ctx['last_progress']=wall
            return
        if wall-ctx['last_progress']>profile['stall_timeout_sec']:
            raise RuntimeError('仿真时间长时间未推进')
        if ctx['phase']=='preparing':
            if ros and not ros.poll_ready():
                if wall-ctx['phase_wall']>profile['prepare_timeout_sec']:
                    raise RuntimeError('回放准备超时: '+ros.wait_reason)
                return
            _begin_home(ctx,now)
        elif ros:
            ros.spin()
        if ctx['phase']=='homing':
            _home(ctx,now)
            return
        plan=ctx['plan'];index=ctx['next_frame'];start=plan['start'];end=plan['end']
        elapsed=now-ctx['epoch']
        if index>=end:
            if plan['drive']=='joints' and ctx['last_target'] is not None:
                _write_joints(ctx,ctx['last_target'])
            if elapsed<plan['times'][-1]+plan['last_interval']:
                return
            if plan['drive']=='joints':_sample_joints(ctx)
            if ctx['loop']:
                ctx['cycle']+=1;_begin_home(ctx,now)
            else:
                _finish('completed')
            return
        if elapsed+1e-8 < plan['times'][index-start]:
            if plan['drive']=='joints' and ctx['last_target'] is not None:
                _write_joints(ctx,ctx['last_target'])  # Hold the last emitted target, never the next frame.
            return
        if plan['drive']=='joints':
            _sample_joints(ctx)
            _write_joints(ctx,plan['q'][index])
            ctx['pending_frame']=index
        else:
            ros.publish_poses({s:(p[index],q[index]) for s,(p,q) in plan['ee'].items()})
            ros.publish_grippers(index)
        ctx['last_frame']=index;ctx['next_frame']=index+1;ctx['frames_done']+=1
        if ctx['on_frame']:
            ctx['on_frame'](index,{'t':float(ctx['episode'].t[index]),'frame':index})
        if ctx['frames_done']%100==0:
            _log(f"{ctx['frames_done']} 帧已发送；{plan['drive']}（任务成功与轨迹精度需另行验收）")
    except Exception as exc:
        _log('ERROR '+str(exc))
        _finish('error',str(exc),allow_restore=False)


def _finish(result_status='completed', error=None, *, allow_restore=True):
    ctx=_STATE.get('ctx')
    if not ctx:
        return
    plan=ctx['plan'];profile=plan['contract']['profile'];ros=ctx.get('ros')
    if (allow_restore and result_status=='completed' and ros and ros.paused_controllers
            and profile['controllers'].get('restore_after_joints',False)):
        ros.begin_restore()
        ctx.update(phase='restoring',phase_wall=time.monotonic(),finish_status=result_status,finish_error=error)
        return
    result=dict(ok=result_status=='completed',status=result_status,error=error,drive=plan['drive'],
                frames=ctx['frames_done'],cycles=ctx['cycle']+1,profile=plan_summary(plan),
                source_episode=str(ctx['episode'].path),
                duration_wall_sec=time.monotonic()-ctx['started'],
                app_dt_ms=round(ctx.get('app_dt',0)*1000,2),task_success_evaluated=False,
                feedback=ros.metrics() if ros else {})
    if plan['drive']=='joints':
        result.update(driven_joints=len(plan['joint_names']),max_err_mrad=ctx['joint_max']*1000,
                      p95_err_mrad=float(np.percentile(ctx['joint_errors'],95))*1000 if ctx['joint_errors'] else None)
    try:
        base=Path(ctx['episode'].path).with_suffix('')
        prefix=str(base)+'.replay_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        if ctx['q_frames']:
            output=prefix+'.npz'
            np.savez_compressed(output,frame=ctx['q_frames'],target=ctx['q_targets'],actual=ctx['q_actuals'],
                dof_names=np.array(plan['joint_names']),source_episode=np.array(str(ctx['episode'].path)),
                joint_src=np.array(plan['command_source']))
            result['joint_log']=output
        result['report']=prefix+'.json'
        Path(result['report']).write_text(json.dumps(result,ensure_ascii=False,indent=2))
    except Exception as exc:
        result['report_error']=str(exc)
        _log('WARN 回放诊断未写入: '+str(exc))
    finally:
        try:
            if ros:ros.close()
        finally:
            _uninstall_update_hook()
            _STATE.update(playing=False,paused=False,ctx=None,last_result=result,cancel=False)
    _log(f"回放 {result_status}: {result['frames']} 帧；保持仿真和独立策略")
    if result['feedback'].get('controllers_left_inactive'):
        _log('关节回放让出的控制器仍 inactive: '+str(result['feedback']['controllers_left_inactive']))
