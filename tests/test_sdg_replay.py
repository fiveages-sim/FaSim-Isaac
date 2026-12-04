"""Auxiliary replay contracts and Kit lifecycle, without a running simulator."""
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS, ModuleType
from copy import deepcopy
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'exts/fasim.replicator.sdg'))
from fasim.replicator.sdg.episode import Episode
from fasim.replicator.sdg.types import RobotSpec,TaskSpec
from fasim.replicator.sdg.config_io import load_robot_config,load_task_config
from fasim.replicator.sdg.replay_profile import prepare_plan,gripper_commands,ros_name
from fasim.replicator.sdg import live_replay as live
from fasim.replicator.sdg.replay_ros import ReplayROS


def fixture_data(tmp_path):
    profile=dict(version=1,namespace='cell_a',homing_seconds=0,reset_objects=True,
        joints={'include':['arm_joint','grip_joint'],'exclude':[],'source':'cmd'},
        controllers={},
        ee=dict(source='fk_command',transport='pose',target_frame='base',topics={'left':'target'},
                tcp_frames={'left':'tcp'},feedback_topics={},max_tf_age_sec=.25),
        grippers={'tool':dict(joint='grip_joint',topic='grip/target_percent',position_at_zero=-.02,position_at_one=.0245)})
    robot=RobotSpec('custom','/Robot','/Robot/base',replay=profile)
    task=TaskSpec('task',Path('scene.usda'),tracked_prims={'part':'/part'})
    q=np.array([[9,0,0],[9,1,.0245],[9,2,-.02]],dtype=float)
    quat=np.tile([1.,0,0,0],(3,1));pos=np.array([[1,0,0],[1,0,.1],[1,0,.2]],dtype=float)
    ep=Episode(t=np.array([10.,10.2,10.6]),joint_pos=q.copy(),joint_names=['leg_joint','arm_joint','grip_joint'],
        joint_pos_cmd=q.copy(),left_pos=pos,left_quat=quat,right_pos=pos,right_quat=quat,
        left_cmd_pos=pos.copy(),left_cmd_quat=quat.copy(),right_cmd_pos=pos.copy(),right_cmd_quat=quat.copy(),
        objects={'part':(pos.copy(),quat.copy())},meta={'robot_key':'custom','task_key':'task'})
    ep.save(tmp_path/'episode.npz');ep.path=tmp_path/'episode.npz'
    return ep,robot,task


def test_task_overrides_are_deep_and_not_written_back(tmp_path):
    ep,robot,task=fixture_data(tmp_path)
    task.replay.update(ee={'topics':{'left':'other_target'}},homing_seconds=1)
    p=prepare_plan(ep,robot,task,drive='ee')
    assert p['contract']['profile']['ee']['target_frame']=='base'
    assert p['contract']['profile']['ee']['topics']['left']=='other_target'
    assert robot.replay['ee']['topics']['left']=='target'
    assert 'replay_contract' not in ep.meta
    assert ros_name('cell_a','other_target')=='/cell_a/other_target'
    assert ros_name('cell_a','/global')=='/global'


@pytest.mark.parametrize('robot_key,allowed,forbidden',[
 ('unitree_g1',['left_shoulder_pitch_joint','left_gripper_joint'],['left_hip_pitch_joint','waist_yaw_joint','left_gripper_joint1']),
 ('unitree_g1d',['LZ_mt_Joint','waist_yaw_joint','left_gripper_joint'],['Left_Wheel_Joint','fl_caster_wheel_joint','left_gripper_joint1'])])
def test_shipped_joint_control_ownership(robot_key,allowed,forbidden,tmp_path):
    robot=load_robot_config(robot_key);task=load_task_config(robot_key,'sinopec_test_tube')
    names=['left_shoulder_pitch_joint','right_shoulder_pitch_joint','left_elbow_joint','right_elbow_joint',
           'left_wrist_yaw_joint','right_wrist_yaw_joint','left_gripper_joint','right_gripper_joint',
           'waist_yaw_joint','waist_pitch_joint','LZ_mt_Joint','LZ_it_Joint',*forbidden]
    names=list(dict.fromkeys(names));n=len(names)
    ep,_,_=fixture_data(tmp_path)
    ep.joint_names=names;ep.joint_pos=np.zeros((3,n));ep.joint_pos_cmd=np.zeros((3,n))
    ep.meta={'robot_key':robot_key,'task_key':'sinopec_test_tube'}
    p=prepare_plan(ep,robot,task,reset_objects=False)
    assert set(allowed)<=set(p['joint_names'])
    assert not set(forbidden)&set(p['joint_names'])
    assert 'joint_state_broadcaster' not in p['contract']['profile']['controllers']['joint_pause']


def test_gripper_fixed_calibration_handles_constant_and_inverted_episodes(tmp_path):
    ep,robot,task=fixture_data(tmp_path)
    ep.joint_pos_cmd[:,2]=0
    p=prepare_plan(ep,robot,task,drive='ee')
    assert np.allclose(p['grippers']['tool'],.02/.0445)  # Not 0/1 based on the sampled range.
    robot.replay['grippers']['tool'].update(position_at_zero=.0245,position_at_one=-.02)
    assert np.allclose(prepare_plan(ep,robot,task,drive='ee')['grippers']['tool'],.0245/.0445)


def test_g1_arm_controller_does_not_require_g1d_wbc_mode_topic():
    from fasim.replicator.sdg.replay_profile import configured_contract
    for robot_key in ('unitree_g1', 'unitree_g1d'):
        profile = configured_contract(load_robot_config(robot_key),
            load_task_config(robot_key, 'sinopec_test_tube'))['profile']
        assert profile['ee']['fsm']['required_state'] == 3
        assert bool(profile['ee'].get('mode_commands')) == (robot_key == 'unitree_g1d')


@pytest.mark.parametrize('damage',['identity','command_missing','nan','time','quat','tf_age','topic','object'])
def test_bad_inputs_fail_before_runtime(tmp_path,damage):
    ep,robot,task=fixture_data(tmp_path)
    if damage=='identity':ep.meta['robot_key']='another'
    elif damage=='command_missing':ep.left_cmd_pos=None
    elif damage=='nan':ep.left_cmd_pos[1,0]=np.nan
    elif damage=='time':ep.t[1]=ep.t[0]
    elif damage=='quat':ep.left_cmd_quat[1]=0
    elif damage=='tf_age':robot.replay['ee']['max_tf_age_sec']=0
    elif damage=='topic':robot.replay['ee']['topics']['left']=''
    else:ep.objects={}
    with pytest.raises(ValueError):prepare_plan(ep,robot,task,drive='ee')


def test_command_missing_is_not_silently_replaced_with_measurement(tmp_path):
    ep,r,t=fixture_data(tmp_path);ep.joint_pos_cmd=None
    with pytest.raises(ValueError,match='joint_pos_cmd'):prepare_plan(ep,r,t)
    p=prepare_plan(ep,r,t,joint_src='actual');assert p['command_source']=='actual'


@pytest.fixture
def kit(tmp_path,monkeypatch):
    ep,r,t=fixture_data(tmp_path)
    stage=NS(GetPrimAtPath=lambda p:True)
    timeline=NS(now=0.,playing=True,get_current_time=lambda:timeline.now,is_playing=lambda:timeline.playing)
    art=NS(dof_names=['leg_joint','arm_joint','grip_joint'],q=np.array([9.,0,0]),writes=[])
    def read(dof_indices):return art.q[dof_indices].reshape(1,-1)
    def write(values,dof_indices):
        art.writes.append((timeline.now,list(dof_indices),np.array(values).reshape(-1).copy()))
        art.q[dof_indices]=np.array(values).reshape(-1)
    art.get_dof_positions=read;art.set_dof_position_targets=write;art.set_dof_positions=write
    objects=[]
    class Object:
        def __init__(self,path):self.path=path
        def set_world_poses(self,p,q):objects.append((self.path,p.copy(),q.copy()))
        def set_velocities(self,**kwargs):pass
    omni=ModuleType('omni');usd=ModuleType('omni.usd');tl=ModuleType('omni.timeline')
    usd.get_context=lambda:NS(get_stage=lambda:stage)
    tl.get_timeline_interface=lambda:timeline
    omni.usd=usd;omni.timeline=tl
    for name,value in [('omni',omni),('omni.usd',usd),('omni.timeline',tl)]:monkeypatch.setitem(sys.modules,name,value)
    prims=ModuleType('isaacsim.core.experimental.prims');prims.Articulation=lambda path:art;prims.RigidPrim=Object
    monkeypatch.setitem(sys.modules,'isaacsim.core.experimental.prims',prims)
    monkeypatch.setattr(live,'_install_update_hook',lambda:None)
    monkeypatch.setattr(live,'_uninstall_update_hook',lambda:None)
    monkeypatch.setattr(live,'load_plan',lambda path,robot_key='',task_key='',**kw:(ep,prepare_plan(ep,r,t,**kw)))
    live._STATE.clear();live._STATE.update(playing=False,paused=False,last_result=None)
    def tick(now):timeline.now=now;live._on_update(None)
    yield NS(ep=ep,robot=r,task=t,art=art,timeline=timeline,tick=tick,objects=objects)
    if live.is_playing():live.stop();tick(timeline.now)


def test_irregular_time_axis_holds_last_target_and_only_allowed_dofs(kit):
    assert live.play_episode(kit.ep.path)['ok']
    kit.tick(0);kit.tick(0)  # Zero-duration homing then first sample.
    kit.tick(.1)
    assert kit.art.writes[-1][2][0]==0  # Never emit the next target early.
    kit.tick(.2);assert kit.art.writes[-1][2][0]==1
    kit.tick(.59);assert kit.art.writes[-1][2][0]==1
    kit.tick(.6);assert kit.art.writes[-1][2][0]==2
    kit.tick(1.)
    result=live.status()['last_result']
    assert result['ok'] and result['frames']==3 and result['status']=='completed'
    assert kit.art.q[0]==9 and all(0 not in indices for _,indices,_ in kit.art.writes)
    assert len(kit.objects)==1 and kit.timeline.playing
    with np.load(result['joint_log']) as z:assert z['frame'].tolist()==[0,1,2]


def test_pause_resume_rebases_clock_and_cancel_does_not_stop_simulation(kit):
    live.play_episode(kit.ep.path);kit.tick(0);kit.tick(0)
    live.pause();before=len(kit.art.writes);kit.tick(3)
    assert len(kit.art.writes)==before and live.status()['frames_done']==1
    live.resume();kit.tick(3.1);assert live.status()['frames_done']==1
    kit.tick(3.2);assert live.status()['frames_done']==2
    live.stop();kit.tick(3.3)
    assert live.status()['last_result']['status']=='cancelled' and kit.timeline.playing


def test_loop_resets_time_and_objects_and_long_episodes_are_allowed(kit):
    kit.ep.t=np.array([100.,130.,170.])
    live.play_episode(kit.ep.path,loop=True)
    for now in (0,0,30,70,110):kit.tick(now)
    assert live.is_playing() and live.status()['frames_done']==3
    kit.tick(110);kit.tick(110)
    assert live.status()['frames_done']==4 and len(kit.objects)==2


def test_timeline_reset_is_error_not_success(kit):
    live.play_episode(kit.ep.path);kit.tick(0);kit.tick(.1);kit.tick(0)
    assert live.status()['last_result']['status']=='error'
    assert '时间回退' in live.status()['last_result']['error']


def test_preparation_timeout_never_writes_targets(kit,monkeypatch):
    import fasim.replicator.sdg.replay_ros as module
    class Pending:
        paused_controllers=[];wait_reason='no controller service'
        def __init__(self,*a):pass
        def poll_ready(self):return False
        def metrics(self):return {}
        def close(self):pass
    monkeypatch.setattr(module,'ReplayROS',Pending)
    kit.robot.replay['controllers']={'joint_pause':['arm_controller']}
    live.play_episode(kit.ep.path);live._STATE['ctx']['phase_wall']-=20;kit.tick(0)
    assert live.status()['last_result']['status']=='error'
    assert not kit.art.writes and not kit.objects and kit.timeline.playing


def test_ee_objects_reset_and_fk_targets_used_without_joint_writes(kit,monkeypatch):
    import fasim.replicator.sdg.replay_ros as module
    instances=[]
    class Ros:
        paused_controllers=[];sent_grips={}
        def __init__(self,*a):self.poses=[];self.grips=[];instances.append(self)
        def poll_ready(self):return True
        def spin(self):pass
        def actual_pose(self,s):return np.zeros(3),np.array([1.,0,0,0])
        def publish_poses(self,p):self.poses.append(deepcopy(p))
        def publish_grippers(self,i):self.grips.append(i)
        def metrics(self):return {'joint_samples':3}
        def close(self):pass
    monkeypatch.setattr(module,'ReplayROS',Ros)
    kit.ep.left_pos[:]=99  # Measured values must never substitute for FK commands.
    assert live.play_episode(kit.ep.path,drive='ee')['ok']
    for now in (0,0,.2,.6,1.):kit.tick(now)
    assert live.status()['last_result']['ok']
    assert len(kit.objects)==1 and not kit.art.writes
    assert np.allclose(instances[0].poses[-1]['left'][0],kit.ep.left_cmd_pos[-1])


def test_controller_pause_is_named_and_acknowledged(monkeypatch):
    srv=ModuleType('controller_manager_msgs.srv');srv.ListControllers=NS(Request=lambda:NS())
    monkeypatch.setitem(sys.modules,'controller_manager_msgs.srv',srv)
    r=ReplayROS.__new__(ReplayROS);r.ready=False;r.phase='controllers';r.spin=lambda:None
    r.plan={'drive':'joints'};r.cm_names=['arm'];r.paused_controllers=[]
    r.list_client=NS(service_is_ready=lambda:True)
    response=NS(controller=[NS(name='arm',state='active'),NS(name='standing',state='active'),NS(name='joint_state_broadcaster',state='active')])
    r.future=NS(done=lambda:True,result=lambda:response)
    r.switch_client=NS(service_is_ready=lambda:True);calls=[]
    def switch(a,d):calls.append((a,d));r.future=NS(done=lambda:False)
    r._switch=switch
    assert not r.poll_ready() and calls==[([],['arm'])]
    assert not r.ready
    r.future=NS(done=lambda:True,result=lambda:NS(ok=False))
    with pytest.raises(RuntimeError,match='让出'):r.poll_ready()


def test_tf_uses_target_from_source_and_rejects_stale_data(monkeypatch):
    m=ModuleType('rclpy.time');m.Time=lambda:0;monkeypatch.setitem(sys.modules,'rclpy.time',m)
    r=ReplayROS.__new__(ReplayROS);calls=[]
    transform=NS(header=NS(stamp=NS(sec=4,nanosec=0)))
    r.buffer=NS(lookup_transform=lambda target,source,stamp:(calls.append((target,source)) or transform))
    r.node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=4100000000)))
    r.ee={'max_tf_age_sec':.25}
    r.transform('base','world');assert calls==[('base','world')]
    r.node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=5000000000)))
    with pytest.raises(RuntimeError,match='时间过期'):r.transform('base','world')


def test_ros_executor_drains_without_kit_ticks_and_closes_own_node(monkeypatch):
    import threading
    callbacks = threading.Event()
    executor = NS()
    class Executor:
        def __init__(self, context):
            executor.context = context
            self.wake_event = threading.Event()
        def add_node(self, node):executor.node = node
        def spin_once(self, timeout_sec):
            callbacks.set()
            self.wake_event.wait(timeout_sec)
        def wake(self):self.wake_event.set()
        def remove_node(self, node):executor.removed = node
        def shutdown(self, timeout_sec):executor.closed = True
    module = ModuleType('rclpy.executors');module.SingleThreadedExecutor = Executor
    monkeypatch.setitem(sys.modules, 'rclpy.executors', module)
    destroyed = []
    r = ReplayROS.__new__(ReplayROS)
    r.node = NS(context=object(), destroy_node=lambda:destroyed.append(True))
    r.rclpy = NS(ok=lambda:True)
    r._start_executor()
    try:
        assert callbacks.wait(1.)  # No Kit call to r.spin() is required.
        r.spin()
    finally:
        r.close()
    assert not r._spin_thread.is_alive()
    assert executor.removed is r.node and executor.closed and destroyed


def test_ros_background_failure_is_reported_to_kit():
    r = ReplayROS.__new__(ReplayROS)
    r._spin_error = ValueError('bad transform')
    with pytest.raises(RuntimeError, match='bad transform'):
        r.spin()


def test_cli_wait_propagates_runtime_failure(monkeypatch,tmp_path):
    script=ROOT/'exts/fasim.replicator.sdg/scripts/cli.py'
    spec=importlib.util.spec_from_file_location('replay_cli_test',script)
    cli=importlib.util.module_from_spec(spec);spec.loader.exec_module(cli)
    ep,_,_=fixture_data(tmp_path)
    args=NS(episode=str(ep.path),drive='ee',speed=1,start=0,end=0,loop=False,robot='custom',task='task',
            pause_cm=None,home_frames=None,waist_gain=None,joint_api='target',joint_src=None,reset_objects=None,
            restore_cm=None,left_topic=None,right_topic=None,check=False,wait=True)
    replies=iter([{'ok':True,'frames':3,'drive':'ee'},
        {'ok':True,'playing':False,'last_result':{'ok':False,'status':'error','error':'TF stale','frames':0}}])
    monkeypatch.setattr(cli,'_request',lambda *a,**kw:next(replies));monkeypatch.setattr(cli.time,'sleep',lambda x:None)
    assert cli.cmd_live(args)==1
