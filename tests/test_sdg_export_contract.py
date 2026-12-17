"""Semantic regressions: non-G1 endpoints, rigid frame bridges, legacy opt-out."""
import json
from pathlib import Path
import sys
import numpy as np
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'exts/fasim.replicator.sdg'))
from fasim.replicator.sdg import export_contract as c, export_lerobot as ex


def contract():
    return {'schema_version':1, 'grippers':{s:dict(joint=s+'_custom', position_at_zero=0., position_at_one=.04) for s in ('left','right')},
            'pose_frame':dict(source='usd_world',target='controller',target_in_source=dict(position=[.05,0,0],quaternion_wxyz=[1,0,0,0]))}


@pytest.mark.parametrize('seq,expected', [([0,.04,0],[0,1,0]),([.04,0,.04],[1,0,1]),([0,0],[0,0]),([.04,.04],[1,1])])
def test_explicit_endpoints_ignore_start_and_range(seq,expected):
    cfg=c.validate(contract())
    out=c.gripper_switches(['left_custom','right_custom'],np.array([seq,seq]).T,len(seq),cfg['grippers'])
    assert np.array_equal(out,np.array([expected,expected]).T)


def test_binary_soft_stop_holds_are_closed_even_without_a_zero_sample():
    cfg = contract()
    left, right = cfg['grippers'].values()
    left.update(position_at_one=.038372, open_tolerance=.0001)
    right.update(position_at_zero=.038372, position_at_one=0., open_tolerance=.0001)
    seq = np.array([.038372, .023163, .023172, 0., .023174, .038371])
    commands = np.column_stack((seq, .038372 - seq))
    labels = c.gripper_switches(['left_custom', 'right_custom'], commands, len(seq),
                                c.validate(cfg)['grippers'])
    assert labels == [[v, v] for v in [1, 0, 0, 0, 0, 1]]
    # Previously frozen contracts retain nearest-endpoint behavior.
    del left['open_tolerance']
    assert c.gripper_switches(['left_custom', 'right_custom'], commands, 2,
                              c.validate(cfg)['grippers'])[1] == [1, 0]


@pytest.mark.parametrize('tol', [0, -1, .02, float('nan'), float('inf'), True, '0.001'])
def test_invalid_open_tolerance(tol):
    cfg = contract()
    cfg['grippers']['left']['open_tolerance'] = tol
    with pytest.raises(ValueError, match='open_tolerance'):
        c.validate(cfg)


def test_idle_must_not_overlap_open_range():
    cfg = contract()
    cfg['grippers']['left'].update(open_tolerance=.002, idle_position=.038, idle_tolerance=.001)
    with pytest.raises(ValueError, match='overlap'):
        c.validate(cfg)


def test_reverse_endpoints_and_explicit_idle():
    cfg=contract()['grippers']
    for g in cfg.values():g.update(position_at_zero=.04,position_at_one=-.02,idle_position=0,idle_tolerance=.001)
    assert c.gripper_switches(['left_custom','right_custom'],[[0,0],[.04,.04],[0,0],[-.02,-.02]],4,cfg)==[[1,1],[0,0],[0,0],[1,1]]


@pytest.mark.parametrize('mutation', [lambda x:x['grippers']['left'].update(idle_position=0), lambda x:x['grippers']['left'].update(position_at_one=0),lambda x:x['pose_frame']['target_in_source'].update(quaternion_wxyz=[0,0,0,0]),lambda x:x.update(typo=True)])
def test_invalid_contract_fails(mutation):
    cfg=contract();mutation(cfg)
    with pytest.raises(ValueError):c.validate(cfg)


def test_missing_joint_and_nan_fail():
    for names,commands in [(['left_custom','wrong'],[[0,0]]),(['left_custom','right_custom'],[[0,float('nan')]])]:
        with pytest.raises(ValueError):c.gripper_switches(names,commands,1,contract()['grippers'])


def test_rotated_translated_frame_inverse():
    cfg=contract();cfg['pose_frame']['target_in_source']={'position':[1,2,3],'quaternion_wxyz':[2**-.5,0,0,2**-.5]}
    p,q=c.transform_pose([[1,3,3],[0,2,3]],[[2**-.5,0,0,2**-.5]]*2,c.validate(cfg))
    assert np.allclose(p,[[1,0,0],[0,1,0]],atol=1e-12)
    assert np.allclose(q,[[1,0,0,0]]*2,atol=1e-12)


def test_snapshot_and_override_guard():
    cfg=contract();f=cfg['pose_frame'];f.pop('target_in_source');f['reference_prim']='/scene/origin'
    frozen=c.resolve(cfg,lambda prim:([.05,0,0],[1,0,0,0]))
    assert c.select_contracts([{}, {'export_config':frozen}],contract())==[contract()]*2
    with pytest.raises(ValueError):c.select_contracts([{}, {'export_config':frozen}])
    wrong=contract();wrong['pose_frame']['target_in_source']['position']=[0,0,0]
    with pytest.raises(ValueError):c.select_contracts([{'export_config':frozen}],wrong)


def test_legacy_g1_style_unchanged(tmp_path):
    p=tmp_path/'ep.npz';seq=np.array([0,.0245,-.02,0,.0245])
    np.savez(p,joint_names=['left_gripper_joint','right_hand_finger_joint'],joint_pos_cmd=np.stack([seq,seq],1))
    assert ex._gripper_switch_series(p,5)==[(1,1),(1,1),(0,0),(0,0),(1,1)]
    assert c.validate({})=={}


def test_action_frame_and_quaternion_order(tmp_path):
    p=tmp_path/'ep.npz';cfg=contract()
    vals={f'{s}_cmd_{k}':np.array(v) for s in ('left','right') for k,v in [('pos',[[.1,.2,.3]]),('quat',[[1,0,0,0]])]}
    np.savez(p,**vals,joint_names=['left_custom','right_custom'],joint_pos_cmd=[[0,.04]])
    a=ex._load_ee_actions(p,1,True,cfg)[0]
    assert np.allclose(a,[.05,.2,.3,0,0,0,1,.05,.2,.3,0,0,0,1,0,1])


POLICY = {'mode':'continuous', 'initial':'largest_component_positive'}


def test_sign_policy_order_equivalence_and_rotation_preservation():
    # Cross w=0 without crossing a representation hemisphere boundary.
    q=np.array([[.1,.995,0,0],[-.1,.995,0,0],[.2,-.98,0,0]])
    q/=np.linalg.norm(q,axis=1,keepdims=True)
    fixed=c.continuous_quaternions(q,POLICY)
    assert np.all(np.sum(fixed[:-1]*fixed[1:],axis=1)>=0)
    assert fixed[1,0]<0  # not naive per-frame w-positive canonicalization
    assert np.allclose(np.abs(np.sum(q*fixed,axis=1)),1)
    assert np.array_equal(c.continuous_quaternions(q[:,[1,2,3,0]],POLICY,order='xyzw'),fixed[:,[1,2,3,0]])
    assert np.array_equal(c.continuous_quaternions(-q,POLICY),fixed)
    assert np.array_equal(c.continuous_quaternions(fixed,POLICY),fixed)
    assert c.continuous_quaternions(q,None) is q


def test_named_groups_and_no_other_action_changes():
    names=['gripper','tool.quat.z','tool.quat.w','tool.quat.x','tool.quat.y','x']
    a=np.array([[1,0,-1,0,0,7],[0,0,1,0,0,8]],dtype=np.float32)
    b=c.continuous_action_quaternions(a,names,POLICY)
    assert np.array_equal(a[:,[0,5]],b[:,[0,5]])
    assert np.array_equal(b[:,2],[1,1])
    assert np.array_equal(a[:,2],[-1,1])
    with pytest.raises(ValueError):c.continuous_action_quaternions(a,names[:-1],POLICY)
    with pytest.raises(ValueError):c.continuous_quaternions([[0,0,0,0]],POLICY)
    with pytest.raises(ValueError):c.validate({'schema_version':1,'quaternions':{'mode':'typo'}})


def test_export_policy_opt_in_and_episode_reset(tmp_path):
    p=tmp_path/'ep.npz'
    q=np.array([[.5,-.5,.5,-.5],[-.5,.5,-.5,.5]],dtype=np.float32)
    np.savez(p,**{s+'_cmd_'+k:v for s in ('left','right') for k,v in [('pos',np.zeros((2,3))),('quat',q)]})
    old=np.array(ex._load_ee_actions(p,2))
    assert np.array_equal(old[:,3:7],q[:,[1,2,3,0]])
    cfg={'schema_version':1,'quaternions':POLICY}
    new=np.array(ex._load_ee_actions(p,2,export_config=cfg))
    assert np.array_equal(new[:,3:7],np.repeat(q[:1,[1,2,3,0]],2,axis=0))
    assert np.array_equal(new,ex._load_ee_actions(p,2,export_config=cfg))
    with pytest.raises(ValueError):c.select_contracts([{'export_config':contract()}],{**contract(),**{'quaternions':POLICY}})
