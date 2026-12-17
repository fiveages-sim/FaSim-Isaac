import copy
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from fasim.replicator.sdg import randomization_v2 as v2
from fasim.replicator.sdg import randomize as legacy


class MemoryBackend:
    def __init__(self):
        self.values={p:{'pos':pos,'quat':[1.,0,0,0],'velocity':[.1,0,0,0,0,0]} for p,pos in {
            '/World/box':[.5,0,.025],'/World/marker_a':[.2,.3,0],
            '/World/marker_b':[.2,-.3,0],'/World/frame':[1.,2.,0]}.items()}
        self.kinds={p:('rigid_body' if p=='/World/box' else 'xform') for p in self.values}
        self.writes=[];self.fail=None;self.drift=0;self.started=False;self.signature='scene-v1'
    def paths(self,root):return list(self.values)
    def describe(self,path,kind='auto'):
        if path not in self.values:raise ValueError('Missing prim '+path)
        actual=self.kinds[path]
        if kind not in ('auto','frame',actual):raise ValueError('Wrong kind')
        return actual
    def read(self,path,kind):return copy.deepcopy(self.values[path])
    def write(self,path,kind,rec):
        self.writes.append(path)
        if self.fail==path:self.fail=None;raise RuntimeError('injected write failure')
        self.values[path]={k:copy.deepcopy(rec[k]) for k in ['pos','quat','velocity'] if k in rec}
    def scene_signature(self):return self.signature
    def begin(self):self.started=True
    def end(self):self.started=False
    def settle(self,n,fn):self.values['/World/box']['pos'][0]+=self.drift


def config():
    return {'schema_version':2,'seed':0,'regions':{'source':{'frame':'/World/frame','size':[.22,.22]}},
            'objects':[{'id':'box','prim':'/World/box','kind':'rigid_body','footprint':[.05,.05],
                        'sample':{'region':'source','z':.025,'yaw_deg':[-45,45]}},
                       {'id':'markers','select':{'root':'/World','glob':'marker_*','max_matches':2},
                        'kind':'xform','sample':{'offset':{'x':.03,'y':[-.02,.04]}}}],
            'execution':{'settle_steps':0}}


class LayoutTests(unittest.TestCase):
    def setUp(self):self.b=MemoryBackend();self.cfg=config();self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.dir=Path(self.tmp.name);self.snap=v2.save_snapshot(self.cfg,self.dir,self.b)
    def test_seed_episode_and_order_independence(self):
        objects=v2.resolve(self.cfg,self.b);one=v2.sample_layout(self.cfg,self.snap,objects,12)
        cfg=copy.deepcopy(self.cfg);cfg['objects'].reverse()
        two=v2.sample_layout(cfg,self.snap,v2.resolve(cfg,self.b),12)
        self.assertEqual(one['targets'],two['targets'])
        self.assertNotEqual(one['targets'],v2.sample_layout(cfg,self.snap,objects,13)['targets'])
        extra={'id':'extra','prim':'/World/extra','kind':'xform','sample':{'offset':{'x':.1}}}
        self.b.values['/World/extra']={'pos':[0,0,0],'quat':[1,0,0,0]};self.b.kinds['/World/extra']='xform';cfg['objects'].append(extra)
        sn=v2.snapshot(cfg,self.b);three=v2.sample_layout(cfg,sn,v2.resolve(cfg,self.b),12)
        self.assertEqual(one['targets'],[t for t in three['targets'] if t['id']!='extra'])
    def test_rotated_region_whole_footprint_100_seeds(self):
        self.b.values['/World/frame']['quat']=[math.sqrt(.5),0,0,math.sqrt(.5)]
        snap=v2.snapshot(self.cfg,self.b);objects=v2.resolve(self.cfg,self.b)
        for i in range(100):
            t=v2.sample_layout(self.cfg,snap,objects,i)['targets'][0]
            p=np.array(t['pos'])-[1,2,0];p=v2.rotate([math.sqrt(.5),0,0,-math.sqrt(.5)],p)
            for x in [-.025,.025]:
                for y in [-.025,.025]:
                    corner=np.array(t['pos'])+v2.rotate(t['quat'],[x,y,0])-[1,2,0]
                    local=v2.rotate([math.sqrt(.5),0,0,-math.sqrt(.5)],corner)
                    self.assertLessEqual(max(abs(local[0]),abs(local[1])),.11000001)
            self.assertAlmostEqual(p[2],.025)
    def test_preview_is_read_only_and_does_not_consume_episode(self):
        before=copy.deepcopy(self.b.values);r=v2.run(self.cfg,self.b,self.dir,preview=True)
        self.assertTrue(r['ok']);self.assertEqual(r['layout']['episode_index'],0)
        self.assertEqual(self.b.values,before);self.assertEqual(self.b.writes,[])
        self.assertEqual(json.loads((self.dir/'randomization_v2_state.json').read_text())['next_episode_index'],0)
    def test_success_manifest_and_no_baseline_drift(self):
        r=v2.run(self.cfg,self.b,self.dir,episode_index=7);self.assertTrue(r['ok'],r)
        self.assertTrue(Path(r['manifest']).exists());self.assertIn('/World/marker_a',r['layout']['actual'])
        self.b.values['/World/box']['pos']=[50,50,50]
        again=v2.run(self.cfg,self.b,self.dir,episode_index=7);self.assertTrue(again['ok'],again)
        self.assertEqual(r['layout']['targets'],again['layout']['targets'])
        self.assertEqual(self.b.values['/World/box']['velocity'],[0.]*6)
    def test_write_failure_rolls_back_pose_and_velocity(self):
        before=copy.deepcopy(self.b.values);self.b.fail='/World/marker_a'
        r=v2.run(self.cfg,self.b,self.dir);self.assertFalse(r['ok']);self.assertTrue(r['rolled_back']);self.assertEqual(self.b.values,before)
        self.assertFalse((self.dir/'layout.json').exists());self.assertFalse(self.b.started)
    def test_settle_drift_rejects_and_rolls_back(self):
        before=copy.deepcopy(self.b.values);self.b.drift=.1
        r=v2.run(self.cfg,self.b,self.dir);self.assertFalse(r['ok']);self.assertEqual(self.b.values,before)
    def test_manifest_failure_rolls_back_files_and_scene(self):
        before=copy.deepcopy(self.b.values);atomic=v2._atomic
        def fail(path,value):
            if Path(path).name=='layout.json':raise OSError('disk full')
            return atomic(path,value)
        with patch.object(v2,'_atomic',side_effect=fail):r=v2.run(self.cfg,self.b,self.dir)
        self.assertFalse(r['ok']);self.assertEqual(self.b.values,before);self.assertEqual(list((self.dir/'layouts').glob('*.json')),[])
    def test_no_fit_and_bad_config_do_not_write(self):
        self.cfg['objects'][0]['footprint']=[2,2]
        r=v2.run(self.cfg,self.b,self.dir);self.assertFalse(r['ok']);self.assertEqual(self.b.writes,[])
        self.cfg['typo']=1
        with self.assertRaises(ValueError):v2.validate_config(self.cfg)
    def test_selector_and_hierarchy_rejection(self):
        for pattern,maximum in [('no_such_*',2),('*',1)]:
            cfg=config();cfg['objects'][1]['select'].update(glob=pattern,max_matches=maximum)
            with self.assertRaises(ValueError):v2.resolve(cfg,self.b)
        cfg=config();cfg['objects'].append({'id':'dup','prim':'/World/box','sample':{'offset':{'x':1}}})
        with self.assertRaises(ValueError):v2.resolve(cfg,self.b)
    def test_snapshot_selection_and_scene_guard(self):
        self.b.signature='different scene';r=v2.run(self.cfg,self.b,self.dir);self.assertFalse(r['ok']);self.assertEqual(self.b.writes,[])
    def test_restore_baseline_does_not_consume_episode(self):
        self.assertTrue(v2.run(self.cfg,self.b,self.dir,episode_index=7)['ok'])
        state=(self.dir/'randomization_v2_state.json').read_text()
        r=v2.run(self.cfg,self.b,self.dir,restore=True)
        self.assertTrue(r['ok'],r)
        self.assertEqual(r['layout']['operation'],'restore_baseline')
        self.assertEqual(state,(self.dir/'randomization_v2_state.json').read_text())
        for p,rec in self.snap['objects'].items():
            self.assertEqual(self.b.values[p]['pos'],rec['pos'])
            self.assertEqual(self.b.values[p]['quat'],rec['quat'])
    def test_moved_frame_rejects_stale_baseline(self):
        self.b.values['/World/frame']['pos'][0]+=0.1
        r=v2.run(self.cfg,self.b,self.dir)
        self.assertFalse(r['ok']);self.assertEqual(self.b.writes,[])
    def test_bad_numeric_types_and_large_seed(self):
        for key,value in [('seed',True),('seed',2.1),('episode_index','7')]:
            cfg=copy.deepcopy(self.cfg);cfg[key]=value
            with self.assertRaises(ValueError):v2.validate_config(cfg)
        self.assertEqual(v2._integer(2**60+1,'seed'),2**60+1)
        self.cfg['objects'][0]['sample']['z']='.025'
        with self.assertRaises(ValueError):v2.validate_config(self.cfg)

    def test_versions_are_explicit(self):
        self.assertEqual(legacy.schema_version({}),1)
        for value in [0,3,True,'2']:
            with self.assertRaises(ValueError):legacy.schema_version({'schema_version':value})


class LegacyRegressionTests(unittest.TestCase):
    def test_g1_g1d_axes_and_place_on_keep_existing_semantics(self):
        import yaml
        root = Path(__file__).resolve().parents[1]
        for robot in ['unitree_g1', 'unitree_g1d']:
            with self.subTest(robot=robot):
                cfg = yaml.safe_load((root/'configs'/robot/'tasks/sinopec_test_tube.yaml').read_text())['randomize']
                self.assertEqual(legacy.schema_version(cfg), 1)
                cfg['seed'] = 37
                a, b, tube = [o['prim'] for o in cfg['objects']]
                q = [1, 0, 0, 0]
                positions = {a: [.6, -.3, .8], b: [.6, .3, .8], tube: [.61, -.32, .9]}
                snap = {'objects': {p: {'pos': xyz, 'quat': q} for p, xyz in positions.items()},
                        'frames': {a+'/hole_4': {'pos': [.62, -.31, 1.0], 'quat': q}}}
                current = {p: (np.array(xyz), np.array(q)) for p, xyz in positions.items()}
                writes = []
                def write(p, xyz, quat):
                    current[p] = (np.array(xyz), np.array(quat)); writes.append(p); return True
                with patch.object(legacy, 'load_snapshot', return_value=snap), \
                     patch.object(legacy, 'validate_snapshot', return_value=[]), \
                     patch.object(legacy, 'set_pose', side_effect=write), \
                     patch.object(legacy, 'get_pose_any', side_effect=lambda p: current[p]), \
                     patch.object(legacy, '_read_xform_via_service', return_value=(np.zeros(3),np.array(q),np.ones(3))), \
                     patch.object(legacy, '_log'):
                    result = legacy.restore_and_randomize(cfg, data_dir='/unused')
                self.assertTrue(result['ok']); self.assertEqual(result['warnings'], [])
                self.assertEqual(writes, [a, b, tube])
                rng = np.random.default_rng(37)
                offsets = {}
                for o in cfg['objects'][:2]:
                    offsets[o['prim']] = np.array([rng.uniform(-o['axes'][axis],o['axes'][axis]) if axis in o['axes'] else 0 for axis in 'xyz'])
                    np.testing.assert_allclose(current[o['prim']][0], np.array(positions[o['prim']])+offsets[o['prim']])
                np.testing.assert_allclose(current[tube][0], np.array(positions[tube])+offsets[a])


if __name__=='__main__':unittest.main()
