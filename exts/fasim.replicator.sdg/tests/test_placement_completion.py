import copy
import sys
import unittest
from pathlib import Path

import numpy as np
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fasim.replicator.sdg.placement_completion import PlacementSequenceChecker

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT/'environment/fa-project-usd/Fiveages/2026-11 act test/sdg/completion.yaml'

class PlacementTests(unittest.TestCase):
    def setUp(self):
        self.cfg = yaml.safe_load(CONFIG.read_text())
        self.c = PlacementSequenceChecker(self.cfg)
        self.frame = 0

    def feed(self, target, z, held=None, n=5, yaw=0, bad=None):
        refs = {'source_zone': [0,-.35,0], 'handover_zone': [0,0,0], 'destination_zone': [0,.35,0]}
        for _ in range(n):
            pos = np.array(refs[target])+[0,0,z]
            p = {'frame':self.frame, 'sim_time':self.frame*.05, 'obj/parcel_pos':pos,
                 'obj/parcel_quat':[np.cos(yaw/2),0,0,np.sin(yaw/2)],
                 'joint_names':['right_gripper_joint','left_gripper_joint'],
                 'joint_pos':[.025 if held=='right' else .038, .025 if held=='left' else .038]}
            for name,xyz in refs.items():
                p['obj/'+name+'_pos']=xyz;p['obj/'+name+'_quat']=[1,0,0,0]
            for side in ['right','left']:
                p[side+'_quat']=[0,1,0,0]
                p[side+'_pos']=pos+[0,0,.215 if held==side else .5]
            if bad:bad(p)
            self.assertIsNone(self.c.update(p));self.frame+=1

    def sequence(self):
        self.feed('source_zone',.12,'right')
        self.feed('handover_zone',.025)
        self.feed('handover_zone',.12,'left')
        self.feed('destination_zone',.025,n=10)

    def test_two_alignments_and_lifts_in_order(self):
        self.sequence();v=self.c.finalize();self.assertIsNotNone(v)
        self.assertEqual([s['id'] for s in v['stages']],['right_lift','handover_aligned_released','left_lift'])
        self.assertGreaterEqual(v['consecutive_frames'],8)

    def test_final_alone_cannot_replace_handover(self):
        self.feed('destination_zone',.025,n=30);self.assertIsNone(self.c.finalize())

    def test_transient_final_does_not_latch(self):
        self.sequence();self.feed('source_zone',.025,n=1);self.assertIsNone(self.c.finalize())

    def test_held_over_target_not_released(self):
        self.feed('source_zone',.12,'right');self.feed('handover_zone',.025,'right',n=20)
        self.assertEqual(self.c.phase,1);self.assertIsNone(self.c.finalize())

    def test_receiver_cannot_correct_handover_after_contact(self):
        live = ROOT / 'exts/fasim.replicator.sdg/configs/fiveages_w2/tasks/parcel_relay.yaml'
        self.assertEqual(self.cfg, yaml.safe_load(live.read_text())['done_when'])
        self.feed('source_zone', .12, 'right')
        self.feed('handover_zone', .025, 'left', n=10)
        self.assertEqual(self.c.phase, 1)
        self.feed('handover_zone', .12, 'left')
        self.feed('destination_zone', .025, n=10)
        self.assertIsNone(self.c.finalize())

    def test_cube_yaw_symmetry_and_bad_alignment(self):
        self.sequence();self.feed('destination_zone',.025,n=10,yaw=np.pi/2)
        self.assertIsNotNone(self.c.finalize())
        self.feed('destination_zone',.025,n=10,yaw=np.deg2rad(7))
        self.assertIsNone(self.c.finalize())

    def test_missing_or_nonfinite_final_fields_fail_closed(self):
        for key in ['obj/parcel_quat','joint_pos','obj/destination_zone_pos','left_pos']:
            self.setUp();self.sequence()
            self.feed('destination_zone',.025,n=1,bad=lambda p:p.pop(key))
            self.assertIsNone(self.c.finalize())
        self.sequence();self.feed('destination_zone',.025,n=1,bad=lambda p:p.update({'obj/parcel_pos':[np.nan,0,0]}))
        self.assertIsNone(self.c.finalize())

    def test_height_speed_and_frame_discontinuity(self):
        self.sequence();self.feed('destination_zone',.05,n=10);self.assertIsNone(self.c.finalize())
        self.feed('destination_zone',.025,n=10);self.assertIsNotNone(self.c.finalize())
        self.frame+=2;self.feed('destination_zone',.025,n=1);self.assertIsNone(self.c.finalize())

    def test_alignment_boundary_is_not_motion_arrival_tolerance(self):
        self.sequence()
        self.feed('destination_zone', .025, n=10,
                  bad=lambda p: p.update({'obj/parcel_pos': p['obj/parcel_pos']+[.0031,0,0]}))
        self.assertIsNone(self.c.finalize())
        self.feed('destination_zone', .025, n=10,
                  bad=lambda p: p.update({'obj/parcel_pos': p['obj/parcel_pos']+[.0029,0,0]}))
        self.assertIsNotNone(self.c.finalize())

    def test_global_rigid_transform_preserves_reference_local_result(self):
        def transform(p):
            for key in list(p):
                if not (key.startswith('obj/') or key.startswith(('left_', 'right_'))):
                    continue
                if key.endswith('_pos'):
                    x,y,z=p[key];p[key]=[-y+1, x+2, z+.7]
                elif key.endswith('_quat'):
                    w,x,y,z=p[key];c=2**-.5
                    p[key]=[c*(w-z),c*(x-y),c*(x+y),c*(z+w)]
        for target,z,held,n in [('source_zone',.12,'right',5),
                                ('handover_zone',.025,None,5),
                                ('handover_zone',.12,'left',5),
                                ('destination_zone',.025,None,10)]:
            self.feed(target,z,held,n=n,bad=transform)
        self.assertIsNotNone(self.c.finalize())
        self.assertAlmostEqual(self.c.last_metrics['xy_m'],0)
        self.assertAlmostEqual(self.c.last_metrics['z_m'],.025)

    def test_invalid_config_and_missing_sources(self):
        cfg=copy.deepcopy(self.cfg);cfg['final']['xy_tol_mm']=3
        with self.assertRaises(ValueError):PlacementSequenceChecker(cfg)
        with self.assertRaises(ValueError):self.c.validate_sources({'parcel'}, {'right','left'}, [])
        self.c.validate_sources({'parcel','source_zone','handover_zone','destination_zone'},
                                {'right','left'},['right_gripper_joint','left_gripper_joint'])

if __name__=='__main__':unittest.main()
