"""Run in .venv-train (PyArrow + LeRobot); ordinary SDG pytest may skip it."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'exts/fasim.replicator.sdg'))
from fasim.replicator.sdg.derive_lerobot import derive


@unittest.skipUnless(importlib.util.find_spec('pyarrow') and importlib.util.find_spec('lerobot'), 'training dependencies required')
class DeriveTest(unittest.TestCase):
    def test_versioning_stats_and_source_immutability(self):
        import pyarrow as pa
        import pyarrow.parquet as pq
        from lerobot.datasets.compute_stats import get_feature_stats
        with tempfile.TemporaryDirectory() as directory:
            source=Path(directory)/'source';dest=Path(directory)/'derived'
            for d in ('data/chunk-000','meta/episodes/chunk-000','videos/camera'):
                (source/d).mkdir(parents=True)
            n=10000
            actions=np.tile([0,0,0,1,.66],(n,1)).astype(np.float32)
            actions[100:5000,3]=-1
            ep=np.repeat([0,1],n//2)
            pq.write_table(pa.table({'index':range(n),'episode_index':ep,'action':actions.tolist(),
                                     'timestamp':np.arange(n)/20}),source/'data/chunk-000/file-000.parquet')
            names=['tool.quat.'+x for x in 'xyzw']+['gripper']
            info={'codebase_version':'v3.0','total_frames':n,'total_episodes':2,
                  'features':{'action':{'names':names}}}
            (source/'meta/info.json').write_text(json.dumps(info))
            old={k:v.tolist() for k,v in get_feature_stats(actions.astype(float),0,False).items()}
            (source/'meta/stats.json').write_text(json.dumps({'action':old,'unchanged':{'mean':[7]}}))
            rows=[]
            for e in range(2):
                stats=get_feature_stats(actions[ep==e].astype(float),0,False)
                rows.append({'episode_index':e,**{'stats/action/'+k:v.tolist() for k,v in stats.items()}})
            pq.write_table(pa.Table.from_pylist(rows),source/'meta/episodes/chunk-000/file-000.parquet')
            (source/'videos/camera/file-000.mp4').write_bytes(b'byte-copy-test')
            (source/'QA_ACCEPTED.json').write_text('{}')
            before={f.relative_to(source):f.read_bytes() for f in source.rglob('*') if f.is_file()}
            cfg={'schema_version':1,'quaternions':{'mode':'continuous','initial':'largest_component_positive'}}
            result=derive(source,dest,cfg)
            new=np.array(pq.read_table(dest/'data/chunk-000/file-000.parquet')['action'].to_pylist())
            self.assertTrue(np.array_equal(new[:,4],actions[:,4]))
            self.assertTrue(np.all(new[:,3]==1))
            stats=json.loads((dest/'meta/stats.json').read_text())
            self.assertTrue(np.allclose(stats['action']['mean'],new.mean(0),atol=1e-10))
            self.assertTrue(np.allclose(stats['action']['std'],new.std(0),atol=1e-7))
            self.assertEqual(stats['unchanged'],{'mean':[7]})
            self.assertEqual(result['changed_action_rows'],4900)
            self.assertFalse((dest/'QA_ACCEPTED.json').exists())
            self.assertEqual((dest/'videos/camera/file-000.mp4').read_bytes(),b'byte-copy-test')
            self.assertEqual(before,{f.relative_to(source):f.read_bytes() for f in source.rglob('*') if f.is_file()})
            with self.assertRaises(ValueError):derive(source,dest,cfg)
            with self.assertRaises(ValueError):derive(source,source/'nested',cfg)
            with self.assertRaises(ValueError):derive(source,Path(directory)/'bad',{'schema_version':1})
            (source/'QA_REJECTED.json').write_text('{}')
            with self.assertRaises(ValueError):derive(source,Path(directory)/'rejected',cfg)
            self.assertFalse((Path(directory)/'rejected').exists())


if __name__=='__main__':unittest.main()
