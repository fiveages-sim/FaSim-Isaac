import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'exts/fasim.replicator.sdg'))
from fasim.replicator.sdg import archive, runtime, auto_collect


@pytest.fixture
def batch(tmp_path, monkeypatch):
    root = tmp_path/'batch'
    root.mkdir()
    (root/'batch.json').write_text('{}')
    for part in ('raw', 'npz', 'lerobot', 'archive_checks'):
        (root/part).mkdir()
    for name in ('run_001', 'run_002'):
        raw = root/'raw'/name
        raw.mkdir(); (raw/'session.json').write_text('{"status":"written"}')
        (raw/'frames').mkdir(); (raw/'frames/frame_000000.npz').write_bytes(b'image and joint data')
        (root/'npz'/name).mkdir(); (root/'npz'/name/'episode.npz').write_bytes(b'packed')
        (raw/'episode.npz').symlink_to('../../npz/'+name+'/episode.npz')
    dataset = root/'lerobot/dataset'
    (dataset/'meta').mkdir(parents=True)
    (dataset/'meta/info.json').write_text('{}')
    (dataset/'data.parquet').write_bytes(b'validated exported data')
    archive.record_export([root/'raw'/n for n in ('run_001','run_002')], dataset, 'absolute')
    monkeypatch.setattr(runtime, 'socket_path', lambda: tmp_path/'absent.sock')
    return root, dataset


def make_plan(root, dataset, names=('run_001', 'run_002')):
    # Reader validation is exercised with real LeRobot data in integration;
    # these tests isolate deletion guards from optional training dependencies.
    files = archive.inventory(root, [root/p/n for p in ('raw','npz') for n in names], allow_npz_links=True)
    plan = dict(version=1, root=str(root), dataset=str(dataset.relative_to(root)),
                selected=list(names), verified_sources=list(names), source_files=files,
                dataset_files=archive.inventory(root, [dataset]), verification={'ok':True},
                receipt='archive_checks/test.json')
    (root/plan['receipt']).write_text(json.dumps(plan))
    return plan


def test_cleanup_preserves_dataset_provenance_and_run_high_water(batch, monkeypatch):
    root, dataset = batch
    plan = make_plan(root, dataset)
    before = archive.inventory(root, [dataset])
    result = archive.apply(plan)
    assert result['status']=='complete'
    assert not list((root/'raw').iterdir()) and not list((root/'npz').iterdir())
    assert archive.inventory(root, [dataset]) == before
    assert (root/'.run_high_water').read_text() == '2'
    assert len(list((root/'archive_records').glob('*/run_*/session.json'))) == 2
    monkeypatch.setenv('FASIM_SDG_BATCH', str(root))
    (root/'batch.json').write_text('{"robot":"custom", "task":"custom"}')
    assert runtime.next_run_dir('custom','custom').name == 'run_003'


@pytest.mark.parametrize('change', ['dataset', 'raw', 'added', 'missing', 'unverified'])
def test_changed_data_or_unverified_selection_never_deletes_any_run(batch, change):
    root, dataset = batch
    plan = make_plan(root, dataset)
    if change == 'dataset': (dataset/'data.parquet').write_bytes(b'changed')
    elif change == 'raw': (root/'raw/run_002/frames/frame_000000.npz').write_bytes(b'changed')
    elif change == 'added': (root/'raw/run_002/new.bin').write_bytes(b'new')
    elif change == 'missing': (root/'raw/run_002/frames/frame_000000.npz').unlink()
    else:
        receipt=json.loads((root/plan['receipt']).read_text());receipt['verified_sources']=['run_001']
        (root/plan['receipt']).write_text(json.dumps(receipt))
    with pytest.raises(ValueError):archive.apply(plan)
    assert (root/'raw/run_001/session.json').exists()
    assert (root/'raw/run_002/session.json').exists()


def test_real_armed_status_blocks_cleanup(batch, monkeypatch, tmp_path):
    root, dataset = batch
    plan = make_plan(root, dataset)
    socket = tmp_path/'capture.sock';socket.touch()
    monkeypatch.setattr(runtime, 'socket_path', lambda: socket)
    monkeypatch.setattr(auto_collect, '_request', lambda *a, **kw: {'ok':True,'armed':True})
    with pytest.raises(ValueError, match='正在采集'):archive.apply(plan)
    assert (root/'raw/run_001').exists()


def test_capture_marker_and_unknown_socket_state_block_cleanup(batch, monkeypatch, tmp_path):
    root, dataset = batch
    (root/'raw/run_002/session.json').write_text('{"status":"capturing"}')
    with pytest.raises(ValueError, match='capturing'):archive.assert_idle(root)
    socket=tmp_path/'capture.sock';socket.touch()
    monkeypatch.setattr(runtime,'socket_path',lambda:socket)
    monkeypatch.setattr(auto_collect,'_request',lambda *a,**kw:{'ok':False})
    with pytest.raises(ValueError,match='状态不明'):archive.assert_idle(root)


def test_paths_and_symlink_escape_are_rejected(batch, tmp_path):
    root,dataset=batch
    with pytest.raises(ValueError):archive._batch_paths(root,['../run_001'])
    with pytest.raises(ValueError):archive._dataset(root,tmp_path/'elsewhere')
    outside=tmp_path/'outside.npz';outside.write_bytes(b'do not delete')
    target=root/'npz/run_001/episode.npz';target.unlink();target.symlink_to(outside)
    with pytest.raises(ValueError):archive.inventory(root,[root/'npz/run_001'],allow_npz_links=True)
    assert outside.read_bytes()==b'do not delete'


def test_missing_manifest_is_not_treated_as_verified_export(batch):
    root,dataset=batch
    (dataset/archive.SOURCE_MANIFEST).unlink()
    with pytest.raises(ValueError,match='来源清单'):
        archive.prepare(root,['run_001'],dataset)


def test_batch_menu_routes_cleanup_through_verified_command(batch, monkeypatch):
    from types import SimpleNamespace
    import importlib.util
    root,dataset=batch
    (root/'batch.json').write_text('{"robot":"custom", "task":"task"}')
    for path in (root/'raw').glob('*/session.json'):
        path.write_text('{"robot_key":"custom", "task_key":"task", "frames_saved":1}')
    monkeypatch.setenv('FASIM_SDG_BATCH',str(root))
    script=Path(__file__).resolve().parents[1]/'exts/fasim.replicator.sdg/scripts/batch_menu.py'
    spec=importlib.util.spec_from_file_location('archive_batch_menu',script)
    menu_module=importlib.util.module_from_spec(spec);spec.loader.exec_module(menu_module)
    answers=iter(['清理已导出原始数据','all',str(dataset)])
    calls=[]
    menu=SimpleNamespace(BACK='back',runtime=runtime,pick=lambda *a,**kw:next(answers),
                         _log=lambda *a:None,run=lambda args:calls.append(args),SDG_SH='sdg.sh')
    menu_module.manage(menu,'custom','task',{})
    assert calls[0][:2]==['sdg.sh','raw-clean']
    assert '--apply' in calls[0] and '--yes' not in calls[0]
    assert all(n in calls[0] for n in ('run_001','run_002'))
    assert (root/'raw/run_001').exists()  # Menu only delegates; command performs checks/confirmation.
