import argparse
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import pytest

EXT = Path(__file__).resolve().parents[1] / 'exts/fasim.replicator.sdg'
sys.path[:0] = [str(EXT), str(EXT/'scripts')]
from fasim.replicator.sdg import batches, runtime
import batch_menu


@pytest.fixture
def batch(tmp_path, monkeypatch):
    configs = tmp_path/'configs'
    (configs/'robot/tasks').mkdir(parents=True)
    (configs/'robot/robot.yaml').write_text('name: robot\n')
    (configs/'robot/tasks/task.yaml').write_text('motion: {}\n')
    root = batches.create(tmp_path/'data', 'robot', 'task', '批次_01', {'every':10}, configs)
    monkeypatch.setenv('FASIM_SDG_BATCH', str(root))
    return root


def test_batch_isolation_and_context_guard(batch):
    assert runtime.next_run_dir('robot','task') == batch/'raw/run_001'
    with pytest.raises(ValueError):
        runtime.next_run_dir('other', 'task')
    with pytest.raises(ValueError):
        batches.create(batch, 'robot', 'task', '../escape', {}, batch)


def test_organize_keeps_raw_and_legacy_readers(batch):
    session = batch/'raw/run_001'
    (session/'frames').mkdir(parents=True)
    (session/'frames/000.npz').write_bytes(b'raw')
    (session/'episode.npz').write_bytes(b'processed')
    (session/'session.json').write_text(json.dumps(dict(robot_key='robot',task_key='task', frames_saved=1)))
    batches.organize()
    assert (session/'episode.npz').is_symlink()
    assert (batch/'npz/run_001/episode.npz').read_bytes() == b'processed'
    assert (session/'frames/000.npz').read_bytes() == b'raw'
    batches.organize()
    found = runtime.list_sessions(robot='robot',task='task',with_episode_only=True,search_root=batch/'raw')
    assert len(found) == 1
    assert runtime.next_run_dir('robot','task').name == 'run_002'


def test_export_never_reuses_existing_dataset(batch):
    first = batches.export_root('dataset')
    first.mkdir()
    assert batches.export_root('dataset') == batch/'lerobot/dataset_2'


def test_all_data_commands_have_interactive_schema():
    commands = batch_menu.command_parsers()
    expected = {'capture','auto','motion','randomize','randomize-check','status','stop','doctor','list','pack','trim','export','export-check','bench','info','live','live-status','live-stop','live-pause','live-resume','preview','fk','diag','fk-diag','describe','record','render','shots'}
    assert expected <= commands.keys()
    for p in commands.values():
        for a in p._actions:
            assert a.nargs in (None, 0, '?', '+', '*'), (p.prog, a)


def test_interactive_diagnostic_dispatch(monkeypatch):
    calls=[]
    answers=iter(['/tmp/test dataset', '', '', 'pyav'])
    menu=SimpleNamespace(BACK='back', SDG_SH='sdg.sh',
        pick=lambda *a,**k: 'export-check',
        ask=lambda *a,**k: next(answers),
        ask_yes=lambda *a,**k: True,
        _log=lambda *a: None, run=lambda args: calls.append(args))
    batch_menu.advanced(menu, 'robot', 'task', {})
    assert calls == [['sdg.sh','export-check','/tmp/test dataset','--video-backend','pyav']]


def test_auto_capture_uses_batch_preset(batch, monkeypatch):
    from fasim.replicator.sdg import auto_collect
    meta=json.loads((batch/'batch.json').read_text())
    meta['settings']['capture']={'what':['camera','joint'], 'depth':False, 'width':320, 'height':240}
    (batch/'batch.json').write_text(json.dumps(meta))
    requests=[]
    def request(payload, **kwargs):
        requests.append(payload)
        return {'ok':True, 'out':payload['out_dir']}
    monkeypatch.setattr(auto_collect, '_request', request)
    ok, path=auto_collect.start_capture('robot','task',str(batch/'raw/run_001'),every=20,camera='head')
    assert ok
    assert requests[0]['depth'] is False
    assert requests[0]['width'] == 320
    assert requests[0]['record_ee'] is False
    assert requests[0]['record_joints'] is True
    assert requests[0]['every'] == 20


def test_legacy_sessions_remain_visible(tmp_path, monkeypatch):
    monkeypatch.delenv('FASIM_SDG_BATCH', raising=False)
    monkeypatch.setenv('FASIM_SDG_DATA',str(tmp_path))
    old=tmp_path/'robot/task/run_017'
    old.mkdir(parents=True)
    (old/'session.json').write_text('{"robot_key":"robot","task_key":"task","frames_saved":3}')
    assert runtime.list_sessions(robot='robot',task='task')[0]['path'] == old
    assert runtime.next_run_dir('robot','task') == tmp_path/'robot/task/run_018'
    assert (old/'session.json').exists()


def test_delete_highest_run_does_not_reuse_number(batch):
    for number in (1,2,3):
        p=batch/'raw'/f'run_{number:03d}'
        p.mkdir();(p/'session.json').write_text('{"status":"written"}')
    processed=batch/'npz/run_003';processed.mkdir();(processed/'episode.npz').write_bytes(b'test')
    batches.delete_sessions(batch,['run_003'])
    assert runtime.next_run_dir('robot','task').name=='run_004'
    assert not processed.exists()
    batches.delete_sessions(batch,['run_001','run_002'])
    assert runtime.next_run_dir('robot','task').name=='run_004'


def test_delete_rejects_capturing_and_path_escape(batch):
    p=batch/'raw/run_001';p.mkdir();(p/'session.json').write_text('{"status":"capturing"}')
    with pytest.raises(ValueError):batches.delete_sessions(batch,['run_001'])
    with pytest.raises(ValueError):batches.delete_sessions(batch,['../lerobot'])
    assert p.exists()


def test_bulk_pack_dispatch(batch):
    calls=[]
    for name in ('run_001','run_002'):
        p=batch/'raw'/name;p.mkdir();(p/'session.json').write_text('{"status":"written"}')
    choices=iter(['pack','all'])
    menu=SimpleNamespace(BACK='back',SDG_SH='sdg.sh',
      runtime=SimpleNamespace(list_sessions=lambda **kw:[{'name':'run_001'},{'name':'run_002'}]),
      pick=lambda *a,**kw:next(choices),ask_yes=lambda *a:True,_log=lambda *a:None,
      run=lambda args:calls.append(args) or 0)
    batch_menu.manage(menu,'robot','task',{})
    assert len(calls)==2
    assert all(c[-3:]==['--robot','robot','--yes'] for c in calls)
