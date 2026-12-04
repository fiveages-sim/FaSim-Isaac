"""Interactive batch and CLI schema-driven menus."""
import argparse
import datetime
import json
import os
from pathlib import Path


def choose(menu, robot, task, state):
    from fasim.replicator.sdg import batches
    base = menu.runtime.data_root() / robot / task
    existing = sorted(base.glob('*/batch.json'), reverse=True)
    options = [('new', '新建批次（独立参数和数据目录）')]
    options += [(str(p.parent), p.parent.name) for p in existing]
    remembered = state.get('batch')
    if remembered and remembered not in [value for value, _ in options]:
        try:
            meta = json.loads((Path(remembered) / 'batch.json').read_text())
            if meta['robot'] == robot and meta['task'] == task:
                options.append((remembered, f'上次批次（其他数据根）: {remembered}'))
        except (OSError, ValueError, KeyError):
            pass
    if any(base.glob('run_*/session.json')):
        options += [('legacy', '导入前的散落会话（本机兼容）')]
    selected = menu.pick('选择采集批次', options)
    os.environ.pop('FASIM_SDG_BATCH', None)
    if selected == 'legacy':
        state.pop('batch', None)
        return
    if selected == 'new':
        root = Path(menu.ask('统一数据根目录（仅本批次，不改变 Isaac socket）', str(menu.runtime.data_root()))).expanduser().resolve()
        name = menu.ask('批次名（如 20261203_baseline_2eps）', datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
        cfg = menu.load_task_config(robot, task)
        presets = dict(cfg.capture_presets or {})
        preset_name = menu.pick('采集预设', [(k, f"{k}: {v.get('desc', '')}") for k,v in presets.items()] + [('manual', '使用任务相机配置，自定采样间隔')])
        preset = presets.get(preset_name, {})
        every = preset.get('every') or (max(1, round(cfg.physics_hz / float(preset['target_fps']))) if cfg.physics_hz and preset.get('target_fps') else 10)
        settings = dict(preset=preset_name, capture=preset,
                        every=menu.prompt_positive_int('每 N 个物理步采一帧', int(every)),
                        rounds=menu.prompt_positive_int('默认采集轮数', 2),
                        camera=str(preset.get('camera') or 'all'))
        dest = batches.create(root, robot, task, name, settings, menu.CONFIG_ROOT)
        selected = str(dest)
    os.environ['FASIM_SDG_BATCH'] = selected
    batches.active(robot, task)
    state['batch'] = selected
    state.pop('last_session', None)
    menu.save_state(state)
    menu._log(f'当前批次: {selected}\n  raw=原始帧，npz=处理结果，lerobot=训练数据集')


def command_parsers():
    import cli
    import camera_shots
    from fasim.replicator.sdg import __main__ as offline
    parser = cli.build_parser()
    commands = dict(next(a for a in parser._actions if isinstance(a, argparse._SubParsersAction)).choices)
    layer = next(a for a in offline.build_parser()._actions if isinstance(a, argparse._SubParsersAction)).choices
    commands.update({k: layer[k] for k in ('describe', 'record', 'render')})
    commands['shots'] = camera_shots.build_parser()
    return commands


def advanced(menu, robot, task, state):
    commands = command_parsers()
    command = menu.pick('全部命令（按实际 CLI 参数生成；执行前确认）', [(k, f'{k}: {p.description or p.prog}') for k,p in commands.items()], allow_back=True)
    if command == menu.BACK:
        return
    selected = commands[command]
    argv = [command]
    for a in selected._actions:
        if isinstance(a, argparse._HelpAction):
            continue
        default = {'robot': robot}.get(a.dest, a.default)
        if a.dest == 'task' and command != 'export':
            default = task
        if a.nargs == 0:
            if menu.ask_yes(f'{a.option_strings[0]} — {a.help}（启用此开关）', False):
                argv.append(a.option_strings[0])
            continue
        label = f'{a.dest} — {a.help or ""}'
        if a.choices:
            label += f' 可选: {list(a.choices)}'
        value = menu.ask(label, '' if default is None or default == argparse.SUPPRESS else str(default))
        if not value:
            if not a.option_strings or a.required:
                menu._log('缺少必填参数，已取消')
                return
            continue
        if a.option_strings:
            argv.append(a.option_strings[0])
        if a.nargs in ('+', '*'):
            import shlex
            argv.extend(shlex.split(value))
        else:
            argv.append(value)
    try:
        selected.parse_args(argv[1:])
    except SystemExit:
        menu._log('参数无效，未执行')
        return
    import shlex
    menu._log(shlex.join([str(menu.SDG_SH)] + argv))
    if menu.ask_yes('执行以上命令（请核对输出路径及覆盖/删除选项）', False):
        menu.run([str(menu.SDG_SH)] + argv)


def paths(menu, robot, task, state):
    args = [str(menu.SDG_SH), 'configure']
    for flag, env, default in [('data-root','FASIM_SDG_DATA',str(menu.runtime.data_root())), ('runtime-dir','FASIM_SDG_RUNTIME',str(menu.runtime.runtime_dir())), ('lerobot-repo','LEROBOT_ROS2_DIR',str(Path.home()/'lerobot_ros2'))]:
        value = menu.ask(flag, os.environ.get(env, default))
        args += ['--'+flag, value]
    if menu.ask_yes('保存供下次启动使用？当前菜单及 Isaac 需重新启动', True):
        menu.run(args)


def manage(menu, robot, task, state):
    from fasim.replicator.sdg import batches
    root=batches.active(robot,task)
    if root is None:
        menu._log('请先选择批次')
        return
    operation=menu.pick('批量工具',[(x,x) for x in ('pack','trim','info','shots','diag','fk','bench','清理已导出原始数据','删除选中会话','删除整个批次')],allow_back=True)
    if operation == menu.BACK:return
    sessions=menu.runtime.list_sessions(robot=robot,task=task,search_root=root/'raw',limit=100000)
    if not sessions:
        menu._log('当前批次没有会话')
        if operation != '删除整个批次':return
    if operation.startswith('删除') or operation == '清理已导出原始数据':
        # A live socket with no trustworthy reply is not safe to delete around.
        if menu.runtime.socket_path().exists():
            st=menu._request({'cmd':'status'})
            if not st.get('ok') or st.get('armed') or st.get('capturing') or st.get('status') == 'capturing':
                menu._log('运行状态无法确认或正在采集，先停止采集再删除')
                return
        if any(x.get('incomplete') for x in sessions):
            menu._log('批次含 capturing 会话，先处理采集中断状态')
            return
    if operation == '删除整个批次':
        menu._log(f'永久删除 {root}，包括 raw、npz、lerobot；不可恢复')
        if menu.ask('输入 DELETE '+root.name) != 'DELETE '+root.name:return
        import shutil
        shutil.rmtree(root)
        os.environ.pop('FASIM_SDG_BATCH',None)
        state.pop('batch',None)
        menu.save_state(state)
        menu.menu_batch(robot,task,state)
        return
    scope=menu.pick('处理范围',[('all','当前批次全部'),('select','多选会话')],allow_back=True)
    if scope == menu.BACK:return
    names=[s['name'] for s in sessions]
    if scope=='select':
        names=menu.pick_multi('选择会话',[(s['name'],f"{s['name']} {s['frames']}帧") for s in sessions],default=[],allow_empty=True)
    if not names:return
    menu._log(f'{operation}: '+', '.join(names))
    if operation == '清理已导出原始数据':
        datasets = sorted(p.parent.parent for p in (root/'lerobot').glob('*/meta/sdg_sources.json'))
        if not datasets:
            menu._log('没有带来源清单的 LeRobot 数据集，请使用新版 export 导出后再清理。')
            return
        dataset = menu.pick('选择保留的数据集', [(str(p), p.name) for p in datasets], allow_back=True)
        if dataset == menu.BACK:return
        # The command verifies before asking for the irreversible final step.
        menu.run([str(menu.SDG_SH), 'raw-clean', '--batch', str(root), '--dataset', str(dataset),
                  '--runs', *names, '--apply'])
        return
    if operation=='删除选中会话':
        menu._log('删除 raw 和对应 npz；已导出的 LeRobot 不改动，需重新导出新数据集排除这些轨迹。')
        if menu.ask('输入 DELETE 确认永久删除')=='DELETE':batches.delete_sessions(root,names)
        return
    if not menu.ask_yes('开始批量处理',True):return
    results=[]
    for name in names:
        path=root/'raw'/name
        meta=json.loads((path/'session.json').read_text())
        if operation in ('pack','trim') and meta.get('frames_pruned'):
            results.append({'run':name,'exit':None,'error':'原始帧已稀疏裁剪，禁止覆盖历史产物'})
            continue
        if meta.get('status') == 'capturing':
            results.append({'run':name,'exit':None,'error':'会话仍在采集'})
            continue
        args=[operation,str(path)]
        if operation=='pack':args+=['--robot',robot,'--yes']
        elif operation=='trim':args+=['--write','--yes']
        elif operation in ('diag','fk'):
            if not (path/'episode.npz').is_file():
                results.append({'run':name,'exit':None,'error':'先 pack'});continue
            args=[operation,str(path/'episode.npz')]
        results.append({'run':name,'exit':menu.run([str(menu.SDG_SH)]+args)})
    import datetime
    report=root/('tools_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
    report.write_text(json.dumps({'tool':operation,'results':results},ensure_ascii=False,indent=2))
    menu._log(f'处理结果: {results}\n报告: {report}')
