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
    options += [('legacy', '查看旧数据 / 不启用批次')]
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
