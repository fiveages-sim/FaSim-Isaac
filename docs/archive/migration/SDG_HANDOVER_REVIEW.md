# SDG 交接修订与验证记录（历史快照）

本文保留首次整理时的验证范围；后续在线测试见 G1D/G1 复测附录，当前提交与远程比较见 [交付审查](DELIVERY_AUDIT_20261203.md)。以下“未提交／未在线运行”等描述只对应当时状态。

日期：2026-12-02。所有父仓修改保留在工作区，未暂存、未 commit、未 push。桌面 v0.1 手册保留。

## 本次交付

- [完整手册](../../SDG_HANDBOOK.md)：G1D 主线，保留原 1—9 步，新增批量导出、ACT 80k 与仿真闭环命令；G1 站立单独成章。
- [Cursor skill](../../../.cursor/skills/fasim-sdg-onboarding/SKILL.md)：先只读问诊、确认平台和目标，按验收阶段推进，优先改配置。附环境、接入、采训推、双足四份按需参考。
- lerobot_ros2 的 `docs/TRAINING_AND_INFERENCE.md` 改为与本机 v2／80k 产物对应的现行教程。首页、SETUP、SDG_INTEGRATION、Isaac 示例与相关注释消除旧路径和机型泛化表述。
- 目标飞书文档已由 Markdown 手册替换，revision 108；回读核对 37 个标题与 32 个代码块均与本地一致，服务端无写入警告。原始踩坑记录只作为参考，不改动。写入前后快照在本机 `/tmp/sdg-v2/`。

## 有运行行为变化的代码

| 仓库／文件 | 变化及目的 |
|---|---|
| FaSim `emit_control.py` | 引入 main 的 planning URDF 内嵌缓存及失效检查，避免外部 OCS2 临时 URDF 消失后错误命中缓存；保留损坏缓存重建 |
| FaSim `run.sh`、默认／模板配置 | 引入 main 资产区域选择，保留当前 Zenoh router 复用和 ROS 环境处理；去掉提示用户全局强杀 router 的建议 |
| FaSim `tools/install_nvidia_run.sh` | 保留 main 的已加载驱动模块保护逻辑；只做脚本检查，未安装／卸载驱动 |
| FaSim SDG `scripts/cli.py` | `export-check` 增加视频后端参数，默认 PyAV，与现有训练配置一致；避免本机 TorchCodec ABI 不匹配导致误判 |
| lerobot `init.sh` | 结合 main 的子模块勾选／按检出项安装菜单和分支的独立训练环境；训练环境已存在时不重建；新增 `setup-infer-env` 补齐独立环境本地接口 |

`setup-infer-env` 对本地接口采用 `--no-deps`：ROS 包来自 workspace，composer 的声明仍约束 NumPy 1.x，而参考推理环境为 NumPy 2。当前实际推理 import 通过，但这是兼容方案，不是 composer 全量 NumPy 2 支持。脚本在临时目录使用 stub 验证，未重装本机 venv。

其他 Python 修改集中于注释／docstring／CLI help：不再把 G1D 的“100 步”等经验写成所有机器人必须满足的规则；没有修改插管判据数值、G1/G1D 控制参数或推理动作实现。

## 子模块状态

没有向 main 合并任何子模块分支。只对用户指定的两个资产分支作同分支 fast-forward，没有创建新 commit：

| 子模块 | 原工作区 HEAD | 当前／远端分支最新 HEAD | 更新范围 |
|---|---|---|---|
| robots，`feature/fix-newton` | `8fe446431d41` | `560990b9e4ea` | TRON2 模块资产，无 Unitree 目录变化 |
| fa-project-usd，`feature/sinopec-test-tube-picking` | `7860b4f1e118` | `e0845675c7a2` | 快递分拣项目，无 Sinopec 目录变化 |

父仓 gitlink 尚未暂存或提交。`environment/fiveages_env` 原有指针差异、robots 内 Gen2／Gen3 原有嵌套改动均保留。robot-policy-deployment 的两份未提交修改只读未动，手册明确新电脑 clone main 不会自动得到这些修复。

## 已完成验证

1. 新 skill 格式验证通过；盘点脚本实际运行，输出仓库／版本／本地覆盖／扩展路径。Markdown 本地链接与代码围栏检查通过。
2. 相关 shell `bash -n`、改动 Python AST 解析、两个父仓 `git diff --check` 通过；资产区 none／china／us 的环境行为检查通过，未启动仿真。
3. 新增 4 项缓存回归通过：外部 URDF 删除后命中仍有效、内嵌 URDF 缺失拒绝命中、缺源文件不发布半成品、残缺目标重建。
4. 新增 5 项环境脚本回归通过：复用已有训练 venv、推理安装只指向独立环境、缺环境不安装、缺项目不部分安装、非 uv 后端拒绝。测试目录包含空格；uv／python 安装动作使用 stub，没有改本机依赖。
5. G1/G1D `motion --check` 均通过；两个 xacro 展开均包含 `IsaacSimSystem` 和正确 articulation prim。
6. source ROS／ros2_ws 后，实际训练环境成功导入 NumPy 2.2.6、Torch 2.7.1、rclpy、ROS robot/camera 插件及 composer；推理入口 help 正常。
7. 手册训练参数由本机 LeRobot 0.5.1 的 Draccus parser 解析，steps、batch、workers、seed、保存周期、ACT chunk／优化器参数与已有 80k train_config 一致。未启动训练。
8. 官方 LeRobotDataset 加载 G1D v2，首／中／末图像读取全部通过；83,420 帧、131 episodes。抽查前 2,000 帧，action 16 维，四元数模长为 1，夹爪在 0／1 范围，左右闭合帧分别 346／360。
9. 两个子模块当前 HEAD 与刚 fetch 的对应分支相同；快进内容未触及 G1/G1D 资产或 Sinopec 场景。

可重复运行的新增检查：

```bash
cd ~/FaSim-Isaac
python3 -m unittest discover -s tests -p test_emit_control_cache.py -v
cd ~/lerobot_ros2
python3 -m unittest discover -s tests -p test_init_sdg_env.py -v
```

离线日志、环境盘点和训练命令检查材料在 `/tmp/sdg-v2/`。Git 工作区中的本报告与测试文件可随父仓交接；临时目录不是永久存储。

## 发现但没有掩盖的问题

- 本机 TorchCodec 与 Torch 2.7.1 不兼容，最初数据抽查失败；使用与训练一致的 PyAV 后通过。本次没有升级 Torch／TorchCodec。
- source ros2_ws 时仍提示 `dexcap_ros2_control/local_setup.bash` 缺失。当前 G1/G1D xacro 与所需 import 能继续完成；该 install 残留应由工作空间维护者检查并按需重建，未直接删除或补造文件。
- 站立仓库的本地修复、历史 editable LeRobot、两层配置中的 workspace 差异，都会影响新机复现。文档分别列出，不把“目录存在”当作验收。
- 未重新启动 Isaac、未执行机器人运动、未采新数据、未重训 80k、未重跑在线闭环。新增代码仍需 G1D 一轮完整编排／小批量采集和 G1 站立联调验收；离线通过不能替代它们。

## 父仓合入 main 的判断

两个父仓都有明确合入价值，可准备 Draft PR；当前不应直接判为“可以无冲突合并”。

FaSim 对已 fetch 的 main 为 main 独有 3／分支独有 81 个提交；lerobot 为 2／21。FaSim main 已 squash 接收部分内置控制内容，所以提交数不等于全部新增功能。两仓已分叉，不能 fast-forward 父仓；本次没有更改父仓 HEAD 或创建 merge commit。

本次优先吸收 main 的缓存修复、资产区选项、驱动安装保护、子模块安装菜单，并保留开发分支的新采集与训练环境。FaSim 的 init 已包含 main 的共同逻辑及额外 SDG 安装，无需用 main 覆盖。真正做集成分支时仍需处理历史文本冲突、核对 gitlink；本地吸收功能不会自动消除 Git 的分叉历史。

正式请求合入前还需：

- 在新 checkout 按手册安装一次，尤其验证训练／推理环境的依赖声明兼容方案。
- G1D 验收 A—D，G1 站立／编排／小批量采集，以及至少一个原有非 Unitree 示例的兼容验证。
- 保留 main 新增的 `roboapi-fasim` gitlink；本分支只是兼容其动态目录菜单，没有擅自添加／拉取该可选子模块。
- 通用推理 bringup 仍包含双臂／锁底盘假设，成功判据和异名任务映射也有特定实现。PR 应清楚说明支持范围，不把示例成功宣传成任意机器人零代码适配。

建议按“环境与部署文档”“SDG 平台”“任务配置及推理”分组评审。子模块保持指定开发分支，不以先合入 main 作为此次交接前提。
