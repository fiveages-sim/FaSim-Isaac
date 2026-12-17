# 交付内容与远程分支审查（2026-12-03）

后续已获授权整合 main 并迁移项目，当前状态见 [项目迁移记录](SINOPEC_PROJECT_MIGRATION_20261203.md)。本文保留整合前的审查基线。

本次以 FaSim-Isaac 为主，顺带整理 lerobot_ros2。用户已允许本地提交；没有 push、merge、rebase 或解决远程冲突。ros2_ws 按用户后续要求保持原样。远程结论基于本次 fetch 后的引用，不以本地旧 main 分支为准。

## 1. 本地提交内容

| 仓库 | 提交 | 内容 |
|---|---|---|
| FaSim-Isaac | `85616ad` | emit 缓存内嵌 planning URDF、失效检查及4项测试；资产区域启动选项、驱动安装保护、保留 Zenoh router 复用 |
| FaSim-Isaac | `f7ab751` | 首轮完成检测修复、采集/任务成功分开统计、trim 保留关节指令、诊断与视频后端、命令路由；输出路径可迁移；配套注释/说明与测试 |
| FaSim-Isaac | `c8f3f59` | handbook、Cursor onboarding skill、G1/G1D 运行和数据质量附录、入口文档 |
| FaSim-Isaac | `2c4238e` | 记录已复测的 robots `560990b` 和 fa-project-usd `e084567` 指针；未移动子模块工作区 |
| lerobot_ros2 | `8690d13` | 环境脚本与5项测试、独立训练/推理环境、推理启动失败即停、运行期 FSM 守护、断开资源清理及相关注释 |
| lerobot_ros2 | `906fc70` | 当前部署、SDG 编排接入、训练与推理说明 |

本报告另作审查文档提交。runtime/init 中部分功能是前轮已从 main 整理进工作区的内容，并非本次重新解决合并冲突。驱动安装脚本没有实际执行安装；初始化测试使用 stub，没有重装本机环境。

资产指针固定在昨天实测版本，而不是本次刚 fetch 的最新版本。最新 robots 含舵轮 Graph 接口变化，未经配套更新与复测，不自动追最新。子模块不需要先合 main，但交付必须说明实际 SHA。

## 2. 哪些不交付

| 内容 | 处理 |
|---|---|
| `config/fa_sim.local.conf` | 本机 Isaac 路径、workspace、Newton 和测试数据环境变量；继续忽略，不提交 |
| `tools/sdg-local-test.sh` | 本机 G1D 调试包装；文件保留，新增精确 ignore，不作为部署依赖 |
| 根目录 `log/` | 本机 colcon/调试产物；保留并忽略 |
| `environment/fiveages_env` 工作区指针 `18ec7a5` | 原有差异保留，不混入本次交付；远程 main 也使用它 |
| robots 内 Gen2 的9个未跟踪 Newton/W2 Python脚本 | 不提交、不删除；不属于本次 G1/G1D 主线 |
| robots 内 Gen3 工作区 `39f0ffa` 指针差异 | 保留；不替父模块记录未经本轮验收的嵌套版本 |
| lerobot 的本机环境文件、venv、数据与权重 | 不提交；同事按模板配置，策略另行传输 |
| robot-policy-deployment 两份本地修改 | 本轮只读审查，不提交：physics-view 重附着/清理与 Unitree 手臂观测/连接处理；G1复现仍依赖它们 |
| ros2_ws 全部修改 | 不处理。包括 G1D 碰撞 info、ARX 配置、四足目录、COLCON_IGNORE 和各层子模块指针；不随父仓提交自动交付 |

最后两项意味着：两个父仓提交齐全，不等于整条机器人链路的依赖已经发布。

## 3. 路径可迁移性：已处理与剩余项

已处理：SDG `_default.yaml`、G1/G1D 任务 YAML 不再写开发者 home 或复测目录，`output.dir: null` 随 `FASIM_SDG_DATA` 解析，未设置时使用当前用户 `~/fasim_data`。显式 API 输出覆盖优先，其次任务 YAML、默认 YAML，最后运行时数据根；显式路径展开 `~`。默认配置下初态快照和采集复用同一根目录。CLI 的随机化校验提示改为当前脚本的实际路径。

本机依然保留 `fa_sim.local.conf` 和调试包装中的测试根，历史数据未移动、未覆盖。G1 再测应在终端设置独立 G1 根；不能将历史测试目录固化进公共任务 YAML。两个进程的 runtime/socket 设置仍需一致。

**尚不能保证整个仓库、尤其 G1 资产“拉取即跑”。以下是真实剩余项：**

1. fa-project-usd 的 `Sinopec/2026-10 Test Tube Picking/env/G1/room.usda:45` 仍把行为脚本绑定到 `/home/fiveages/robot-policy-deployment/.../g1_sim_controller.py`。最新开发分支也如此。换机器必须按 handbook 第13节设置脚本绑定；若要完全免手改，需要后续制定项目/策略仓库相对布局或配置注入方案。本轮没有改资产。
2. G1/G1D 的 `ROS/fiveages.usda` 均将 `inputs:rosSetup` 留空，工作空间由本机 run 配置提供；这两份内置运控资产没有写死开发者 workspace。G1/G1D 当前编排 robot.yaml 未发现 `/home/fiveages`。
3. SDG 历史工具 `scripts/gui_record.py`、`scripts/dof_replay.py` 仍有固定扩展根；诊断工具 `rewrite_ee_gripper_actions.py` 有固定历史数据集路径；`test_dof_replay.py` 有本机输出路径。这些不是正式 `sdg.sh` 采训推主线的依赖，尚未做通用工具清理。不要直接将历史诊断脚本交给同事运行。
4. lerobot 的 W2 `robot.yaml`、G1D `tools/ee_traj.sh` / `verify_after_restart.sh` 仍有历史 `/home/fiveages` 默认值；本轮正式 G1D inference/motion 入口不依赖这些辅助脚本。不能由 G1D 通过推断 W2 也已完成路径治理。
5. 文档中历史日志/测试产物的绝对路径是证据位置，不是部署必需路径；相对仓库路径、当前用户 `~`、场景 `/World/...` prim 与文件系统绝对路径应区别对待。

## 4. FaSim 父仓与远程 main

审查起点：本地开发 HEAD `26c5fc8`，远程 `origin/main=d1f9720`；分支独有81个提交、main独有6个提交。main 曾通过 `1a4193a` squash 接收内置运控，因此不能把81个提交全部算作 main 缺失的功能。

| 范围 | 开发分支／本次交付 | 最新 main |
|---|---|---|
| SDG | 完整 `exts/fasim.replicator.sdg`、初始化挂载、采集/回放/处理、G1/G1D适配 | 没有这套扩展；不是移到别的目录 |
| 内部运控 | 已有进程内 ControllerManager；缓存修复本次交付 | 也有内置运控；新增嵌套 EE variant host 搜索，覆盖 Galbot `…/Arms` 等布局 |
| 舵轮节点 | 仍按 `profile=linkhou_s2_v1/taku` 选择内置参数 | `c8ebcc8` 改成 Graph 显式传入轮中心、关节名、转向速率/停车/超时等参数；默认增益也改变 |
| 启动脚本 | 保留 Zenoh 已有 router 复用；资产区功能已在本次交付 | 有资产区选项；无同样的 router 复用处理 |
| skill | G1/G1D SDG交接、已有资产/运控指导 | 最近补了 S1、TRON2、嵌套EE与舵轮参数经验 |
| 资产指针 | 昨天实测 robots `560990b` / project `e084567` | robots `232f180` / project `c9ffd27` / fiveages_env `18ec7a5` / labutopia `34183b2` |

这里真正需要联动的结构调整是 **节点接口 → USD Graph 输入**，不是仅更新文字。新资产已移除旧 profile，老节点配新资产可能无法正确控制底盘。没有为消除差异而覆盖本地可运行版本。

`environment/labutopia-usd`：当前开发分支 `.gitmodules` 已有条目，但 HEAD 没有该 gitlink；main 有对应指针。合并时应保留 main 的完整子模块记录，不能只看 `.gitmodules` 存在。

## 5. 资产子模块 main 和最新开发分支

| 仓库 | 远程 main | 较新分支／本机情况 |
|---|---|---|
| robots | `8c27bb7`，2026-10-19 | `feature/fix-newton=73e7f49`，比main多47个提交；本机固定`560990b`，落后该分支2个提交 |
| fa-project-usd | `6839d47`，2026-09-20 | `feature/sinopec-test-tube-picking=c9ffd27`，比main多28个提交；本机`e084567`，落后1个提交 |
| fiveages_env | `18ec7a5` | 本机同main；旧`feature/newton=1d4931d`较早，不因名字含newton就优先 |
| artvip-usd | `b291ed5` | 本机同main |
| robots / FiveAges Gen1 | `036e43d` | 最新main更新 articulation root 配置 |
| robots / FiveAges Gen2 | `dd89ee0` | 最新main移除旧舵轮profile输入，需与父仓新版节点配套；本机仍`326cede` |
| robots / FiveAges Gen3 | `997f2d1` | 最新main更新 articulation root；本机`39f0ffa`与父模块gitlink有差异，未更新 |
| robots / Galbot | `5856df8` | 最新main squash合入S1；本机`33b995f`。robots最新开发引用的是`2e02a37`，与子仓main SHA不同；已验证该gitlink SHA可从远程fetch，交付仍要按gitlink核对 |
| robots / Ubtech | `c8219fd` | 本机同main |

Galbot 子仓最新 main 与 robots 固定的 `2e02a37` 还有实际文件结构差异，不只是 squash 后 SHA 不同：树比较涉及271个文件，主要为 Galbot G1/One 的组件、Arms、相机和 EE payload 拆分。它与父仓新增嵌套 EE 搜索相呼应；不能单独将嵌套子模块更新到最新 main 就认为与已固定资产等价。

robots 新增的两个提交分别涉及 Galbot S1/舵轮 Graph 配套、Hitbot 夹爪；不是 G1/G1D 修复。project 最新提交主要更新 Galbot S1 引用并保持场景相对路径，同时修改快递分拣场景，未更改 Sinopec G1/G1D。

注意：对 main 和开发分支做树比较时看到 Sinopec 等目录“缺失”，是 main 尚未拥有这些项目，不能理解成对方刚删除了你的功能。

## 6. 项目资产目录里的任务编排

确实存在，且在本机已固定的 project 开发历史里就有，不是昨天才把整个父仓改了布局：

- `Aimbo/2026-04 Bosch German&Poland POC/robot.yaml` 与 `task_configs/`。
- `Fiveages/2026-11 Standard Moving Boxes/robot.yaml` 与 `task_configs/`。
- `Siemens/2026-06 Wind Turbine Blade Detection/robot.yaml` 与 `task_configs/`。

例如标准搬箱项目：

```text
项目目录/
├── robot.yaml                 # extends: fiveages_w2
├── env/W2/default.usda
├── task_configs/carry_crate_gray_04.yaml
└── task_configs/.meta/objects/
```

`robot.yaml` 通过 `robots_root: ${LEROBOT_ROOT}/examples/IsaacSim/robots` 引用共享机器人配置，项目保留场景、物体、任务与 ROS 栈覆盖项。composer 已有 scene robot.yaml 和项目相对路径的读取逻辑。因此这是一种可用的项目配置组织方式，不是必须复制全部机器人配置到资产仓。

**Sinopec 目前尚未采用此布局。** 共享机器人和试管编排仍在 lerobot 的 `examples/IsaacSim/robots/Unitree/G1{D}/`，SDG采集配置在FaSim扩展中；两者用任务映射关联。

当前 `motion_launch.find_workspace()` 只搜索 lerobot 的 `examples/IsaacSim` 和仓库根中的 `robots/*/robot.yaml` / `robots/*/*/robot.yaml`。它不会自动搜索资产项目的根 `robot.yaml`。如果后续迁移 Sinopec，先设计 SDG 任务里的显式 motion workspace/task 配置及路径解析，再迁移 YAML 并验证 `--no-reset`/内置运控语义。本次仅报告差异，不迁移目录、不改接口。

## 7. 其他支持 fiveages 内置运控的资产

依据：主资产声明 `ROS` 的 `fiveages` 选项，并在对应 payload/variant 中发现 `fasim.ros2.nodes.ROS2ControlLaunch`；不是仅搜到公司名。以下是静态配置证据，**没有本轮逐台 Play 验收**。

| 所在仓库/引用 | 机器人 | 关键文件 |
|---|---|---|
| robots `origin/feature/fix-newton` | RobotEra Star1、XbotL | `humanoid/RobotEra/<机型>/payloads/ROS/fiveages.usda` |
| 同上 | Zerith H1 | `humanoid/Zerith/H1/payloads/ROS/fiveages.usda` |
| 同上 | AgileX Piper、Piper_H、Piper_L、Piper_X | `manipulators/AgileX/<机型>/payloads/ROS/fiveages.usda` |
| 同上 | Dobot CR5、UniversalRobots UR5e | `manipulators/<厂商>/<机型>/payloads/ROS/fiveages.usda` |
| 同上 | LimX TRON2B_DACH | 主 `TRON2B_DACH.usda` 的 fiveages variant 内直接定义节点 |
| Gen2 `origin/main` | FiveAges W2/W2R | `W2/FiveAges_W2.usda` 与 `W2/payloads/ROS/fiveages.usda`，Robot variant 区分型号 |
| Galbot `origin/main` | G1、One、S1、Zero | 各型号主资产与 `payloads/ROS/fiveages.usda` |

加上已实测的 Unitree G1/G1D。robots 旧 main 的直接 USDA 没发现同样的 fiveages声明；它的嵌套子模块也必须按当时gitlink判断，不能把子仓最新main能力归给旧父指针。本次未发现 Gen1/Gen3/Ubtech 最新main的 USDA 有同样声明；二进制/其他组合资产不据此断言完全不支持。

## 8. 合入 main 还差什么

使用 `git merge-tree --write-tree --name-only HEAD origin/main` 做预检，未改变index/工作区，未生成merge commit，未处理冲突。返回码1表示确有冲突。

FaSim-Isaac 共8个文件：

- `.cursor/skills/fasim-ros2-control-launch/SKILL.md`：双方独立添加/扩展的说明，需要同时保留G1/G1D与S1/TRON2经验。
- `.gitignore`、`README.md`：SDG、本机文件忽略和main结构说明。
- `config/fa_sim.conf`、`config/fa_sim.local.template.conf`：资产区域设置重复/位置不同，需明确环境覆盖优先级。
- `exts/fasim.ros2.nodes/fasim/ros2/nodes/ogn/python/nodes/OgnROS2ControlLaunch.py`：add/add历史及嵌套EE扫描。
- `init.sh`：保留SDG安装入口。
- `run.sh`：保留Zenoh复用，并保留main启动选项。

lerobot_ros2：仅 `init.sh` 发生文本冲突，主要是独立训练/推理菜单和命令。main=`b641733`；审查起点分支/main独有提交为21/2。main另有资环电子任务和 `roboapi-fasim` gitlink，应保留；本轮没有拉取/新增该可选子模块。

预检会自动推进 robots/project 等gitlink到main对应版本，**不代表语义验证通过**，也没有实际推进本机工作区。需要先决定是否接受新版舵轮参数接口，并配套更新相应资产、嵌套子模块与 skill。

两个父仓有PR价值，但当前不宜直接宣称可合入：

1. 先由负责人确认上述节点/资产接口与项目目录方案，再在集成分支处理冲突。
2. 保留已跑通的G1/G1D链路，至少补一个受main影响的W2或Galbot/舵轮示例回归。
3. 在同事电脑或全新环境验证安装，而不是仅复用本机venv；`setup-infer-env --no-deps` 是兼容方案，尚不是composer完整NumPy2依赖契约。
4. G1行为脚本路径及独立站立仓库修复需要明确交付；G1D运控修复由ros2_ws负责人按实际版本交付。本轮未改这些仓库。
5. 可选历史脚本仍有本机路径，范围应在PR里说明；配置化项目workspace应单独设计，避免混入本轮回归修复。

## 9. 本轮验证范围

FaSim 10项测试、lerobot 5项测试均通过；改动Python AST、shell语法、skill格式、diff空白检查通过。另将两仓**已提交树**分别导出到带空格的临时目录，设置不同HOME、清空PYTHONPATH后再次运行，15项测试全部通过，排除了测试只依赖当前源码绝对路径的情况。

这些是离线/脚本测试，不包含重新安装Isaac、编译ros2_ws、远程最新资产运行或新一轮机器人运动。在线结果沿用12月2日独立记录，不能把本次main比较说成已经完成main集成验收。
