# SDG 数据平台部署与交接手册

**维护基线 2026-12-18** · [文档目录](README.md) · [接入 Skill](../.agents/skills/fasim-sdg-onboarding/SKILL.md) · [合入主线前的回归记录](archive/SDG_REGRESSION_20261217.md)

首次部署按第 1、2 节准备资产、Isaac 和编排环境。已有环境先做第 0 节盘点。只验证现成任务时，跳过新机型配置，依次做第 5、8、9 节。双足 G1 在第一次 Play 前先读第 13 节。

以下为已有环境的验证记录。新项目先读第 7 节，确认当前编排版本和 SDG 工作区支持范围。

| 任务 | 已有验证记录 | 仍需单独验收 |
|---|---|---|
| G1D 试管 | 内置运控、编排、随机化采集。已有 ACT 闭环历史记录 | 更新模型、相机或控制器后的策略表现 |
| G1 试管 | 独立站立策略、上肢编排、随机化采集 | 站立扰动下的重复成功率、策略闭环 |
| W2 接力 | 内置全身运控、双阶段放置、随机化采集。旧装配有 110 回合导出及 80k 训练记录 | 新装配下的历史策略兼容性和完整在线成功率 |

只需部署插件时，在已有 Isaac 安装的 FaSim 根目录执行下列命令。重启后按第 2.2 节切换 PhysX，使用 `sdg.sh doctor` 检查运行情况。

```bash
./init.sh --install-sdg
./init.sh --check-sdg
```

## 阅读索引

| 你要做什么 | 查哪一节 |
|---|---|
| 新电脑部署／已有环境问诊 | 0—2 |
| 新对话通过 skill 接入已有新场景 | 0.1，按配置工作流推进 |
| 新机器人资产、description、内部运控 | 3—5 |
| 注册 SDG 任务、选择机器人／任务／批次 | 6 |
| 项目编排、Judge 验证与 SDG 一键启动 | 7—8 |
| 手动采集、一键采集、随机化、质检和回放 | 9 |
| 批量处理、删除 run／批次 | 9.4 |
| 导出与检查 LeRobot 数据 | 10 |
| ACT 训练与仿真推理 | 11—12（独立入口，不在 SDG 菜单内） |
| 双足站立与控制权 | 13 |
| 故障、历史实测、待开发方案 | 14 与[历史索引](archive/README.md) |

环境已经通过 skill 验收后，日常从第 6 节的菜单入口开始；不需要每次重跑安装、编译或全部排查命令。各节“交互操作”与原有命令并列，菜单按名称查找，不依赖可能变化的序号。当前运行继续使用 FK 指令标签；控制器内部 EE 记录方案已撤回归档。G1 世界系持续补偿未实现，可选分段反馈插入已落地。

## 0. 先确定目标和当前状态

接手时先回答三个问题：当前是轮式、固定基座还是双足机器人？已有哪一步能运行？这次目标是检查环境、接入数采、批量采集，还是训练后仿真推理？目标已经明确时不重复询问。

四条链路各自排查：

- **控制**：Viser／motion-generation／策略 → ROS 接口 → Isaac 内部 controller manager → 仿真关节。
- **编排**：SDG 启动本地 motion-generation 进程；编排通过 ROS 获取物体状态、TF 并发送控制目标。
- **采集**：Isaac 内部 Replicator、关节和刚体状态 → SDG 原始帧 → 打包／质检 → LeRobot 数据集。当前主线不是用 ROS 图像话题录训练数据。
- **推理**：LeRobot 策略读取 ROS 相机与机器人状态，再通过运控执行动作。因此“SDG 采图正常”不代表推理相机话题正常。

以下命令默认 Bash，仓库位于当前用户家目录。路径含空格必须加引号。不要把示例机器的 `/home/fiveages` 路径直接复制到新电脑。

先在 FaSim 根目录做只读盘点：

```bash
python3 .agents/skills/fasim-sdg-onboarding/scripts/inspect_env.py \
  --fasim "$HOME/FaSim-Isaac" --lerobot "$HOME/lerobot_ros2" \
  --ros-ws "$HOME/ros2_ws" --isaacsim "$HOME/isaacsim"
```

此命令不安装、不切分支、不启动机器人。静态文件齐全后，还要完成后面的运行验收。

### 0.1 在新对话中接入自己的任务场景

从[项目编排 Skill](../.agents/skills/fasim-project-motion-generation/SKILL.md)进入场景、机器人配置、动作和验证流程。从[SDG 接入 Skill](../.agents/skills/fasim-sdg-onboarding/SKILL.md)进入采集配置、随机化、成功判定和数据质检。可以把下面这段话交给智能体。

> 已有场景在 `<project>`，机器人为 `<机型及手型>`，运控使用 `<workspace>`。任务为 `<动作顺序、底盘权限和成功条件>`。先只读检查版本、场景、控制权、TCP、相机和物体。按项目编排规范复用已有动作，核对 Judge 各阶段，再按 SDG 工作流注册采集配置。只改项目配置。分别报告独立编排、一键启动和数据验收的结果及缺口。

按[新项目接入清单](../.agents/skills/fasim-sdg-onboarding/references/new-project.md)在项目内记录 `SDG_ONBOARDING.md`。已有任务按实际布局验收，不随文档更新迁移资产。

## 1. 拉取仓库并核对分支

### 1.1 新电脑拉取

本手册对应 FaSim-Isaac `feature/consolidate-skills`。新项目按 lerobot_ros2 `feature/judge` 准备编排环境，完整验证工具还需核对第 2.3 节。复现原有 `main` 的采集记录时沿用该版本手册和配套提交。 准备 Git、Git LFS、SSH 密钥和所需私有仓库的读取权限。以下命令用于空目录，已有工作区先按第 0 节检查本地改动。

```bash
cd ~
git lfs install
git clone --branch feature/consolidate-skills --no-recurse-submodules git@github.com:fiveages-sim/FaSim-Isaac.git
git clone --branch feature/judge --no-recurse-submodules git@github.com:fiveages-sim/lerobot_ros2.git
```

运控和公共库是独立仓库。新机缺少时，在同一层目录准备它们。G1 另按第 13 节准备站立策略。

```bash
cd ~
git clone --branch main --no-recurse-submodules git@github.com:fiveages-sim/open-deploy-ws.git ros2_ws
git clone --branch main --no-recurse-submodules git@github.com:fiveages-sim/fa-py-libraries.git
```

### 1.2 按父仓锁定的提交初始化资产

在新克隆中执行下列命令。第一组是三个参考任务的公共资产，第二组仅 W2 需要。`--checkout` 检出上一级仓库记录的提交。即使 Gen2 的 `.gitmodules` 声明了 `branch = main`，也使用 `robots` 锁定的版本。

```bash
cd ~/FaSim-Isaac
git submodule update --init --checkout -- robots environment/fiveages_env environment/fa-project-usd
git submodule status -- robots environment/fiveages_env environment/fa-project-usd
```

```bash
# W2 追加
cd ~/FaSim-Isaac
git -C robots submodule update --init --checkout -- humanoid/FiveAges/Gen2
git -C robots submodule status -- humanoid/FiveAges/Gen2
```

复现前先区分父仓记录的版本与本地实际检出的版本。以下是 2026-12-18 的对照，部署以目标提交的 `git ls-tree` 输出为准。

| 资产 | 父仓 `c3e0cb7` 逐级锁定 | 本地三机型适配环境 |
|---|---|---|
| `robots` | `bc3226b` | `a3d9b09` |
| `environment/fiveages_env` | `8f2291a` | `8f2291a` |
| `environment/fa-project-usd` | `df9776a` | `be51947` |
| `robots/humanoid/FiveAges/Gen2` | `bad48ce` | `f6dff03` |

例如 `df9776a` 的 Siemens 叶片项目仍在根目录存放 `robot.yaml`，`be51947` 已按机型拆分，并包含三机型 Prim 服务修复。只更新 FaSim 父仓不能保证带入这些变化。缺失时核对交付方指定的资产提交，按第 3 节复查实际服务提供者。

`git submodule status` 输出的首字符应为空格。`+` 表示提交不一致，`-` 表示未初始化，`U` 表示冲突。只核对所需资产，其他私有模块可保持未初始化。子模块处于 detached HEAD 属正常情况。对已有工作区，另外用 `git status -sb` 检查父仓和相关子模块内的未提交改动，再决定是否更新。

**复现时跳过 FaSim 的 `./init.sh` 菜单 1、2 及 `--update`，不用 `git submodule update --remote`。** 这些操作可能跟踪分支最新提交。插件安装直接用第 2.1 节的 `--install-sdg`。lerobot_ros2 的编排子模块由第 2.3 节的 `all-motion` 初始化。

若报 `not our ref`，核对仓库权限和远端是否提供所需提交，不要改检出资产主线。若启用了跳过 LFS 下载，在涉及的子模块目录执行 `git lfs pull`。验收时记录 SHA、检查资产内容及场景引用，按第 7 节核对对应布局的场景、机器人和任务。

## 2. 初始环境配置

### 2.1 Isaac 与 ROS 工作空间

参考环境为 Ubuntu 24.04、ROS 2 Jazzy、Python 3.12。Isaac 要求 6.2.0 或以上；本机具体为 `6.2.0-rc.14`，升级版本后需要重新验收扩展，不能理解为所有后续版本已经验证。

先确认 Isaac 安装路径和版本。需要准备 Isaac ROS 2 Jazzy 工作空间时，用 `./init.sh` 菜单 4 选择与 Isaac 匹配的版本。已有可用工作空间可跳过。

```bash
cd ~/FaSim-Isaac
export ISAACSIM_DIR="$HOME/isaacsim"  # 非默认安装改为实际路径
cat "$ISAACSIM_DIR/VERSION"
test -f isaac_jazzy_ws/install/setup.bash && echo 'underlay OK'
./init.sh --install-sdg
./init.sh --check-sdg
```

安装器使用 Python 3.11+。它把 `fasim.steering.nodes`、`fasim.ros2.nodes` 和 `fasim.replicator.sdg` 链接到 `extsUser`，在现有 full、Newton、streaming 和 Newton streaming Kit 的 `[dependencies]` 中补齐依赖。首次改写保留同目录 `.bak.fasim` 备份。链接指向别的仓库、同名目录已存在或 Kit 结构错误时，先核对路径再处理。对同一版本重复执行会复用正确配置。

菜单 6 等价于 `--install-sdg`。菜单 5 还调整启动环境隔离及脚本授权，按需要选择。插件安装不拉资产、不构建运控。升级或重装 Isaac 后重新执行。`--check-sdg` 只查静态配置。启动后仍要确认扩展加载、ROS bridge、仿真控制及 Replicator 可用。

2026-12-17 回归机的 `ros2_ws` 父仓为 `4cc9b8f`，远端 `main` 当时为 `36db8ea`。两者锁定的 `arms_ros2_control`、`ocs2_ros2` 和 `robot-descriptions` 不同。新机需核对实际子模块 SHA、编译产物和消息来源，完成编排预检及对应机型的仿真回归后再标记通过。

新运控工作空间初始化并源码编译（已有仓库不重复 init_repo）：

```bash
source /opt/ros/jazzy/setup.bash
source ~/FaSim-Isaac/isaac_jazzy_ws/install/setup.bash
cd ~/ros2_ws
bash init_repo.sh --private --ocs2=source --arms=source --common=source
# 先确认相应 description 和控制器源码齐备。G1/G1D 需要 Unitree，W2 需要 Gen2 和 M6。
git -C src/robot-descriptions submodule status --recursive

rosdep install --from-paths src --ignore-src -r -y
CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build --symlink-install --executor sequential \
  --packages-up-to unitree_g1_description unitree_g1d_description \
    unitree_dex_description robot_common_launch ocs2_arm_controller \
    ocs2_wbc_controller adaptive_gripper_controller basic_joint_controller \
    arms_target_manager \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
for pkg in robot_common_launch unitree_g1d_description unitree_g1_description \
  unitree_dex_description ocs2_arm_controller ocs2_wbc_controller arms_ros2_control_msgs; do
  ros2 pkg prefix "$pkg"
done
```

上面的 `--packages-up-to` 只构建指定包及其依赖闭包，不扫描构建所有业务包。colcon/CMake 会增量处理未变化部分。新机器人替换两个 Unitree description 包和夹爪 description，保留其实际需要的 controller、robot_common_launch、arms_target_manager；若新机器人还有自定义硬件或控制包，将它加入末端包列表。不要用 `--packages-select` 假设依赖已经编译。

W2 接力任务在 `~/ros2_ws` 中改用以下构建目标。先检查 `colcon list` 是否包含所选包。核对实际生成的 planning URDF 中 M6 双臂安装点为 ±68 mm。

```bash
CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build --symlink-install --executor sequential \
  --packages-up-to fiveages_w2_description fiveages_w2_common_description \
    m6_ccs_description jodell_description robot_common_launch ocs2_wbc_controller \
    adaptive_gripper_controller basic_joint_controller arms_target_manager \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

修改 xacro、YAML、info 后，在已 source ROS/Isaac underlay 的新终端进入 ros2_ws，直接重跑上面这一条 `colcon build` 即可，不需要重新初始化仓库或全量清理。完成后 `source install/setup.bash`，用 `ros2 pkg prefix` 检查来源并重启 Isaac。该命令是正式配置流程，不依赖额外 tools 脚本。

这些包应来自本次工作空间。不要复制另一台机器的 build／install。构建内存不足可加 `--executor sequential`。普通终端未找到 `isaacsim_ros2_control` 不必直接判失败，该插件由 Isaac 内部扩展提供。

### 2.2 Isaac 启动配置

编辑本机文件 `FaSim-Isaac/config/fa_sim.local.conf`，保留其他已有项：

```bash
ISAACSIM_DIR="${HOME}/isaacsim"
RUN_PHYSICS_BACKEND=physx
RUN_FABRIC_MODE=0
RUN_KIT_PROFILE=sdg
RUN_SET_CPU_PERFORMANCE=auto
RUN_ROS2_WS="${HOME}/ros2_ws"
RUN_ISAAC_ROS_WS="${HOME}/FaSim-Isaac/isaac_jazzy_ws"
```

用 `./run.sh --help`、`./run.sh --list-kit-profiles` 核对当前分支参数。随后通过 `./run.sh` 启动，脚本负责 source 工作空间及处理 Isaac 的 ROS 动态库路径。不要绕过它另起一套外部控制器。6.3 已将 Newton 合并进标准 `isaac-sim.sh` / `isaac-sim.streaming.sh`，直接以 `--physics physx --kit-profile sdg` 启动即可（无需再从 Newton 入口启动后手切；旧 6.2 环境下的 `newton-physx` 会自动映射为 `sdg`）。

**SDG 的实际物理后端必须是 PhysX（2026-12-06 补充）**。正确顺序是：

1. `./run.sh --physics physx --kit-profile sdg` 启动，等待 Isaac 启动完成。
2. **确认实际 Physics Engine 为 PhysX**（若在旧版 6.2 或曾经切过 Newton，需先在空场景切回 PhysX 并确认完成）。
3. 再打开项目的 env USDA，例如 W2 接力的 `env/W2/default.usda`。
4. G1 按第 13 节让站立策略触发 Play，G1D 和 W2 直接 Play。等待内部控制器完成配置和激活，确认 active、clock/关节反馈正常；刚 Play 时短暂 unconfigured 不代表启动失败，应在有界等待后检查。
5. 最后通过 SDG 检查基线并开始采集。

`run.sh --usd` 会自动打开场景，`--autoplay` 还会触发 Play。使用上述流程时不要传这两个参数，以便在空场景先确认 PhysX，并让 G1 的站立策略控制 Play。

`sdg` 档位（原 6.2 的 `newton-physx`）只是 Kit 参数预设：关闭异步/手动渲染节流及 Newton CUDA graph 物理步进，**不会替代后端确认**。不能用预设名、资产含 Physx API、ROS 节点活跃或 SDG socket 就绪代替后端确认。当前 SDG 的刚体、tensor view、随机化及采集链路按 PhysX 验收，不能在 Newton 下直接沿用验收结论。

需要脚本化时，使用 Isaac 内现有接口（须在应用中执行，不是在普通系统 Python 中运行）：

```python
from isaacsim.core.simulation_manager import SimulationManager
assert SimulationManager.switch_physics_engine("physx")
assert SimulationManager.get_active_physics_engine() == "physx"
```

以上必须发生在打开任务 USDA 和 Play 之前。无人值守每次重启也重复完整顺序；不能重启后直接 load/play。按每轮采集墙钟耗时及有效仿真速度监测性能，W2 历史测试约 5 轮后可能明显变慢，发现退化时在完成当前回合后重启，同一批次继续编号。任务失败或重启异常时停止、保留样本和日志，不为凑轮数现场改代码。若基线签名不匹配，先核对后端、场景及依赖，不能直接当作资产改动并覆盖旧快照。 本次20轮及重启实测见 [W2正式批采记录](archive/w2/collection/W2_SDG_BATCH_20261206.md)。


资产下载需要镜像时可用 `--asset-region china`；默认 `none` 保留已有环境与 Kit 配置。

### 2.3 lerobot_ros2 编排环境

```bash
cd ~/lerobot_ros2
bash init.sh set-backend uv
bash init.sh all-motion
git submodule status -- submodules/ros2_robot_interface submodules/robot_action_composer
bash init.sh ros2-workspace
# 按提示填写当前运控 workspace，例如 ~/ros2_ws。
source .venv/bin/activate
bash init.sh doctor
command -v python motion-generation
python -c 'import numpy,rclpy,ros2_robot_interface,robot_action_composer; print(numpy.__version__)'
motion-generation --help
```

`all-motion` 初始化父仓锁定的子模块。`ros2-workspace` 询问是否给两个后端写入挂钩时使用默认的 `N`。复现时跳过 `update-submodules`。

**Judge 版本核对**（2026-12-18）。在 lerobot_ros2 根目录比较 `git ls-tree HEAD submodules/robot_action_composer` 和 `git -C submodules/robot_action_composer rev-parse HEAD`。还要检查当前虚拟环境实际安装的入口。

| 来源 | composer | 可验证的范围 |
|---|---|---|
| 原有采集环境，lerobot_ros2 `main` 的 `1138785` | `b4d9481` | 第 8 节的存量编排与 SDG 接口预检 |
| lerobot_ros2 `feature/judge` 的 `6891635` | `d548dd7` | 能解析队列 Judge，独立加载项目仍需外部 `robots_root`，未注册下列两个验证命令 |
| composer 自身 `feature/judge`（比上行多 4 个提交） | `224f436` | 支持自包含项目，以及 `motion-preflight`、`motion-verify` 和滑移检查 |
| composer `feature/judge` 的迁移验证版本 | `ac02817` | W2 方块接力和 G1D 试管使用此版本，父仓 `6891635` 的子模块锁定值仍为 `d548dd7` |

已有工作区通过验收时保留原版本。新建自包含项目或使用第 7 节验证工具时，优先使用已包含这些能力的配套提交。若仍锁在 `d548dd7`，可在**单独的新克隆**完成上面的安装后，按以下方式复现工具版本。不要在已有采集环境切换子模块。

```bash
# 在独立的 lerobot_ros2 克隆根目录，已激活其 .venv
git -C submodules/robot_action_composer fetch origin feature/judge
git -C submodules/robot_action_composer switch --detach ac02817811b901a174f523aebb18256030803b25
bash init.sh install
git submodule status -- submodules/robot_action_composer
command -v motion-generation motion-preflight motion-verify
motion-preflight --help
motion-verify --help
```

此时 `+` 表示有意偏离父仓锁定版本，记录实际 SHA，避免提交该指针或再次执行 `all-motion` 覆盖它。命令可用只证明入口已安装，离线求解还要核对 USD、planning URDF 和控制器配置。

已有 uv 环境执行 `./init.sh env` 刷新已配置的工作空间，重新激活后用 `./init.sh doctor` 检查 `WbcCurrentState` 来源。检查 `.fa-env.local.toml` 是否覆盖了 `.fa-env.toml` 的 workspace；本机曾出现 local 指向 `fa_w2_ws` 而本任务使用 `ros2_ws`，所以仅检查默认配置不够。

编排 `.venv` 保持 NumPy 1.x，兼容系统 cv_bridge。`doctor` 的 HUG、MANO、Wuji 等可选项不影响 Dex1 试管任务。`rclpy`、interface、composer 或本机器人消息包缺失必须解决。

当前 `.gitmodules` **没有 LeRobot 子模块**。旧电脑可能残留 `submodules/lerobot` editable 安装，元数据还显示 0.3.4，但源码已不同；不能拿它作为新电脑部署方案。第 10—12 节使用独立 `.venv-train` 中的 PyPI LeRobot 0.5.1。

**通过标准**：解释器和 workspace 路径正确；所需 ROS 包可解析；编排包可导入；扩展安装并启用。

## 3. 配置 Isaac 资产和评测环境

先打开现成 G1D 场景，保持 Stop：

```text
FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/env/G1D/default.usda
```

检查桌子、两只架子、试管和机器人都正常加载。此场景的 `/PhysicsScene` 为 200 Hz。新项目按第 7.1 节选择场景入口，复用资产时保留相对 payload 关系。

在机器人根依次核对 Physics、Robot、左右末端、传感器、ROS 变体。基准使用 `ROS=fiveages`、两侧 `EE=dex1`；相机和传感器相关变体必须让三路 Camera prim 实际出现。ROS 相机发布用 `Camera=enable`，SDG 采图本身按 camera prim 读取。不要在 Play 中切换会重建 articulation 的变体。

G1D articulation 根为 `/World/G1D`。以下三处必须一致：资产 `ROS2ControlLaunch.targetPrim`、URDF 的 `isaac_prim_path`、SDG 的 `articulation_prim`。关节名称、夹爪主动关节、mimic 关系也要对应 description。

头相机 prim：`/World/G1D/G1_Body/torso_link/d435_link/head_camera`。左右腕相机完整路径从 `configs/unitree_g1d/tasks/sinopec_test_tube.yaml` 复制，并在 Stage 逐个确认类型、朝向和画面。

参考资产 `robots/humanoid/Unitree/G1D/payloads/ROS/fiveages.usda`，在 ROS 变体内部配置播放 tick 驱动的 `fasim.ros2.nodes.ROS2ControlLaunch`：

| 节点项 | G1D 基准／新机器人要求 |
|---|---|
| `targetPrim` | 实际 articulation 根 |
| `robot` | `unitree_g1d`；新机器人用可解析的 description 名称 |
| `mode` | `full_body`，并准备对应全身控制 info |
| `infoFile` | 空时使用 description 默认；覆盖时按节点格式填文件名 |
| `enableGripper` | `true`，末端变体与运控夹爪类型一致 |
| `useSimTime` | `true`，同时发布 `/clock` |
| `rosSetup` | 复用 run.sh 的本机 workspace，清除旧机器绝对路径 |

保留 TF、物体状态和 prim 属性服务。`/get_entity_state` 查询物体实时状态，`/get_prim_attribute` 读取 USD 属性，例如局部抓取偏移。

`fasim.ros2.nodes` 0.1.3 默认通过进程级节点 `/fasim_prim_service` 提供 `/get_prims`、`/get_prim_attributes`、`/get_prim_attribute` 和 `/set_prim_attribute`。新场景直接复用这组服务。Play 后在与 Isaac 相同的 ROS 域和 RMW 下核对服务端数量。

```bash
for service in get_prims get_prim_attributes get_prim_attribute set_prim_attribute; do
    ros2 service info "/$service"
done
ros2 node info /fasim_prim_service
ros2 service call /get_prim_attribute isaac_ros2_messages/srv/GetPrimAttribute \
  "{path: '/World/room/scene/parcel', attribute: 'xformOp:translate'}"
```

上例使用 W2 包裹接力场景。试管项目可将查询路径改成 `/World/G1` 或 `/World/G1D`。期望每项 `Services count` 为 1，服务来自 `/fasim_prim_service`，属性查询返回 `success: true`。若数量为 0，检查扩展版本、启动日志、`isaac_ros2_messages`、ROS 环境和 `FASIM_ENABLE_PRIM_SERVICE`，不要直接添加第二套服务。

若出现多个服务端，先排除同一 ROS 域里的其他仿真实例，再检查合成后的 `Graph/ROS_Control`。W2 包裹接力已移除项目自己添加的 `ROS2ServicePrim`。Sinopec 单机 G1 和 G1D 从机器人 payload 继承 `ros2_service_prim`，项目在同名节点上覆盖 `uint inputs:execIn.connect = None`，保留内部运控节点和共享资产。G1D 实测仅设置 `active = false` 时，离线遍历已隐藏该节点，Play 后仍有两个服务端。改动后冷启动复查服务数量和实际读取结果。

上述项目版本依赖进程级服务。只有仍保留完整旧图的场景，才可临时用 `FASIM_ENABLE_PRIM_SERVICE=0 ./run.sh` 排查重复来源。该选项会关闭扩展全部四个服务，避免全局设置。

**通过标准**为引用完整，关节、相机和变体可核验，内部控制节点指向正确机器人，且每个 Prim 服务只有一个可用提供者。

## 4. 配置机器人 description 和全身控制

关键是 xacro 接收 `ros2_control_hardware_type:=isaac_sim`，生成插件 `isaacsim_ros2_control/IsaacSimSystem` 和正确的 `prim_path`。`isaac` 对应旧的 topic-based 接口，不能混用。

G1D 基准用 `full_body`、`ocs2_wbc_controller` 和 `mobile_base_tcp.info`。新机器人应核对 info 的运动学模型、TCP frame、初始姿态、关节顺序、约束、碰撞对，以及 controller YAML 的关节和接口。底盘是否参与由控制模式决定，不是看到 WBC active 就代表底盘一定已放开。

静态展开检查：

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
DESC="$HOME/ros2_ws/src/robot-descriptions/humanoid/Unitree"
xacro "$DESC/unitree_g1d_description/xacro/ros2_control/robot.xacro" \
  ros2_control_hardware_type:=isaac_sim \
  isaac_prim_path:=/World/G1D type:=dex1 > /tmp/g1d-control.urdf
rg 'IsaacSimSystem|prim_path' /tmp/g1d-control.urdf
```

修改 xacro、YAML 或 info 后重新构建相关包及依赖，再重启 Isaac 加载新 install。若更换共享 arm／gripper 描述，G1 与 G1D 都要复测：历史上碰撞几何、碰撞对和 `left_eef/right_eef` 丢失曾让另一机型退化。

**通过标准**：正确硬件插件与 prim；全身 info 可加载；控制器正常激活，没有第二套外部 controller manager。

## 5. 联合测试一：只验资产和运控

G1D 选 `ROS=fiveages` 后 Play，应自动启动内部运控。在 source 同一 workspace 的终端检查：

```bash
ros2 node list
ros2 control list_controllers -c /controller_manager
ros2 control list_hardware_interfaces -c /controller_manager
timeout 10 ros2 topic echo /clock --once
timeout 10 ros2 topic echo /joint_states --once
ros2 service list -t | rg 'get_entity_state|get_prim_attribute'
```

存在命名空间时替换路径。确认所需 controller active、时间和状态持续更新。

首次配置 Viser：

```bash
cd ~/fa-py-libraries
bash init.sh set-backend uv
bash init.sh all
bash init.sh ros2-workspace
./run.sh viser
```

打开终端给出的地址，选择实际机器人与连通的世界坐标系。按“HOME → 双臂小幅运动 → 两侧夹爪 → 躯干关节 → 底盘”顺序验证。测试底盘时明确进入支持底盘运动的全身模式；锁底盘状态下不移动不是故障。

**验收 A**：关节方向与目标一致；夹爪可开合并保持；支持的底盘运动正常；无持续控制／TF 报错。未通过先修运控，不进入 SDG。

## 6. SDG 接入：采集项、任务和成功判据

配置位于 `FaSim-Isaac/exts/fasim.replicator.sdg/configs/<robot>/`。接新机器人时复制最接近的配置，不修改其他机器人的包：

```bash
cd ~/FaSim-Isaac/exts/fasim.replicator.sdg
mkdir -p configs/my_robot/tasks
cp configs/unitree_g1d/robot.yaml configs/my_robot/robot.yaml
cp configs/unitree_g1d/tasks/sinopec_test_tube.yaml configs/my_robot/tasks/my_task.yaml
```

逐项修改，而不是只换目录名：

| 文件 | 必须核对 |
|---|---|
| `robot.yaml` | `robot_key`、`articulation_prim`、动态 `base_prim`、`ee_links`、夹爪关节、实际 DOF、planning URDF／TCP frame |
| `tasks/*.yaml` | `task_key`、场景、变体、三路相机 prim、物体刚体、随机化、成功判据、数据目录、采集参数 |

G1D 当前为 32 DOF。末端实测读动态父刚体加 TCP 偏移，不能拿静态 Xform 当实时末端。G1/G1D TCP 平移偏移为 0.0415 m，新机必须按自己的 URDF 填；当前 `ee_links.offset` 只有平移语义，存在固定旋转时要另核实现。

新任务需要同时移动刚体与白框时使用[随机化 v2](sdg/SDG_RANDOMIZATION_V2.md)。G1/G1D 沿用旧配置。抓取区域要扣除方块完整投影，目标框尺寸和目标中心的采样范围分开设置。动态物体使用 `tracked_prims`，回合内固定的白框使用 `static_prims`。随机化后先检查布局读回，再单独验证回放恢复。

双臂接力可用[顺序放置判据](sdg/SDG_PLACEMENT_COMPLETION.md)。W2 的右手释放后，需在左手接触前确认中间放置成功，再验左手提起、最终放置和双爪撤离。

W2 桌面联调补充：停用手臂只锁关节，不能防止其随腰运动碰桌；固定桌面任务可在验证工作空间后使用 BODY_LOCK、双臂持续启用，并按需 HOME_JOINT_OFF。共享 HOME 也可能压到道具，项目应验证整个回位路径，可用已有 joint.movej_to_config 组织高位待机。当前 composer 连续 single_arm.place 到不同对象时要显式清空上一段解析的 object_prim_path，否则新 object_key 可能仍命中旧目标；检查日志目标和最终方块位置。到位姿态阈值 pose_tol_ori 是四元数距离，不是 rad。Isaac 6.2 刚体查询可能补写 PhysX API 并使活跃 tensor view 失效，W2 项目在 Play 前预写所需 schema，监测优先用已有话题。详见 skill 的[桌面双臂接入说明](../.agents/skills/fasim-sdg-onboarding/references/new-project.md#桌面双臂任务回位模式及多目标复用)。

任务注册参考 [W2 接力配置](../exts/fasim.replicator.sdg/configs/fiveages_w2/tasks/parcel_relay.yaml)。修改项目的 `sdg/completion.yaml` 后同步更新运行时任务 YAML，并用成功与失败轨迹分别验证。

`joint_pos` 是实测观测，`joint_pos_cmd` 是驱动目标；EE action 来自指令关节的 FK。planning URDF 要与本轮运控一致。`auto` 查找临时目录时可能遇到多个旧缓存，必要时显式指定当前 URDF 并与数据一起留档。

更新描述包后，还要核对 USD 的装配尺寸。在同一坐标系、同一帧比较实测关节 FK 与 USD 的左右 TCP。双臂误差方向相反且幅值固定时，优先检查肩部安装点、固定关节和所选臂型。2026-12-17 W2 的 M6_CCS 安装点在新 URDF 中为 ±68 mm，旧 USD 为 ±62 mm。ACT 项目在 `room.usda` 内同步调整了两臂初始变换和 `AssemblerFixedJoint` 的 `physics:localPos0`。旧数据复核要使用各回合保存的模型。

日常使用推荐直接启动 `./exts/fasim.replicator.sdg/scripts/sdg.sh`，依次选择机器人、任务、新建或选择批次。新采集组织为 `<数据根>/<机器人>/<任务>/<批次>/{raw,npz,lerobot}`；批次保存采集预设和配置快照，采集前可快速调整输出根和轮数。平台不自动搬运历史数据；历史归档见[批次维护](sdg/SDG_BATCH_MAINTENANCE.md)。完整操作和两轮验收步骤见 [SDG 交互菜单与批次验收](sdg/SDG_INTERACTIVE_BATCHES.md)。下面的环境变量用于配置本机默认根目录，不必每采一批都修改。

统一输出根：示例 YAML 的 `output.dir` 留空，自动使用 `FASIM_SDG_DATA`，未设置时使用当前用户的 `~/fasim_data`。显式填写 YAML 路径会影响离线输出及随机化快照；新菜单采集的实际会话由批次／显式 --out 决定，不能把 output.dir 当作所有入口的统一覆盖。建议保持留空，分别核对会话路径与快照路径。推荐在仓库根目录保存一次本机配置：

```bash
./exts/fasim.replicator.sdg/scripts/sdg.sh configure \
  --data-root "$HOME/fasim_data" \
  --runtime-dir "$HOME/fasim_data/.runtime" \
  --lerobot-repo "$HOME/lerobot_ros2"
./exts/fasim.replicator.sdg/scripts/sdg.sh configure --show
```

配置保存在忽略提交的 `config/sdg.local.json`，`run.sh` 和正式 `sdg.sh` 都会读取；不创建或移动采集数据。更换测试目录时只需再次指定 `--data-root`。保存后重启 Isaac，重新调用 SDG 即可。已有终端环境变量优先；旧的 `config/fa_sim.local.conf` 若还有这三个变量的赋值，请移除，避免 Isaac 启动时再次覆盖共享配置。单独从桌面启动 Isaac 不会执行 `run.sh`，仍需自行传入相同环境变量。

`--show` 显示当前终端的配置，不代表已启动 Isaac 的环境；用 `doctor` 检查实际连接。未配置 runtime 时默认使用数据根下的 `.runtime`。不同 Isaac 实例应使用不同 runtime 目录。

`done_when` 不写 type 时仍为原插管几何判据；新顺序抓放任务可选 `type: placement_sequence`，见 [配置与边界](sdg/SDG_PLACEMENT_COMPLETION.md)。原插管示例：

```yaml
done_when:
  object: test_tube
  rack: test_tube_rack
  hole_offset: [-0.021, -0.010, 0.110]
  xy_tol_m: 0.025
  dz_inside_mm: -60.0
  max_tilt_deg: 30.0
  consecutive_frames: 8
  stop_on_complete: false
```

这些数值只适用当前试管／架子资产。测试插入成功、孔上悬空、落在旁边和倒伏四种状态。`stop_on_complete=false` 会继续保留松爪和归位过程；最终成功仍看 `stop_reason=task_completed`，并人工确认末尾没有碰倒。换成开门等任务时，已有判据不够才补实现，不能只替换物体名。

正式预设 `act_train` 为 20 fps、三相机及 joint／ee／object；G1D 继续使用三路 640×480，G1 新训练使用头部 1280×720、双腕 640×480，并由 G1 的 Camera=enable 层同步覆盖头部 ROS 发布尺寸。各路尺寸来自任务 YAML 的 `cameras[].resolution`；全局 width/height 会覆盖所有相机，混合分辨率时不要设置。修改尺寸后新建批次，不向旧尺寸批次追加。`smoke` 为基础短样本。200 Hz 场景下 `every=10` 得到仿真时间 20 fps。有效图像更新频率和墙钟速度仍需另查。

**通过标准**：字段和实际 Stage 一致，成功／失败判据经人工校验，数据路径无歧义。

### 6.1 交互入口：选机器人、任务和批次

```bash
cd ~/FaSim-Isaac
./exts/fasim.replicator.sdg/scripts/sdg.sh
```

1. 选择机器人，再选任务；只有一个任务时菜单直接选中并显示。任务来自 `configs/<robot>/tasks/*.yaml`，开发者注册 YAML 后自动出现，不需要改菜单代码。
2. 核对屏幕上的项目编排绑定。选择 SDG 的 `sinopec_test_tube` 会按 motion 配置找到项目的 `pick_tube_full`，两者名称不同是正常的。
3. 选择已有批次或“新建批次”。新建时填写统一数据根和批次名，再选采集预设、every 和默认轮数。训练采集选 act_train；只测连接选 smoke。相机等默认参数来自任务 YAML，不从上一次另一任务复制。
4. 进入主菜单，先看当前机器人／任务／批次，再选操作。采集前换批次用“新建 / 切换数据批次”；改变机器人或任务用“切换机器人/任务”，随后重新选批次。

批次结构为 `<根>/<机器人>/<任务>/<批次>/raw/run_NNN`、`npz/run_NNN`、`lerobot/<数据集>`。batch.json 记录默认参数，config 保存创建时的配置副本；运行仍读取已注册配置，不会从副本冻结重建任务。修改任务配置后建议新建批次。单次真实参数看 session.json。

新建批次时改数据根只改变采集输出，不改当前 Isaac 的 socket，无需因此重启。若要持久修改默认数据根、runtime 或编排仓库，选择“配置本机数据根 / socket / 编排仓库路径”，保存后重启菜单；涉及 Isaac 启动环境时也重启 Isaac。不要在采集进行中切换批次。

### 6.2 主菜单速查

| 菜单名称 | 用途及边界 |
|---|---|
| 新建 / 切换数据批次 | 分开不同采集配置或实验；不移动已有数据 |
| 配置本机数据根 / socket / 编排仓库路径 | 写入本机 sdg.local.json；不是机器人任务注册 |
| 一键数采 | 随机化、采集、编排、停止、裁剪与打包；快捷入口不自动导出／删原始帧 |
| 采集 | 只开始录制，可用批次参数或逐项选择；不会自动执行动作 |
| 查看采集进度 / 结束采集 | 查看采集状态、正常结束并写元数据；不负责结束独立的编排进程 |
| 一键起编排 | 只预检、前台或后台运行；不会自动开启采集 |
| 随机化物体位姿 | 初态快照、随机一次／多次、临时范围；不负责启动采集 |
| 数据工具 | 单轮或批量处理、导出和明确确认后的删除 |
| 回放（关节/末端） | 驱动仿真重放已打包轨迹；需要对应运控和初态 |
| 环境自检 | doctor 与机器人配置概览；不自动安装或修复环境 |
| 全部命令与参数 | 按实际 CLI 参数逐项询问，含 FK、bench、export-check、回放控制、describe/record/render 等；部分路径仍需输入 |
| 切换机器人/任务 / 退出 | 切换上下文或离开菜单；退出菜单不等于停止所有后台任务 |

“全部命令与参数”采用对应 CLI 的默认行为，**不是**快捷菜单的默认行为。例如高级 auto 默认可能导出并清理帧，首次验收应启用 no-export。record/render/preview 是独立录制／离线回放渲染路径，有各自输入及 Isaac Python 要求，不是每日数采必做项。训练和策略推理仍用第 11—12 节入口。

## 7. motion-generation 接入：接口、物体和流程

### 7.1 新项目与存量任务

[项目编排 Skill](../.agents/skills/fasim-project-motion-generation/SKILL.md)维护项目目录、技能选择、WBC 坐标和模式、导航及 P0/P1/P2 验证方法。本节负责从编排交付物映射到 SDG。先核对当前项目的实际文件，再选择入口。

| 项目类型 | composer 工作区与机器人来源 | SDG 一键编排和一键采集 |
|---|---|---|
| 新建自包含项目 | 项目根目录，`env/<Brand>/robot.yaml` 的 `key` 决定机器人 | 使用支持自包含项目的 composer，按第 7.3 节绑定项目根 |
| W2 接力、G1D 试管 | 项目根目录，机器人分别位于 `env/W2` 和 `env/G1D` | 使用 `default.usda`，保留原 SDG 键与采集判据 |
| G1 及旧版编排对照 | 项目下的 `motion/<型号>/`，根 `robot.yaml` 通过 `extends` 复用旧接口 | 使用已有映射，按第 8 节预检 |

新项目用 `env/<Brand>/default.usda` 和同目录的机器人配置，`default_env_scene` 相对项目根解析。根据配置内的 `key` 查 `task_configs/<robot_key>/*.yaml`，根据文件内的 `task_key` 选任务，物体及抓取点共用 `task_configs/.meta/objects/`。例如 `be51947` 的 Siemens 叶片项目中，`Anigon` 对应 `fiveages_w2`，任务之一是 `transfer_blade`。目录名、机器人键和任务键分别核实。新项目不依赖 `lerobot_ros2/examples`，不复制旧工作区或增加 `extends` 来绕过预检。

接入前核对 `ee_target_frame`（任务目标）到 `ee_command_frame`（控制器 TCP）的 TF 和动态基座。Isaac 内部运控已启动时，检查 `ros2_stack.motion.required: false` 和任务层覆盖，避免重复启动。无导航需求时关闭对应外部栈。HOME 和正常收尾由编排负责，SDG 不代为归位。

### 7.2 独立验证编排与 Judge

先核对第 2.3 节的版本和入口。以下命令在**新版 Siemens 项目根目录**、已激活编排环境时运行。其他任务替换机器人和任务键。先离线检查，再用独立仿真实例做多次物理试验。示例域号应与其他实验隔离，确认没有占用当前采集会话。

```bash
motion-preflight --workspace "$PWD" --robot fiveages_w2 --task-key transfer_blade --emit-states
# 离线检查通过后另行运行。此命令会启动仿真并执行动作。
ROS_DOMAIN_ID=42 motion-verify --workspace "$PWD" --robot fiveages_w2 --task-key transfer_blade \
  --trials 3 --sim isaac-headless --no-keep-sim --timeout 600
```

P0/P1 检查可达性、碰撞和抓取几何，保存预测状态。P2 用仿真检验动作执行和物体响应。恢复中间状态适合定位失败段，整条任务还要从初态复测。详见项目编排 Skill 第 5.1 节。

**队列 Judge** 按任务 YAML 中的 `judge.rules` 和运行时观测执行规则。智能体可据报告定位异常。未配置时默认关闭，配置后默认 `fail_fast: true`，失败可能中止后续动作和 HOME。需要继续采集诊断证据时才评估是否设为 `false`，复测前检查现场。流式执行另看 `stream.judge`。

- `after_block` 可匹配动作块 `id` 或技能名。同一技能出现多次时给每段唯一的 `id`。例如接力任务分开核对右手拿起、中间放置、左手再抓和最终释放。
- 按观测选择 `grasp`、`held`、`rotation`、`place`，核实参与手臂、被操作物体 `object_key` 及放置参考 `reference_object_key`。例如叶片任务在 `dual_arm.carry` 后检查双臂抓取和至少 0.15 m 的抬升。阈值按本项目物体与抓取几何设定。
- 保留每次试验各段的 `report.json` 和汇总 `verify_report.json`。逐一核对 `checks` 非空、覆盖预期阶段、结果与物体状态一致。`224f436` 在进程返回 0 且没有报告时也可能汇总为 PASS。缺报告或漏检查的阶段记为未验证。

### 7.3 绑定到 SDG

SDG 在 `exts/fasim.replicator.sdg/configs/<robot_key>/robot.yaml` 配置采集对象，在同目录 `tasks/<sdg_task>.yaml` 注册采集任务。编排在项目内维护。SDG 的 `motion.workspace` 相对 FaSim 仓库根，`motion.robot` 和 `motion.task` 分别取编排机器人键和任务键。SDG 任务键可以不同。

**新项目示例**

[Siemens 叶片采集配置](../exts/fasim.replicator.sdg/configs/fiveages_w2/tasks/siemens_transfer_blade.yaml)将 SDG 任务 `fiveages_w2/siemens_transfer_blade` 绑定到项目内的 `transfer_blade`，沿用项目的 `default` 预设。项目负责动作、导航和 Judge，SDG 负责记录、独立几何判定、质检和导出。

```yaml
scene_usda: environment/fa-project-usd/Siemens/2026-06 Wind Turbine Blade Detection/env/Anigon/sdg.usda
motion:
  workspace: environment/fa-project-usd/Siemens/2026-06 Wind Turbine Blade Detection
  robot: fiveages_w2
  task: transfer_blade
  require_judge: true
```

- `motion.require_judge` 默认关闭。开启时使用有唯一命名 `judge.rules` 的单队列，保持自动报告开启，报告目录交给 SDG。自动采集核验本轮 `judge/*/report.json` 唯一、任务和场景匹配、无执行错误、总结果和所有检查均为 PASS 且覆盖全部规则名。缺项或 WARN 会阻止本轮自动导出。独立编排、手动采集和手动导出需自行核对，不能由手动导出反推任务通过。
- `workspace` 填写项目根。按 `env/*/robot.yaml` 内的 `key` 唯一匹配机器人，然后在 `task_configs/<robot_key>/` 中按 `task_key` 查找任务或任务链。不同机型可以使用相同任务键。隐藏的 `.meta` 不参与任务匹配。已有的显式 `task_configs_dir` 按 composer 的路径规则解析。
- 场景预设优先级为 CLI `--scene`、SDG `motion.scene`、编排 `default_scene`、首个 `scene_presets`。存量根目录 `extends` 工作区未指定时沿用 `default`。预设改变编排参数，切换 USD 仍需按第 2.2 节执行。确认实际打开的 USD 与 SDG 的 `scene_usda`、编排任务及机器人配置一致。
- [启动预检](../exts/fasim.replicator.sdg/fasim/replicator/sdg/motion_launch.py)先检查路径、键和预设。对新项目，还在编排虚拟环境中调用 composer 的 `load_motion_entries`，核对实际选中的机器人文件、任务文件及场景。预检失败会阻止一键启动。多轮自动采集在批次开始前执行一次环境检查。两种入口都保留 `--no-reset --no-ensure-ros2-stack`。
- 若提示缺少项目发现接口或要求额外的 `robots_root`，先核对第 2.3 节的 composer 提交、`.venv` 和实际导入路径。若提示 `unknown scene`，核对 `default_scene` 与 `scene_presets`。只有已确认任务语义时才显式指定有效预设，避免擅自切换目标。

在扩展目录用实际注册的 SDG 键检查。独立验证环境可在当前终端设置 `LEROBOT_ROS2_DIR`，使编排与自动采集使用同一个仓库。第一条只读检查不要求 Isaac 在线，第二条还会检查 Isaac 连接及磁盘空间。

```bash
./scripts/sdg.sh motion --check --robot "$SDG_ROBOT" --task "$SDG_TASK"
./scripts/sdg.sh auto --dry-run --rounds 1 --no-export --robot "$SDG_ROBOT" --task "$SDG_TASK"
```

**验证范围（2026-12-18）**　本机原有环境通过 G1、G1D、W2 的 `motion --check`。另用隔离的 composer `224f436` 和临时采集映射验证 21 组启动参数，覆盖三套存量任务、Siemens、Aimbo 和 Fiveages 搬箱项目。执行至 composer 解析任务链和场景后停止。Aimbo 的 `poc_navigate_bimanual_2box` 及其 `_rev` 版本默认值为不存在的 `two_box`，预检按预期拒绝，测试中临时指定 `two_box1` 复核。这组检查仅覆盖启动解析。

**叶片单轮在线复现（2026-12-18）**　使用第 2.3 节的 composer `224f436`。先检查本机 W2 的规划 URDF。实测 `m6_ccs_description` 的双臂安装座 Y 为 ±68 mm，原 W2 资产为 ±62 mm。项目的 `env/Anigon/sdg.usda` 叠加 `default.usda`，同时对齐双臂初始位姿和固定关节锚点。若后续模型变化，先重新核对安装座与 FK。单独打开 `default.usda` 也可能完成任务，但在这套模型下左右 FK 各偏 6 mm。

1. 按第 2.2 节以 `--physics physx --kit-profile sdg` 启动并确认实际引擎为 PhysX，再打开上述 `sdg.usda` 并 Play。检查内置运控、Prim 服务和 Nav2 已就绪。编排预设 `default` 不会打开或重置 USD。
2. 在扩展目录设置 `SDG_ROBOT=fiveages_w2` 和 `SDG_TASK=siemens_transfer_blade`，执行上面的预检。执行 `./scripts/sdg.sh motion --robot "$SDG_ROBOT" --task "$SDG_TASK"`，检查四项 Judge 和工作台放置结果。
3. 恢复初始场景和导航状态后再执行 `./scripts/sdg.sh auto --rounds 1 --no-export --robot "$SDG_ROBOT" --task "$SDG_TASK"`。本例按固定布局验收，未验证跨轮自动复位。确认 `task_success`、报告和 `diag`，再按导出章节检查数据。
4. 实测双手抓取、翻转、导航后持稳、放置均通过。三路 RGB-D 共 844 组，20 Hz，最终连续 123 帧通过几何判定。`ee_absolute_gripper` 导出和 LeRobot 加载通过，16 维动作仅含双臂 EE 和夹爪，复现移动段还需导航控制。

**W2 接力和 G1D 试管迁移**

这两个项目将 `default.usda` 叠加在同目录原有 `room.usda` 上，复用机器人姿态、碰撞、相机和运控。`env/<机型>/robot.yaml` 保存完整接口，动作在 `task_configs/<robot_key>/`，物体表在 `task_configs/.meta/objects/`。`motion/W2` 和 `motion/G1D` 保留作旧版对照。新任务只维护项目根的配置。G1 仍使用 `motion/G1`。

- `fiveages_w2/parcel_relay` 绑定 `Fiveages/2026-11 act test`。W2 使用 RG75 type1 和任务 TCP。保留 `motion_world_origin` 与 odom 换算，底盘锁定。Judge 逐次检查两手提起和释放，SDG 检查白框内 3 mm 对齐、稳定和夹爪距离。
- `unitree_g1d/sinopec_test_tube` 的实际绑定如下。G1D 沿用 Dex1 的 eef 到 tcp 实时 TF，保留原来的试管架和试管联动随机化，Judge 检查右手抬升、左手接管、右手撤离后的左手持物和第三孔释放。
- 两个任务设置 `fail_fast: false`，保留编排定义的撤离与收尾。采集仍要求所有阶段通过。首次迁移用独立批次和新的快照目录，在初始布局创建基线，避免把前一次任务结束位置当成初态。核对 `randomize --verify-snapshot`，并检查各轮实际首帧。

```yaml
motion:
  workspace: environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking
  robot: unitree_g1d
  task: pick_tube_full
  require_judge: true
```

交付时分别报告编排进程退出码、Judge 阶段检查、SDG 任务结果和数据质量。自动采集要求编排正常结束、有有效帧，配置了 `done_when` 时还要求采集判据通过。仅显式开启 `motion.require_judge` 时追加报告验收。试管任务使用插入几何判据，W2 的 [placement_sequence](sdg/SDG_PLACEMENT_COMPLETION.md) 按顺序记录中间放置并确认最终释放。无法表达的成功条件先人工验收，避免把进程正常退出当成自动成功。

**2026-12-18 在线验收**　两个项目各完成一次固定布局编排并通过四项 Judge。分别恢复初态后，每个项目在同一 Isaac 进程内连续随机采集三轮，均通过采集判定、独立复算和体检。W2 共 2,728 帧，G1D 共 1,891 帧。物理步频分别由 134 降至 101 Hz、125 降至 104 Hz。长批次仍需监测。调试期间 G1D 有一次落位超差，未计入最终批次。详见项目根的 `SDG_ONBOARDING.md`。

**迁移时的验证边界**

- `motion --check` 只检查启动和绑定。`motion-preflight` 还要解析模型与离线场景。若自动生成 URDF 时看到 `unexpected character after line continuation character`，核对编排环境可否导入 `robot_common_launch` 及其依赖 `lark`。也可传实际缓存的 `--urdf` 和运控 `--ocs2-info`，同时核对 USD、SciPy 和 Pinocchio 可导入。
- composer `ac02817` 离线扫描仅用 Mesh 为可动刚体建立点云。W2 的 USD Cube 可能报 `0 movable bodies`，导致空抓及后续目标错误。G1D 原任务使用实时 eef 到 tcp 换算，离线工具未构建对应的夹持模型。记录离线报告并单独验证真实 PhysX，避免为了消除误报改变在线抓取姿态。
- Dex1 行程是 −20 到 24.5 mm，`ac02817` 默认自动配置按 0 到 38.4 mm 归一化。项目据实测行程校准开爪读数，并用抬升与持稳检查补足负值截断后缺失的夹持信息。左手闭合后建立抓持参考，再检查右手退出时的滑移。实际关节读数以原始帧为准。若上游改变端点，重新标定 Judge，保留 SDG 最终入孔判据。

## 8. 联合测试二：SDG 一键启动编排

以下以第 7.3 节的 G1D 项目根工作区为例，其他项目换成对应的 SDG 键并按需指定场景。先保证验收 A 通过。G1D 已 Play，运控 active，无其他编排或推理进程。`doctor` 和 `motion --check` 通过后再单独执行最后一条运动命令。

```bash
cd ~/FaSim-Isaac/exts/fasim.replicator.sdg
export LEROBOT_ROS2_DIR="$HOME/lerobot_ros2"
./scripts/sdg.sh doctor
./scripts/sdg.sh motion --robot unitree_g1d --task sinopec_test_tube --check
./scripts/sdg.sh motion --robot unitree_g1d --task sinopec_test_tube --scene default
```

SDG 自动附加 `--no-reset --no-ensure-ros2-stack`，保留场景和随机化结果，复用内部运控。启动编排不等于开始采集。

一键编排和一键数采的入口会在实际编排环境中检查 `motion-generation` 并导入 ROS 编排接口。在扩展目录可先用 `./scripts/sdg.sh motion --check --robot unitree_g1d --task sinopec_test_tube` 复核。此检查不发动作，也不验证运控是否在线。

若遇到 `Lazy import of 'ROS2RobotInterface'`，先看前面的第一条异常。例如 `WbcCurrentState.BASE_TRACKING` 缺失时，在 `~/lerobot_ros2` 运行 `./init.sh doctor` 核对消息文件来源。用 `./init.sh ros2-workspace` 指向配套且已编译的工作空间。已有配置时执行 `./init.sh env` 刷新 uv 激活脚本，再开新终端复查。手动 source 工作空间可能掩盖 SDG 子进程缺少激活配置的问题。

其余失败按顺序定位，先看 Isaac 扩展／图节点是否启用，再看 SDG socket／Python／任务映射，最后看编排的首条异常、物体查询和运控接口。隔离 SDG 启动问题的等价命令：

```bash
cd ~/lerobot_ros2
source .venv/bin/activate
motion-generation --workspace "$HOME/FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking" \
  --robot unitree_g1d --task-key pick_tube_full --scene default \
  --no-reset --no-ensure-ros2-stack
```

**验收 B**：完整任务动作、抓取、交接、插入、归位都正常。编排退出码 0 不等于物理任务成功；旧 composer 曾吞异常返回 0；当前已传播异常，物理任务仍以完成判据和画面验收。

**交互操作**：主菜单 → 环境自检；再进入“一键起编排” → “只预检”。确认 workspace、机器人和任务对应后，选择“前台运行”观察输出，或“后台运行”并保留日志路径。未开启采集时菜单会确认是否仍执行，做验收 B 可以执行。编排结束不自动恢复物体初态，下次测试先检查现场。

## 9. SDG 收尾检查与批量采集

### 9.1 快照、随机化、短样本

在可信的初始摆放状态下记录快照，不能在试管已换架后覆盖：

```bash
cd ~/FaSim-Isaac/exts/fasim.replicator.sdg
./scripts/sdg.sh randomize --robot unitree_g1d --task sinopec_test_tube --snapshot
./scripts/sdg.sh randomize --robot unitree_g1d --task sinopec_test_tube --verify-snapshot
./scripts/sdg.sh randomize --robot unitree_g1d --task sinopec_test_tube --selftest
./scripts/sdg.sh randomize --robot unitree_g1d --task sinopec_test_tube --range-x 0.01 --range-y 0.01
./scripts/sdg.sh capture --robot unitree_g1d --task sinopec_test_tube --preset smoke
./scripts/sdg.sh status
# 帧数稳定增长后结束这一条。
./scripts/sdg.sh stop
```

确认试管随初始架正确放置、物体在可达范围、无穿透和弹飞。`smoke` 不包含完整 EE／object 字段，不能用它验证任务成功判据。

**交互操作**：主菜单 → 随机化物体位姿 → 记录初始位姿 → 随机一次。需要验证快照／读写通道时，到“全部命令与参数”选择 randomize，启用 verify-snapshot 或 selftest。临时改随机范围只作用于该次操作，不会写入任务 YAML，也不会自动成为后续一键数采的配置。然后进入“采集”，可拒绝使用当前批次参数并选 smoke；待帧数增长后正常结束。建议 smoke 独立成批，不混入训练批次。

### 9.2 完整样本与回放

```bash
./scripts/sdg.sh capture --robot unitree_g1d --task sinopec_test_tube --preset act_train
./scripts/sdg.sh motion --robot unitree_g1d --task sinopec_test_tube --scene default
./scripts/sdg.sh status
./scripts/sdg.sh stop
```

记录实际输出的会话路径，再执行以下命令；将示例 `run_XXX` 换成刚采集的目录。下面保留旧 CLI 的无批次路径示例；菜单新采集应把 SESSION 设置为 `<批次>/raw/run_NNN`，不是任务根下的 run：

```bash
SESSION="$HOME/fasim_data/unitree_g1d/sinopec_test_tube/run_XXX"
./scripts/sdg.sh info "$SESSION"
./scripts/sdg.sh pack "$SESSION" --robot unitree_g1d
./scripts/sdg.sh diag "$SESSION/episode.npz"
./scripts/sdg.sh shots "$SESSION" --segment
```

检查三路图像是否及时更新、关节／末端无 NaN、左右夹爪有闭合、物体字段齐全、动作与图像时间对应。用 SDG 菜单回放刚通过质检的数据；回放时不要同时运行编排或上身推理策略，G1 独立腿部站立策略保持开启。CLI 参数看 `live --help`，状态用 `live-status`，结束用 `live-stop`。

**交互操作**：选择 act_train 批次 → 采集 → 使用本批次参数 → 核对 raw 输出 → 一键起编排 → 等收尾 → 结束采集。随后在“数据工具”依次选择 info、pack、shots、diag；需要裁剪时选 trim，它会实际写出文件。处理结果位于 npz/run_NNN，raw 中的相对链接供旧工具继续读取。完整 episode 有 FK 末端指令，裁剪文件不保留所有 EE/base/相机派生字段，不能混同。

“回放（关节/末端）”会列出当前批次已打包会话；选择驱动方式和关节来源。暂停、继续、停止、查询回放进度可从另一终端的“全部命令与参数”选择 live-pause/live-resume/live-stop/live-status。不要同时给机器人发送编排、回放和推理目标。

回放按 robot/task 的 `replay` 配置控制权、话题和 frame；当前提供 G1、G1D 和 W2 配置，EE 仍来自关节指令 FK。关节模式结束后默认需恢复上身运控才能继续 EE/采集。预检、测试顺序与验收边界见 [回放补充](sdg/SDG_REPLAY.md)，不改变本节采集主线。

### 9.3 批量采集命令

先做 2 轮验收，再扩大到 10 轮。以下命令使用任务配置，显式固定 `every=10`、camera=all。若启用了批次，还需核对该批次绑定的采集预设；训练批次不要选择 smoke，不能仅靠这两个参数补齐完整采集项。

```bash
./scripts/sdg.sh auto --robot unitree_g1d --task sinopec_test_tube \
  --rounds 2 --every 10 --camera all --no-export --dry-run
./scripts/sdg.sh auto --robot unitree_g1d --task sinopec_test_tube \
  --rounds 2 --every 10 --camera all --no-export
# 两轮通过后：
./scripts/sdg.sh auto --robot unitree_g1d --task sinopec_test_tube \
  --rounds 10 --every 10 --camera all --retries 1 \
  --restart-hint-every 5 --no-export
```

`--dry-run` 仍需 Isaac 扩展在线。`--no-export` 保留完整原始帧，方便先筛选再导出；默认自动导出成功后可能清理部分帧。`--restart-hint-every` 只是提醒，不会自行重启 Isaac。轮数不等于成功轨迹数，默认不额外重试，任务失败仍计作一轮；检查 `.capture_failed.json`、最终完成判据和编排 HOME 收尾。

**交互操作：日常一键采集**

1. 仿真和运控已启动，物体处于可信初态；选择本机器人任务的新批次，核对 act_train、every 和默认轮数。
2. 主菜单 → 一键数采。核对任务绑定和实际原始数据目录，首次填 1 轮，确认开头／末尾保留时间，再确认开始。
3. 程序逐轮随机化、采集和编排，结束后裁剪／打包。快捷菜单默认保留全部 raw，不自动导出 LeRobot。自动 HOME 属于任务流程，不等于重置整个场景。
4. 查看“采集/保存完成”和“任务判定：成功／失败／未判定”两个结果，再检查每轮 session.json、motion.log、批次 collection_时间.json 及画面。进入数据工具验收，之后才扩大批次或导出。

批次参数在当前菜单及其子进程生效。另开终端直接运行原有 auto 命令，不会自动继承菜单选择；要操作同一批次，可先显式设 `FASIM_SDG_BATCH` 为已有批次的绝对路径，再核对 robot/task。新批次仍优先通过菜单创建。高级 auto 的参数以它询问的值为准，不自动等同快捷入口的轮数和采样间隔。

自动采集由编排文件负责全部动作（含 HOME），SDG 不根据任务成败插入归位、重置场景或停止批次；旧 `motion.failure_recovery` 不再参与自动采集。默认执行指定轮数，任务失败保留原始数据但不自动导出训练集；用户 Ctrl+C 后保存当前轮并退出。基础设施错误默认记录后继续，只有显式 `--stop-on-error` 才提前结束；`--retries` 默认 0。站立 runner 独立持续运行，SDG 不负责启动或退出它。

自动采集强制 `evaluate_on_stop=true`，等待编排结束再给出结果。插管检查末尾连续 N 帧。W2 顺序放置会锁存中间阶段，最终阶段仍要求末尾连续达标。项目内 G1/G1D 插入均配置 `feedback_failure: continue_nominal`，纠偏越界或不收敛后继续剩余计划下探、松爪、回撤及后续 HOME；TF、连接、无效数据等执行故障仍明确报错，不冒充动作已完成。修改 Isaac 进程内采集代码后须重新启动 Isaac 加载新版。

编排异常会返回非零退出码；退出 0 只代表程序完成，不是任务成功标签。历史“全部成功”提示曾误统计保存完成数，本版已分开显示，旧数据本身的失败标记没有因此改变。

日常调整采集参数、连续批次与原始数据清理作为补充，见 [批次维护](sdg/SDG_BATCH_MAINTENANCE.md#补充连续采集参数与训练数据归档)；长跑变慢的已知证据见 [性能排查](archive/unitree/SDG_CAPTURE_PERFORMANCE_20261204.md)。不需要为使用这些补充重新执行部署主线。

**G1 当前人工值守方式**：回放已验收，采集前相机与字段复核见 [检查记录](archive/unitree/SDG_DATA_ARCHIVE_QA_20261204.md#正式-g1-采集前复核)。恢复可信场景初态并开启站立策略；选择 unitree_g1 → sinopec_test_tube → 新建正式批次，数据根 `~/fasim_data`、预设 act_train、every=10、默认轮数=3。首次在“随机化物体位姿”中记录初始位姿，再用“一键数采”每次采 3 轮，裁剪时间保持 2.0/1.5 秒。等三轮完成后由用户重启 Isaac、重新打开场景并启动站立策略，再选择**同一批次**继续 3 轮；轮次自动递增，不为每组三轮另建批次。组内不 Stop/Play 或退出站立策略。性能修复暂缓；此节只提供人工操作，不启动自动重启或后台采集。

### 9.4 批量数据工具与删除

数据工具 → “批量处理 / 多选删除 / 删除整个批次” → 选择 pack、trim、info、shots、diag、fk 或 bench → “当前批次全部”或“多选会话”。先 pack 再做依赖 episode 的检查。每轮分别记录结果，汇总保存在 tools_时间.json；跳过或失败不代表处理成功。

删除选中会话会删除 raw/run_NNN 和对应 npz/run_NNN，要求输入 DELETE；删除整个批次要求输入 DELETE 加批次名，包含导出的 LeRobot 数据。菜单删除会记录编号上限，后续继续递增，不补洞、不重排。直接从文件管理器删除不保证更新编号记录。

不按任务失败自动删数据。删除 raw 不会从已有 LeRobot 数据集剔除该 episode，需要另导出新数据集。历史原始帧已裁剪的会话禁止批量重新 pack/trim，以免覆盖完整产物。完整性筛选允许单相机、不同相机尺寸不同以及无相机的状态样本；这不代表这些样本满足当前 ACT 训练输入要求。详见 [相机导出检查](sdg/SDG_DIAGNOSTICS.md)。

**验收 C**：随机化、短样本、完整样本、回放、小批量分别通过，且原始帧可追溯。

## 10. 导出 LeRobot 数据集

### 10.1 准备可复现的环境

```bash
cd ~/lerobot_ros2
./init.sh setup-train-env
./init.sh setup-infer-env  # 仅在线推理需要
```

第一条创建独立环境并安装 Torch 2.7.1/cu128、LeRobot 0.5.1；第二条给该环境补齐本地 ROS interface、composer 配置读取和机器人／相机插件。只做 SDG 导出或离线训练时执行第一条即可。

composer 的包声明仍约束 NumPy 1.x；推理只复用其配置模块，本入口用 `--no-deps` 安装本地接口包，避免把训练环境降回 NumPy 1.x，也避免从 PyPI 安装 ROS 消息包。这是现阶段兼容方案，不能把整个 composer 的 NumPy 2 支持视为已完成。

```bash
env -u PYTHONPATH .venv-train/bin/python - <<'PY'
import importlib.metadata as m
import numpy, torch
print('numpy:', numpy.__version__, numpy.__file__)
print('torch:', torch.__version__, 'cuda:', torch.cuda.is_available())
print('lerobot:', m.version('lerobot'))
PY
```

参考机为 NumPy 2.2.6、Torch 2.7.1+cu128、LeRobot 0.5.1。训练和离线导出清除当前进程的 ROS `PYTHONPATH`；在线推理则必须 source ROS，见第 12 节。

### 10.2 先筛选，再导出

任务目录传给 `export` 会收集其中的会话，不只是刚才 10 轮。下面保留历史命令作为参考；现在任务根可能包含多个批次及基准归档，日常请用当前批次的 raw 目录作输入、该批次 lerobot 下的新目录作输出，不直接导出整个任务根。若有历史批次，先整理成独立待导出目录，或逐条导出；不要混入 smoke、不同相机参数或另一机器人数据。自动过滤会跳过显式失败／损坏会话，但历史手工数据仍要人工检查任务结果。

以下目标使用新名字，保留既有 v2 数据集：

```bash
cd ~/FaSim-Isaac/exts/fasim.replicator.sdg
env -u PYTHONPATH ./scripts/sdg.sh export \
  "$HOME/fasim_data/unitree_g1d/sinopec_test_tube" \
  --out "$HOME/lerobot_datasets/unitree_g1d_tube_repro" \
  --repo-id unitree_g1d_tube_repro --robot-type unitree_g1d \
  --fps 20 --action-space ee_absolute_gripper \
  --lerobot-python "$HOME/lerobot_ros2/.venv-train/bin/python" -y
env -u PYTHONPATH ./scripts/sdg.sh export-check \
  "$HOME/lerobot_datasets/unitree_g1d_tube_repro" \
  --repo-id unitree_g1d_tube_repro --video-backend pyav \
  --lerobot-python "$HOME/lerobot_ros2/.venv-train/bin/python"
```

不要用 `--allow-mismatch` 掩盖批次不一致，也不要无意加 `--overwrite`。没有完整原始相机帧的旧包不能凭 `episode.npz` 还原三路视频。

该 G1D 推理链路要求 `ee_absolute_gripper`：16 维双臂末端绝对位姿（位置及 xyzw 四元数）加左右夹爪开关量，0 为闭合、1 为张开。默认 `absolute` 是关节指令，不能拿来喂当前末端推理接口。换机器人后必须重新核对动作 frame、顺序和夹爪语义。 W2在2026-12-06首次抽检发现旧夹爪导出推断不适用RG75：原始指令有开合，导出却全为张开；同时需要明确USD world到运控原点的转换。现已通过通用export配置修复，50轮数据通过重新导出与核验；详见[W2导出质检](archive/w2/collection/W2_SDG_EXPORT_QA_20261206.md)。旧错误QA集不可训练，不能因采集成功就跳过动作语义验收。

**带力反馈的夹爪要按抓取阶段验收。** W2 抓住方块时，限力后的关节目标约为 23.17 mm，按最近端点会被误判成张开。接力任务使用[导出配置中的 `open_tolerance`](sdg/SDG_EXPORT_CONTRACT.md#接触后限力的二值夹爪)。对照 `session.json` 的左右提起、交接和最终释放帧检查动作标签。`export-check` 通过只能说明数据可读且基础统计正常。切换配置后用新批次复测，历史快照仍按采集时的配置解释。

当前 `export-check` 支持 `--video-backend pyav`，默认也为 PyAV，与参考训练一致。本机默认 TorchCodec 曾因与 Torch 的二进制不兼容导致检查失败；这不代表视频文件损坏。

**交互操作**：数据工具 → export → 选择“一轮”或“当前批次全部会话” → 选择 action 语义 → 确认批次 lerobot 下的输出目录。G1D 当前基准选 ee_absolute_gripper，不沿用列表默认的 absolute。不要开启覆盖来复用训练基准目录。整批导出依然要检查实际候选，不替代人工质量筛选。

导出后到“全部命令与参数” → export-check，输入新数据集目录、`.venv-train/bin/python`、pyav 并确认执行。export 读取原始 frames，不自动使用 episode_trimmed；若需要仅训练裁剪片段，必须另核导出实现，不能以裁剪文件存在来推断训练数据已裁剪。菜单进程也应使用正确的导出 Python；隔离环境要求与上述命令相同。

### 10.3 已有 G1D v2 基线

| 项目 | 核对值 |
|---|---|
| 数据集 | `~/lerobot_datasets/g1d_tube_v2`，LeRobot v3.0 |
| 数据量 | 131 episodes，83,420 frames，20 fps |
| 状态／动作 | 32 维关节状态／16 维 EE＋夹爪 action |
| 图像 | head、wrist_left、wrist_right，640×480 |
| 训练产物 | `~/act_runs/g1d_tube_v2_80k` |
| 最后 checkpoint | `checkpoints/last → 080000` |

本机 v2 实体已归档至 `~/fasim_data/unitree_g1d/sinopec_test_tube/archive_g1d_tube_v2_80k/lerobot/g1d_tube_v2`，表中旧路径是兼容链接。新电脑不会自动拥有该目录或链接，需接收数据与完整 checkpoint，并将下面的 dataset.root／--dataset 改为实际位置；它们不在代码仓库内。

新采集数据不会自动与该基线相同。数据还保存 EE 和物体等诊断字段，不等于策略一定消费所有字段；以模型和推理观测构建为准。

## 11. ACT 训练 80k

以下命令以已验证的 v2 数据集为输入，输出到新目录。新数据改 `dataset.repo_id` 和 `dataset.root` 两项，输出目录也另起名字。

```bash
cd ~/lerobot_ros2
env -u PYTHONPATH .venv-train/bin/python -m lerobot.scripts.lerobot_train \
  --dataset.repo_id=g1d_tube_v2 \
  --dataset.root="$HOME/lerobot_datasets/g1d_tube_v2" \
  --dataset.video_backend=pyav \
  --dataset.image_transforms.enable=false \
  --policy.type=act --policy.device=cuda --policy.use_amp=false \
  --policy.chunk_size=100 --policy.n_action_steps=1 \
  --policy.optimizer_lr=0.00001 --policy.optimizer_lr_backbone=0.00001 \
  --policy.optimizer_weight_decay=0.0001 --policy.push_to_hub=false \
  --batch_size=8 --num_workers=4 --steps=80000 --seed=1000 \
  --save_freq=10000 --log_freq=200 --eval_freq=0 --wandb.enable=false \
  --output_dir="$HOME/act_runs/g1d_tube_v2_80k_repro"
```

参数以已有 `080000/pretrained_model/train_config.json` 为依据。首次可把 steps／save_freq 改为 20、输出另存 smoke 目录，只验证数据、GPU 和反向传播链路，不能用这份 smoke 权重验收任务成功。正式训练前确认磁盘与显存；训练中 loss 下降不能替代闭环测试。

结束检查：

```bash
readlink -f ~/act_runs/g1d_tube_v2_80k_repro/checkpoints/last
ls ~/act_runs/g1d_tube_v2_80k_repro/checkpoints/last/pretrained_model
```

保存数据版本、训练配置、权重、归一化参数和环境版本，不只复制 `model.safetensors`。续训应使用当前 LeRobot 的 resume 参数并指向原配置，不向已有输出目录重新发起一轮新训练。

**菜单到训练的交接**：SDG 菜单负责采集和导出，不启动训练。把已通过 export-check 的 `<批次>/lerobot/<数据集>` 填入上述 dataset.root，保持训练动作语义和配置一致，再在训练终端运行原命令。

### 11.1 短训练与离线评估

W2 的 20 步冒烟、72 轮训练／8 轮留出的 500 步短训练及 checkpoint 重载已于 2026-12-06 通过，结果、命令和限制见 [W2 短训练验收](archive/w2/training/W2_ACT_SMOKE_20261206.md)。这证明本机训练链路可运行，不代表 W2 策略已通过仿真闭环。

- 离线训练不需要 Isaac、ROS 运控或相机话题。当前同时安装 ROS 插件的 `.venv-train` 在清理 `PYTHONPATH` 后，插件自动发现可能打印缺少 `rclpy` 的异常日志；LeRobot 0.5.1 会捕获这些导入异常。本次训练正常结束，但仍须检查实际退出码和 checkpoint，不能把所有 ERROR 都当作可忽略。
- 检查收敛迹象时，不能只看 ACT 的总 loss（含 KL 项）。固定离线样本，使用 `policy.eval()`、checkpoint 自带预处理／反归一化、真实图像和关节观测，对比初始模型、均值基线和多个 checkpoint 的动作误差。预测输入不含未来 action；100 帧动作块末尾的 padding 不参与指标。
- 除归一化误差外，分别报告左右 EE 位置误差、四元数归一化后的符号不变角误差、夹爪开闭指标；首动作与整个动作块分开。离线角度指标中的归一化不意味着模型原始输出就是单位四元数，也不意味着闭环部署处理已验收。
- 用 `--dataset.episodes='[0,1,...]'` 可选择训练回合；训练和评估应按完整 episode 分开。**当前 0.5.1 的回合筛选不会自动重新计算数据集级归一化统计**：若使用完整导出集的 `meta/stats.json`，只能称诊断留出集；严格独立验证还需在训练回合上单独拟合统计并固定到评估流程。
- 当前 ACT 实际消费 `observation.state` 和视觉特征；自动登记在配置中的 `observation.ee`、`observation.objects.*` 不会自动拼入机器人状态。换模型后应重新核对，不能把这一行为推广到所有策略。

### 11.2 W2 训练基线与四元数检查

W2 使用修正后的 110 回合、102,044 帧训练 ACT 80k，完成 8 个 checkpoint 和离线重载。早期 80 回合版本已退役。详见[训练记录](archive/w2/training/W2_ACT_110EP_80K_20261207.md)。2026-12-17 的新装配回归只验编排和采集。

检查动作四元数时，除单位范数外还要逐回合、分左右手检查相邻符号连续性。新数据按[导出契约](sdg/SDG_EXPORT_CONTRACT.md)显式配置，已有数据可用 `sdg.sh derive-lerobot` 派生新版本，保留源数据并复核统计量、视频和加载结果。G1/G1D 默认行为保持不变。

## 12. 在仿真中闭环推理

本节保留原有 G1D 试管工作区的推理操作。以下 examples 路径仅适用于该历史配置。新项目的编排布局与验证见第 7 节。

本节使用正式推理入口。下方 import/topic 检查用于首次部署或排障，日常只需 source ROS、运控工作空间和训练环境，再运行 inference 命令。历史故障与本机调试配置见[归档索引](archive/README.md)。

### 12.1 启动前检查

先复现第 5 节资产／运控，再确认三路 ROS 图像。场景初态、机器人关节、末端和相机定义应与训练数据一致。关闭编排与回放，不能同时给机器人发送目标。

移动相机还要对齐控制模式和时序。W2的HEAD_GAZE依据双手中点自动注视，EE策略仍可沿用；但当前推理入口不执行项目task_queue，也未显式设置/确认采集阶段的BODY_LOCK和HEAD_GAZE。不要将数据导出通过当作部署视角已对齐，也不要只在推理时锁头。先统一腰高、头姿、模式与准备/归位阶段，再做有界的已录制EE目标回放。已核实的控制器行为、入口缺口和验收边界见[W2头相机与EE审计](archive/w2/training/W2_HEAD_CAMERA_EE_AUDIT_20261207.md)。

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
for cam in head_camera left_hand_camera right_hand_camera; do
  timeout 8 ros2 topic hz "/$cam/rgb"
done
ros2 control list_controllers -c /controller_manager
```

`topic hz` 用 timeout 停止会返回超时退出码，重点看期间是否有更新频率。推理使用 ROS 图像，三个 topic 要与机器人 profile、训练图像 key 一一对应；裁剪、视场和相机位置也必须一致，不能只看分辨率。

在新终端检查实际 import，再运行：

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/lerobot_ros2/.venv-train/bin/activate
export LEROBOT_ROS2_DISABLE_CV_BRIDGE=1
python - <<'PY'
import numpy, torch, rclpy, lerobot_robot_ros2, lerobot_camera_ros2
print(numpy.__version__, numpy.__file__)
print(torch.__version__)
PY
cd ~/lerobot_ros2/examples/IsaacSim
set -o pipefail
PYTHONUNBUFFERED=1 python inference.py \
  --workspace "$HOME/FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/motion/G1D" \
  --robot unitree_g1d --task pick_tube_full \
  --dataset "$HOME/lerobot_datasets/g1d_tube_v2" \
  --train-config "$HOME/act_runs/g1d_tube_v2_80k/checkpoints/last/pretrained_model" \
  --n-action-steps 100 --hz 20 --clock wall \
  2>&1 | tee /tmp/g1d-tube-infer.log
```

先用原有 v2／80k 验证环境，再改为新数据和新 checkpoint，避免把环境问题与训练问题混在一起。实际 Python 必须是 `.venv-train`，NumPy 来自该环境且为 2.x。这里显式关闭 cv_bridge，使用相机插件内的图像转换路径；ROS 消息仍来自已 source 的 workspace。

### 12.2 理解这条命令的行为

- 当前入口始终不复位场景。开始前由人准备正确初态；传旧的 `--no-reset` 不会增加复位功能。
- 当前 bringup 会设置双臂控制、关闭 HOME joint reference 并锁底盘。这个基准是固定底盘的双臂任务，不能据此宣称已验证移动操作策略。
- checkpoint 中训练 `n_action_steps=1`，既往成功推理覆盖为 100。100 步在 20 Hz 下约 5 秒，每段执行后再更新策略观测；这是分段反馈，不是每 50 ms 都重新预测。
- 100 是该基准的经验值，不是所有 ACT 策略的要求。换任务要重新测反馈延迟和动作连续性，不能把“低于某帧数必失败”写进平台规范。
- `--clock wall` 是历史成功配置。仿真速度变化时要观察实际 RTF 和控制节拍，不要默认墙钟与仿真时间相同。

**验收 D**：初始观测与动作维度一致、三相机持续更新、夹爪能真实夹持、完成抓取／交接／插入，日志无持续超时或掉帧。用多次不同初态记录成功数／总数，保留失败视频；单次成功与训练 loss 都不能替代成功率。

**菜单到推理的交接**：结束 SDG 采集、编排和回放，恢复场景初态，然后从推理终端运行本节命令。不要把“回放”当成策略推理；回放执行已有轨迹，推理根据观测运行模型。新批次只改变数据路径，不会自动匹配 checkpoint。

## 13. 双足人形专章：G1 站立策略

### 13.1 适用范围与仓库

需要腿部站立策略的机器人先厘清控制权：哪组关节归运控、哪组归策略、哪些由 USD 驱动保持。以下仅为 G1 示例，不能直接套到其他双足型号。

```bash
cd ~
git clone -b main git@github.com:fiveages-sim/robot-policy-deployment.git "$HOME/robot-policy-deployment"
cd ~/robot-policy-deployment
uv python install 3.11
uv venv --python 3.11
env -u PYTHONPATH uv sync --locked
```

2026-12-17 回归机使用 `d6253cc`（G1 优化），当日远端 `main` 为 `8c05781`。新机先确认所用版本包含相应站立策略修复，再按本节验收。

外部 runner 用 Python 3.11，通过 `127.0.0.1:18791` 与 Isaac 行为脚本连接；不 source ROS，不把外部 venv 装进 Isaac。

### 13.2 资产与控制权

G1 场景为前述项目下的 `env/G1/room.usda`，articulation 根为 `/World/G1/G1_Lower/pelvis`。启用 `omni.behavior.scripting.core`，检查 `/World` 的 `OmniScriptingAPI` 和脚本绑定：

```usda
uniform asset[] omni:scripting:scripts = [@../../../../../../../robot-policy-deployment/src/g1_policy_deployment/isaac_sim/g1_sim_controller.py@]
```

约定 `~/FaSim-Isaac` 与 `~/robot-policy-deployment` 为同级目录，站立仓库必须使用 `robot-policy-deployment` 这个名称。当前 G1 场景已改用跨仓库相对脚本引用，不绑定用户名；若修改仓库布局，需要重新设置脚本绑定。换 articulation 根还要核对控制脚本的 `ROOT`。

G1 内部 ROS 节点使用 `split_body`、`enableBody=false`、`ocs2_arm_controller`、`isaac_waist.info`。腿／腰在 `isaac_sim` 描述中只提供 state，防止与站立策略争抢指令。G1 SDG 实际 DOF 为 33，不是产品宣传的关节数。

G1 的关节根位于 `G1_Lower`，两只 Dex1 的关节位于同级的 `G1_Arms`。若 `joint_state_broadcaster` 报 `left_gripper_joint/position` 不可用，核对 `EE_Left`、`EE_Right` 选择、合成后的关节路径和生成的硬件接口。FaSim 在双侧末端变体所在祖先下仅有当前关节根时，才扩大末端扫描范围。保留骨盆 `targetPrim`，不要硬编码夹爪类型或关闭被动末端过滤。Play 后应能看到左右夹爪控制器激活，且 `/joint_states` 包含两侧主动关节。

本任务采用 Unitree 策略控制 12 个腿部关节，腰由当前驱动配置保持；NVIDIA Balance 控制腿加腰且使用显式 PD，不能不改规划假设就替换进固定腰的 OCS2 配置。

### 13.3 启动和结束顺序

1. 打开 G1 场景，确认变体、脚本和接口配置，保持 Stop。
2. 等 Isaac 打印 `SIM CONTROLLER WAITING`。
3. 在策略终端执行：

```bash
cd ~/robot-policy-deployment
env -u PYTHONPATH uv run --locked python -m g1_policy_deployment.policies.unitree.policy_runner
```

4. runner 首条有效命令触发播放；确认站立稳定、内部运控 active，再测双臂与夹爪。
5. 按第 9 节先新建独立批次；下面保留 CLI 示例，若从另一个终端执行需显式指定批次。任务 YAML 的 `output.dir` 保持留空；复用当前 Isaac 时，`FASIM_SDG_RUNTIME` 仍指向该实例的 socket 目录。在另一个终端执行正式入口，先验一轮，再扩到 2—3 轮：

```bash
cd ~/FaSim-Isaac
./exts/fasim.replicator.sdg/scripts/sdg.sh doctor
./exts/fasim.replicator.sdg/scripts/sdg.sh auto \
  --robot unitree_g1 --task sinopec_test_tube \
  --rounds 1 --every 10 --camera all --no-export
```

此阶段验收“站立 runner 持续工作、编排执行动作、采集结束并归位”，不要求插管成功。失败轮保留原始数据用于排障，不导入成功训练集；不能把 `Task queue completed` 当作插管成功。
6. 收工先在 runner 终端 Ctrl+C，等待 `Session drive parameters restored`，再 Stop。若仍出现 `RELOAD/RESET SCENE REQUIRED`，重新加载场景后再连接。

当前记录中 physics-view 重建后重附着、冻结站立观测的手臂通道、手动 Stop 的失败锁定处理已有后续修复，不能沿用早期“永久未修”的结论；但仍需确认新电脑拿到了对应代码。

**交互操作**：站立 runner 启动并稳定后，另开正式 sdg.sh，选 unitree_g1 → sinopec_test_tube → 新建批次 → 一键数采，先 1 轮。SDG 菜单不负责启动或停止站立 runner；结束采集和编排后，仍按上面的策略终端退出顺序收工。

### 13.4 G1 特有验收

除通用验收外，还要记录骨盆／机体漂移、物体查询时刻与下发时刻的坐标一致性。站立稳定不代表插管精度足够。已记录失败包括交接掉管、规划静默期无反馈超时，以及单轮 replan 在机体摆动后的误差。

SDG 已保留逐帧基座反解的 FK 标签处理；被回退的 composer `align_segments` 和 interface 超时补丁不能作为现有能力。不要用调整试管几何原点或放宽成功阈值掩盖机体漂移。G1 的训练／推理部署需保持站立策略和基座语义一致，另做验收；本次不标为 ACT 闭环已完成。

当前 G1 资产已统一 ReadSimTime 的 resetOnStop，interface 按 TF 边检测时间回退。项目启用可选反馈插入：接近孔口上方 1 cm，最多两次修正（feedback_gain=0.45），一次下探后按原精度要求验收，再松爪。G1D 保持原流程。技能参数在 composer 的 SKILLS_REFERENCE.md，实际 G1 值在 project YAML；不要把示例参数设成平台默认值。

初始倾斜和动作晃动仍存在；这不是持续 world 保持控制。本版 G1 两轮一键采集及 G1D 两轮回归均通过，不构成长期成功率或 G1 ACT 验收。物理句柄失效曾发生，不能声称已根治。遇到持续 TF 重建或 runner 断开仍需查日志，详见 [TF 与插入记录](archive/unitree/G1_TF_INSERT_VALIDATION_20261203.md)。

## 14. 排障与交接检查

重装或切换 Isaac 后，先检查 `./init.sh --check-sdg` 显示的安装路径和 Kit 名称。运行 `sdg.sh doctor` 后确认指令 socket 有响应，空闲时 `armed: False` 正常。若日志中另有 `isaacsim.robot_motion.pink` 导入 Pinocchio 失败，分别核对该可选扩展和 SDG 的加载状态。本次空场景中 SDG 仍正常响应，需要 Pink 的任务须另行处理依赖。

| 现象 | 先检查 |
|---|---|
| Play 后无内部运控 | ROS 变体、扩展是否启用、节点 prim／workspace、`isaac_sim` 硬件 |
| 缺关节或加载了另一机器人 | 残留 robot_state_publisher、实际 `/robot_description`、缓存和命名空间 |
| 改完 info 仍像旧配置 | 是否构建／source 正确 install；是否重启；当前 emit 与 OCS2 缓存是否对应 |
| 7447 被占用 | `ss -ltnp` 查监听者；run.sh 可复用已有 router，不要杀掉同事共用的进程 |
| SDG doctor 连不上 | 扩展状态、两端数据根／runtime、socket 所属 Isaac 实例 |
| 查询物体或抓取点失败 | 两类仿真服务、prim 存在性、动态刚体、TF／TCP frame |
| 一键编排退出 0 却没插入 | 完成判据、编排日志、实际物体状态；退出码不作为成功标签 |
| G1 重播后持续 TF buffer 重建 | 比较 world→base 与关节 TF 时间，核对 ReadSimTime 的 resetOnStop；当前资产已修正；旧副本、未重载场景或另一 TF 发布者仍需排查 |
| 站立策略断开并要求 reload/reset | 看物理句柄和驱动恢复日志，恢复场景后按 Stop→runner 顺序重试，不直接循环重连 |
| 推理看不到相机 | ROS Camera 变体、三路话题、profile 映射、NumPy／cv_bridge 路径 |
| 检查视频报 TorchCodec 符号错误 | 先按训练配置用 PyAV；不要重采数据或盲目升级整个环境 |
| source 提示某包 local_setup 缺失 | 工作空间 install 残留；确认该包是否必需并重建，不把日志警告隐藏掉 |

不要把全局 `pkill -9` 或删除整个 `/tmp` 当成排障步骤。先定位自己启动的进程，回到原终端正常退出；仅在确认为缓存失效时清理当前机器人对应缓存。新版 emit 缓存会保留 planning URDF 副本并拒绝缺失文件的旧命中。

交接最少保留：父仓和子模块 SHA、未提交补丁说明、场景及模型、SDG／编排配置、实际 workspace、成功原始样本、数据集、完整 checkpoint、运行命令、成功与失败日志、每个验收点的结论。新机器人优先改配置；只有字段或接口无法表达需求时才改源码，并补回归验证。

本文依据：当前本地实现、G1D v2／80k 训练产物，以及[原始踩坑记录](https://lcnnwa8es0bc.feishu.cn/wiki/T5JowIMBpiemfPkSu0lcVHRMnjb)。原记录保留历史实验顺序，本文按最终代码状态整理；历史记录中的假设、建议和已回退实验不作为已完成能力。

## 继续排查

- 菜单与样本处理见[批次操作](sdg/SDG_INTERACTIVE_BATCHES.md)、[批次维护](sdg/SDG_BATCH_MAINTENANCE.md)和[诊断](sdg/SDG_DIAGNOSTICS.md)。
- 任务判定与物理表现不一致时，检查 `session.json` 的 `done_checker` 和录制物体位姿，再看完整编排日志。退出码 0 仅说明编排正常退出。
- 回放或推理出现滞后时，区分上游 EE 参考、驱动关节目标 FK 和实测末端，参见[控制层级对照](archive/w2/inference/W2_CONTROL_LAYER_AUDIT_20261209.md)。控制器内部采集和带时标发送器属于历史实验。
- 按机型、问题和日期查阅[历史索引](archive/README.md)。归档中的机器路径和旧命令仅用于复盘。
