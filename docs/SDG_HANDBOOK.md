# SDG 数据平台部署与交接手册

> 阶段性工作手册，持续迭代中。W2全新ACT任务已完成采集、导出及训练链路验证；EE执行一致性、在线策略成功率和多机型推理交接仍待验收，不能将本手册视为最终版。
版本：v1.1，2026-12-03（配置接入与小批量验收版）。主线：G1D 类轮式人形机器人，从环境配置到 ACT 仿真闭环。

最新回归：G1、G1D 各两轮一键采集通过，数据检查见 [本版验收](SDG_RELEASE_QA_20261203.md)；其中 G1D 第一轮目标架被推移，保留作诊断样本，暂不作为标准训练示范。G1 反馈插入是任务层修正，不代表持续世界系控制或 ACT 已验收。

本文面向已经有一部分仓库、机器人资产或运控的开发者。先判断缺哪一层，再从对应章节开始。新电脑按第 1—12 节执行；接新机器人重点看第 3—8 节；双足机器人另读第 13 节。已有配置先检查，不要重新安装整套环境。

验证范围必须分清：G1D 的 ACT 采训推闭环有既往成功记录；G1 已完成编排与数据采集，不等于完成策略闭环。本次整理核对了代码、飞书记录和本机数据产物，并做了分项在线复测；各次验证范围见附录，不表示所有机器人或任务都已验收，也未重新训练80k。

## 阅读索引

| 你要做什么 | 查哪一节 |
|---|---|
| 新电脑部署／已有环境问诊 | 0—2 |
| 新对话通过 skill 接入已有新场景 | 0.1，按配置工作流推进 |
| 新机器人资产、description、内部运控 | 3—5 |
| 注册 SDG 任务、选择机器人／任务／批次 | 6 |
| 项目级编排配置与一键启动 | 7—8 |
| 手动采集、一键采集、随机化、质检和回放 | 9 |
| 批量处理、删除 run／批次 | 9.4 |
| 导出与检查 LeRobot 数据 | 10 |
| ACT 训练与仿真推理 | 11—12（独立入口，不在 SDG 菜单内） |
| 双足站立与控制权 | 13 |
| 故障、历史实测、待开发方案 | 14 与附录 A |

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
python3 .cursor/skills/fasim-sdg-onboarding/scripts/inspect_env.py \
  --fasim "$HOME/FaSim-Isaac" --lerobot "$HOME/lerobot_ros2" \
  --ros-ws "$HOME/ros2_ws" --isaacsim "$HOME/isaacsim"
```

此命令不安装、不切分支、不启动机器人。静态文件齐全后，还要完成后面的运行验收。

### 0.1 在新对话中接入自己的任务场景

Cursor 中调用 `.cursor/skills/fasim-sdg-onboarding/SKILL.md`；其他智能体也可以直接读取该文件。不要求带入旧聊天记录。可使用下面的任务描述，填写已知信息，未知项交给 skill 先检查：

> 使用 fasim-sdg-onboarding。已有场景在 `<project>/env/<model>/room.usda`，机器人是 W2（说明实际手型），运控使用 `<workspace>`。目标是让机器人完成 `<任务步骤与成功条件>`，并通过 SDG 菜单采两轮。先只读问诊，判断缺哪些配置；复用现有全身运控与编排技能，在 project 内创建任务包并接入 SDG。只做配置接入，不修改公共源码。交付项目内的接入状态记录和下一步菜单操作。

智能体应先核对版本、场景、控制权、frame/TCP、相机与物体，再补问任务意图和底盘是否参与；不应直接重装环境或复制 G1 的数值。具体目录、已有编排技能的发现、静态加载与分层验收见 [新项目配置工作流](../.cursor/skills/fasim-sdg-onboarding/references/new-project.md)。项目内 `SDG_ONBOARDING.md` 保存配置映射、通过项和未完成项，下一次对话据此继续。

接入能否完全靠配置取决于当前能力。普通既有技能组合可以；当前 done_when 支持原插管几何检测及 opt-in placement_sequence 顺序放置检测。其他任务可先做手动采集/编排和人工验收，不能伪装成已具备自动成功检测，也不为完成接入擅自改平台代码。

## 1. 拉取仓库并核对分支

### 1.1 新电脑拉取

准备 Git、Git LFS 和内部仓库访问权限。目录已存在时跳过 clone，先查 `git status --short --branch`。

```bash
cd ~
git clone -b feature/ros2-control-node git@github.com:fiveages-sim/FaSim-Isaac.git
git clone -b feature/uv git@github.com:fiveages-sim/lerobot_ros2.git
git clone -b main git@github.com:fiveages-sim/open-deploy-ws.git ros2_ws
git clone -b main git@github.com:fiveages-sim/fa-py-libraries.git
```

### 1.2 当前配套分支

以下是本次交接基线，不要求子模块先合入 main。更新时让子模块检出对应分支的最新提交，并记录实际 SHA；不能只更新父仓。团队验证通过后，由提交父仓的人记录新的 gitlink。

| 仓库／目录 | 配套分支 | 本机基线 SHA（缩写） |
|---|---|---|
| FaSim-Isaac | `feature/ros2-control-node` | `38bbe032059e`（本版文档提交前的功能基线） |
| FaSim 的 `robots` | `feature/fix-newton` | `8e973dc070b9`，仍有本地子模块差异 |
| `environment/fa-project-usd` | `feature/sinopec-test-tube-picking` | `edbd514f56d1` |
| lerobot_ros2 | `feature/uv` | `fc7c7c832ed9` |
| lerobot 的 composer | `main` | `0f01ee4d048a` |
| lerobot 的 interface | `main` | `a25080607823`（含远程融合） |
| G1 站立策略 robot-policy-deployment | `main` | `d6253cc`（本地领先跟踪远端 1 提交） |
| ros2_ws | `main` | `9723c3692c14` |
| `src/arms_ros2_control` | `main` | `b57d16730f99`，有本地差异 |
| `src/ocs2_ros2` | `ros2` | `c6dd39476e29` |
| `src/robot-descriptions` | `feature/agilex` | `ba515d8ad919`，有本地差异 |
| description 的 `humanoid/Unitree` | `feature/g1-isaac-control` | `c5aff8051fdd` |
| description 的 `common` | `main` | `0e8d624e7b1f` |
| `ocs2_wbc_controller` 嵌套子模块 | `main` | `c91239ef642f` |

上表为本版文档提交前的功能快照，不代表这些提交及嵌套改动已全部推送。Unitree description 的 c5aff8051fdd 之上仍有 mobile_base_tcp.info 本地修复，ros2_ws 父仓也有差异；本轮不处理这些仓库。robots 的其他机型嵌套改动保留，不属于 G1 交付。交接人须核对实际发布 SHA/补丁；先发布所需子仓/独立仓，再发布父仓指针，只 push 两个父仓不会自动发布依赖。

FaSim 用 `bash init.sh` 的“初始化仓库”菜单选择所需资产，包括 `robots`、`environment/fa-project-usd` 和场景引用的环境库。私有项目资产不一定在默认勾选范围内。初始化后，在干净的新目录切换分支：

```bash
cd ~/FaSim-Isaac
git -C robots fetch origin feature/fix-newton
git -C robots switch feature/fix-newton
git -C robots merge --ff-only origin/feature/fix-newton
git -C environment/fa-project-usd fetch origin feature/sinopec-test-tube-picking
git -C environment/fa-project-usd switch feature/sinopec-test-tube-picking
git -C environment/fa-project-usd merge --ff-only origin/feature/sinopec-test-tube-picking
git -C robots lfs pull
git -C environment/fa-project-usd lfs pull
git submodule status --recursive
```

这只把同一开发分支快进到远端提交，不合入 main。已有本地开发提交或未提交资产时先核对差异，不能强制覆盖。分支不存在时使用 `git switch --track origin/对应分支`。`submodule status` 的 `+` 是实际 HEAD 与父仓 gitlink 不同，源码是否有改动要进入子模块另查。

lerobot 的 interface、composer 按父仓 gitlink 初始化。不要执行“所有子模块更新到 main”来修复 SDG 环境。旧 align_segments／超时实验已回退；当前需要父仓记录的 interface TF 修复与 composer 可选反馈插入版本，不要把两代实现混淆。

**通过标准**：仓库可访问、LFS 文件不是指针文本、场景引用存在、关键嵌套仓库版本已记录。

## 2. 初始环境配置

### 2.1 Isaac 与 ROS 工作空间

参考环境为 Ubuntu 24.04、ROS 2 Jazzy、Python 3.12。Isaac 要求 6.2.0 或以上；本机具体为 `6.2.0-rc.14`，升级版本后需要重新验收扩展，不能理解为所有后续版本已经验证。

在 FaSim 根目录执行 `bash init.sh`：先用菜单 4 准备与 Isaac 匹配的 Jazzy underlay，再用菜单 5 安装本地扩展。菜单安装应包含：

```text
fasim.steering.nodes
fasim.ros2.nodes
fasim.replicator.sdg
```

Isaac 重装或升级后重新安装扩展。检查：

```bash
cat ~/isaacsim/VERSION
test -f ~/FaSim-Isaac/isaac_jazzy_ws/install/setup.bash && echo 'underlay OK'
for ext in fasim.steering.nodes fasim.ros2.nodes fasim.replicator.sdg; do
  readlink -f "$HOME/isaacsim/extsUser/$ext"
done
rg 'fasim\.' ~/isaacsim/apps/isaacsim.exp.full.newton.kit
```

路径存在只说明安装位置正确，还要在启动日志／Extension Manager 确认启用。必须有 `isaacsim.ros2.control`、ROS bridge、仿真控制和 Replicator。

新运控工作空间初始化并源码编译（已有仓库不重复 init_repo）：

```bash
source /opt/ros/jazzy/setup.bash
source ~/FaSim-Isaac/isaac_jazzy_ws/install/setup.bash
cd ~/ros2_ws
bash init_repo.sh --private --ocs2=source --arms=source --common=source
git -C src/robot-descriptions switch feature/agilex
git -C src/robot-descriptions submodule update --init -- common humanoid/Unitree
git -C src/robot-descriptions/humanoid/Unitree switch feature/g1-isaac-control
# 此处核对第 1 节版本，再构建；不要在切分支后无差别 update 覆盖它们。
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

上面的 `--packages-up-to` 只构建指定包及其依赖闭包，不扫描构建所有业务包。本机 G1/G1D 组合解析为36个包，colcon/CMake会增量处理未变化部分。新机器人替换两个 Unitree description 包和夹爪 description，保留其实际需要的 controller、robot_common_launch、arms_target_manager；若新机器人还有自定义硬件或控制包，将它加入末端包列表。不要用 `--packages-select` 假设依赖已经编译。

修改 xacro、YAML、info 后，在已 source ROS/Isaac underlay 的新终端进入 ros2_ws，直接重跑上面这一条 `colcon build` 即可，不需要重新初始化仓库或全量清理。完成后 `source install/setup.bash`，用 `ros2 pkg prefix` 检查来源并重启 Isaac。该命令是正式配置流程，不依赖额外 tools 脚本。

这些包应来自本次工作空间。不要复制另一台机器的 build／install。构建内存不足可加 `--executor sequential`。普通终端未找到 `isaacsim_ros2_control` 不必直接判失败，该插件由 Isaac 内部扩展提供。

### 2.2 Isaac 启动配置

编辑本机文件 `FaSim-Isaac/config/fa_sim.local.conf`，保留其他已有项：

```bash
ISAACSIM_DIR="${HOME}/isaacsim"
RUN_PHYSICS_BACKEND=newton
RUN_KIT_PROFILE=newton-physx
RUN_SET_CPU_PERFORMANCE=auto
RUN_ROS2_WS="${HOME}/ros2_ws"
RUN_ISAAC_ROS_WS="${HOME}/FaSim-Isaac/isaac_jazzy_ws"
```

用 `./run.sh --help`、`./run.sh --list-kit-profiles` 核对当前分支参数。随后通过 `./run.sh` 启动，脚本负责 source 工作空间及处理 Isaac 的 ROS 动态库路径。不要绕过它另起一套外部控制器。`newton` 启动入口不等于必须把 USD 的 Physics 变体改成 MuJoCo；这里沿用已验证的 `newton-physx` 组合。

**SDG 的实际物理后端必须是 PhysX（2026-12-06 补充）**。正确顺序是：

1. `./run.sh` 选择 `newton` 启动入口和 `newton-physx` 预设，等待 Isaac 启动完成。
2. **先在 Isaac 内切换实际 Physics Engine 为 PhysX，并确认切换完成。**
3. 再打开项目的 env USDA，例如 W2 的 `env/W2/room.usda`。
4. 再 Play，等待内部控制器完成配置和激活，确认 active、clock/关节反馈正常；刚 Play 时短暂 unconfigured 不代表启动失败，应在有界等待后检查。
5. 最后通过 SDG 检查基线并开始采集。

`newton-physx` 只是 Kit 参数预设：关闭 CUDA graph 物理步进及异步/手动渲染节流，**不会调用求解器切换**。Newton app 默认可能自动激活 Newton；不能用预设名、资产含 Physx API、ROS 节点活跃或 SDG socket 就绪代替后端确认。当前 SDG 的刚体、tensor view、随机化及采集链路按 PhysX 验收，不能在 Newton 下直接沿用验收结论。

需要脚本化时，使用 Isaac 内现有接口（须在应用中执行，不是在普通系统 Python 中运行）：

```python
from isaacsim.core.simulation_manager import SimulationManager
assert SimulationManager.switch_physics_engine("physx")
assert SimulationManager.get_active_physics_engine() == "physx"
```

以上必须发生在打开任务 USDA 和 Play 之前。无人值守每次重启也重复完整顺序；不能重启后直接 load/play。按每轮采集墙钟耗时及有效仿真速度监测性能，约5轮或明显变慢时在完成当前回合后重启，同一批次继续编号。任务失败或重启异常时停止、保留样本和日志，不为凑轮数现场改代码。若基线签名不匹配，先核对后端、场景及依赖，不能直接当作资产改动并覆盖旧快照。 本次20轮及重启实测见 [W2正式批采记录](W2_SDG_BATCH_20261206.md)。


资产下载需要镜像时可用 `--asset-region china`；默认 `none` 保留已有环境与 Kit 配置。

### 2.3 lerobot_ros2 编排环境

```bash
cd ~/lerobot_ros2
bash init.sh set-backend uv
bash init.sh all-motion
bash init.sh ros2-workspace
# 按提示填写当前运控 workspace，例如 ~/ros2_ws。
source .venv/bin/activate
source ~/ros2_ws/install/setup.bash
bash init.sh doctor
command -v python motion-generation
python -c 'import numpy,rclpy,ros2_robot_interface,robot_action_composer; print(numpy.__version__)'
motion-generation --help
```

已有环境只补缺失项。检查 `.fa-env.local.toml` 是否覆盖了 `.fa-env.toml` 的 workspace；本机曾出现 local 指向 `fa_w2_ws` 而本任务使用 `ros2_ws`，所以仅检查默认配置不够。

编排 `.venv` 保持 NumPy 1.x，兼容系统 cv_bridge。`doctor` 的 HUG、MANO、Wuji 等可选项不影响 Dex1 试管任务。`rclpy`、interface、composer 或本机器人消息包缺失必须解决。

当前 `.gitmodules` **没有 LeRobot 子模块**。旧电脑可能残留 `submodules/lerobot` editable 安装，元数据还显示 0.3.4，但源码已不同；不能拿它作为新电脑部署方案。第 10—12 节使用独立 `.venv-train` 中的 PyPI LeRobot 0.5.1。

**通过标准**：解释器和 workspace 路径正确；所需 ROS 包可解析；编排包可导入；扩展安装并启用。

## 3. 配置 Isaac 资产和评测环境

先打开现成 G1D 场景，保持 Stop：

```text
FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/env/G1D/room.usda
```

新机器人复制完整 env 结构后替换机器人引用，保留相对 payload 关系。检查桌子、两只架子、试管和机器人都正常加载。基准 `/PhysicsScene` 为 200 Hz。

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

保留 TF、物体状态和 prim 属性服务。`/get_entity_state` 与 `/get_prim_attribute` 是不同服务；后者需要对应 `ROS2ServicePrim` 图节点，单开仿真控制扩展不会补齐。

**通过标准**：引用完整，关节／相机／变体可核验，内部控制节点指向正确机器人。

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

桌面任务若使用可移动白框：共享标记资产可用独立 Xform，`randomize.objects[].axes` 按米配置相对初始快照的平移半范围，放置目标随标记的子 frame 动态查询。当前随机化有 Xform 回退，但 live_capture 的 `tracked_prims` 仍使用 `RigidPrim`；白框能移动、能出现在 RGB 中，不等于其位姿已录制、可离线重新渲染。双臂接力可用新 `done_when.type: placement_sequence`；静态白框用 `static_prims` 录制（每回合 arm 时快照），不加入 tracked_prims。详见 [顺序放置判据](SDG_PLACEMENT_COMPLETION.md)。回放恢复仍需另验。具体证据和未完成项见 [W2 桌面接力接入记录](W2_SDG_ONBOARDING_20261204.md)。

W2 桌面联调补充：停用手臂只锁关节，不能防止其随腰运动碰桌；固定桌面任务可在验证工作空间后使用 BODY_LOCK、双臂持续启用，并按需 HOME_JOINT_OFF。共享 HOME 也可能压到道具，项目应验证整个回位路径，可用已有 joint.movej_to_config 组织高位待机。当前 composer 连续 single_arm.place 到不同对象时要显式清空上一段解析的 object_prim_path，否则新 object_key 可能仍命中旧目标；检查日志目标和最终方块位置。到位姿态阈值 pose_tol_ori 是四元数距离，不是 rad。Isaac 6.2 刚体查询可能补写 PhysX API 并使活跃 tensor view 失效，W2 项目在 Play 前预写所需 schema，监测优先用已有话题。详见 skill 的[桌面双臂接入说明](../.cursor/skills/fasim-sdg-onboarding/references/new-project.md#桌面双臂任务回位模式及多目标复用)。

目标框尺寸与框的位置采样范围应独立配置；取件区域则要扣除物体完整投影，避免中心在框内但物体越界。后续通用能力的采样器、约束、事务与布局保存方案见 [随机化设计提案](SDG_RANDOMIZATION_DESIGN.md)，该文为待实现方案，不是当前可直接使用的配置 schema。

`joint_pos` 是实测观测，`joint_pos_cmd` 是驱动目标；EE action 来自指令关节的 FK。planning URDF 要与本轮运控一致。`auto` 查找临时目录时可能遇到多个旧缓存，必要时显式指定当前 URDF 并与数据一起留档。

更新描述包后，还要核对 USD 的装配尺寸。在同一坐标系、同一帧比较实测关节 FK 与 USD 的左右 TCP。双臂误差方向相反且幅值固定时，优先检查肩部安装点、固定关节和所选臂型。2026-12-17 W2 的 M6_CCS 安装点在新 URDF 中为 ±68 mm，旧 USD 为 ±62 mm。ACT 项目在 `room.usda` 内同步调整了两臂初始变换和 `AssemblerFixedJoint` 的 `physics:localPos0`。旧数据复核要使用各回合保存的模型。

日常使用推荐直接启动 `./exts/fasim.replicator.sdg/scripts/sdg.sh`，依次选择机器人、任务、新建或选择批次。新采集组织为 `<数据根>/<机器人>/<任务>/<批次>/{raw,npz,lerobot}`；批次保存采集预设和配置快照，采集前可快速调整输出根和轮数。平台不自动搬运历史数据；本机已按附录记录完成一次显式归档。完整操作和两轮验收步骤见 [SDG 交互菜单与批次验收](SDG_INTERACTIVE_BATCHES.md)。下面的环境变量用于配置本机默认根目录，不必每采一批都修改。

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

`done_when` 不写 type 时仍为原插管几何判据；新顺序抓放任务可选 `type: placement_sequence`，见 [配置与边界](SDG_PLACEMENT_COMPLETION.md)。原插管示例：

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

共享机器人接口和推理相机 profile 保留在 `lerobot_ros2/examples/IsaacSim/robots/Unitree/G1{D}/`。Sinopec 任务随仿真项目管理，工作区分别为：

- `FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/motion/G1`
- `FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/motion/G1D`

各工作区包含 `robot.yaml`（extends 共享 profile）、`task_configs/{pick_tube_full,home_only}.yaml` 和隐藏的 `task_configs/.meta/`。`env` 是指向 `../../env/G1` 或 `../../env/G1D` 的相对符号链接，引用现有场景，不复制 USD。用 Git 拉取保留链接；手动拷贝时也应保留。

设置 `LEROBOT_ROOT` 为实际 lerobot_ros2 仓库路径；项目的 `robots_root` 从它定位共享接口。SDG 启动会自动按 `LEROBOT_ROS2_DIR`/`--repo` 导出的实际仓库设置它。新增任务修改项目 YAML，不在 lerobot 中维护第二份任务副本。

`robot.yaml` 核对机器人 key、动态基座路径、接口 preset、目标／命令 frame 和 ROS 栈。`ee_target_frame` 是任务描述的目标帧，`ee_command_frame` 是运控跟踪的 TCP，两者通过 TF 转换。两套 frame 不能直接当成同一个。

使用 Isaac 内部运控时，`ros2_stack.motion.required` 和 navigation 的对应开关保持 `false`。G1D 文件里停用的外部启动配置仍可能写 `hardware: isaac`；这不改变内部节点使用 `isaac_sim` 的事实。

任务 YAML 填写物体 prim、抓取点、任务队列和技能参数。先跑 HOME、开合爪和单臂小移动，再加入 pick、交接、insert 和归位。动态物体通过仿真服务查询；静态抓取点也需要正确的 prim 属性和坐标换算。

```bash
cd ~/lerobot_ros2
source .venv/bin/activate
source ~/ros2_ws/install/setup.bash
check-isaac-pose /World/room/scene/test_tube
python - <<'PY'
import robot_action_composer.task_runtime.skills
from robot_action_composer.task_runtime.registry import get_skill
for name in ['robot.fsm_command', 'single_arm.pick', 'single_arm.insert']:
    print(name, get_skill(name))
PY
```

已有技能优先由 YAML 组合。配置接入过程中若缺少能力，先报告缺口；新增函数、注册与导入属于另行授权的开发。详细字段看 composer 的 `docs/ROBOT_CONFIG.md`、`TASK_CONFIG_YAML.md`、`SKILLS_REFERENCE.md`。

SDG 与编排是两套配置。SDG 的任务 YAML 用 `motion` 段显式指定项目，workspace 相对 FaSim 仓库根解析，也可用绝对路径或已设置的环境变量：

```yaml
motion:
  workspace: environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/motion/G1D
  robot: unitree_g1d
  task: pick_tube_full
```

`home_only` 自动恢复复用同一个项目，只切换编排任务，不另找旧目录。未配置 motion 的旧任务仍兼容原搜索和映射规则。

## 8. 联合测试二：SDG 一键启动编排

先保证验收 A 通过。G1D 已 Play，运控 active，无其他编排或推理进程。

```bash
cd ~/FaSim-Isaac/exts/fasim.replicator.sdg
export LEROBOT_ROS2_DIR="$HOME/lerobot_ros2"
./scripts/sdg.sh doctor
./scripts/sdg.sh motion --robot unitree_g1d --task sinopec_test_tube --check
./scripts/sdg.sh motion --robot unitree_g1d --task sinopec_test_tube --scene default
```

`--check` 只检查启动配置，不验证实际动作。SDG 自动附加 `--no-reset --no-ensure-ros2-stack`，保留场景和随机化结果，复用内部运控。启动编排不等于开始采集。

一键编排和一键数采的入口会在实际编排环境中检查 `motion-generation` 并导入 ROS 编排接口。可先用 `./sdg.sh motion --check --robot unitree_g1d --task sinopec_test_tube` 复核。此检查不发动作，也不验证运控是否在线。

若遇到 `Lazy import of 'ROS2RobotInterface'`，先看前面的第一条异常。例如 `WbcCurrentState.BASE_TRACKING` 缺失时，在 `~/lerobot_ros2` 运行 `./init.sh doctor` 核对消息文件来源。用 `./init.sh ros2-workspace` 指向配套且已编译的工作空间。已有配置时执行 `./init.sh env` 刷新 uv 激活脚本，再开新终端复查。手动 source 工作空间可能掩盖 SDG 子进程缺少激活配置的问题。

其余失败按顺序定位，先看 Isaac 扩展／图节点是否启用，再看 SDG socket／Python／任务映射，最后看编排的首条异常、物体查询和运控接口。隔离 SDG 启动问题的等价命令：

```bash
cd ~/lerobot_ros2
source .venv/bin/activate
motion-generation --workspace "$HOME/FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/motion/G1D" \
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

回放辅助功能初版按 robot/task 的 `replay` 配置控制权、话题和 frame；当前覆盖 G1/G1D 配置，EE 仍来自关节指令 FK。关节模式结束后默认需恢复上身运控才能继续 EE/采集。预检、测试顺序与验收边界见 [回放补充](SDG_REPLAY.md)，不改变本节采集主线。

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
2. 主菜单 → 一键数采。核对任务绑定和实际原始数据目录，首次填 2 轮，确认开头／末尾保留时间，再确认开始。
3. 程序逐轮随机化、采集和编排，结束后裁剪／打包。快捷菜单默认保留全部 raw，不自动导出 LeRobot。自动 HOME 属于任务流程，不等于重置整个场景。
4. 查看“采集/保存完成”和“任务判定：成功／失败／未判定”两个结果，再检查每轮 session.json、motion.log、批次 collection_时间.json 及画面。进入数据工具验收，之后才扩大批次或导出。

批次参数在当前菜单及其子进程生效。另开终端直接运行原有 auto 命令，不会自动继承菜单选择；要操作同一批次，可先显式设 `FASIM_SDG_BATCH` 为已有批次的绝对路径，再核对 robot/task。新批次仍优先通过菜单创建。高级 auto 的参数以它询问的值为准，不自动等同快捷入口的轮数和采样间隔。

自动采集由编排文件负责全部动作（含 HOME），SDG 不根据任务成败插入归位、重置场景或停止批次；旧 `motion.failure_recovery` 不再参与自动采集。默认执行指定轮数，任务失败保留原始数据但不自动导出训练集；用户 Ctrl+C 后保存当前轮并退出。基础设施错误默认记录后继续，只有显式 `--stop-on-error` 才提前结束；`--retries` 默认 0。站立 runner 独立持续运行，SDG 不负责启动或退出它。

自动采集强制 `evaluate_on_stop=true`：等待完整编排结束，再用最后连续 N 个采样帧判定几何结果，不锁存中途成功，也不提前停采集。项目内 G1/G1D 插入均配置 `feedback_failure: continue_nominal`，纠偏越界或不收敛后继续剩余计划下探、松爪、回撤及后续 HOME；TF、连接、无效数据等执行故障仍明确报错，不冒充动作已完成。修改 Isaac 进程内采集代码后须重新启动 Isaac 加载新版。

编排异常会返回非零退出码；退出 0 只代表程序完成，不是任务成功标签。历史“全部成功”提示曾误统计保存完成数，本版已分开显示，旧数据本身的失败标记没有因此改变。

日常调整采集参数、连续批次与原始数据清理作为补充，见 [批次维护](SDG_BATCH_MAINTENANCE.md#补充连续采集参数与训练数据归档)；长跑变慢的已知证据见 [性能排查](SDG_CAPTURE_PERFORMANCE_20261204.md)。不需要为使用这些补充重新执行部署主线。

**G1 当前人工值守方式**：回放已验收，采集前相机与字段复核见 [检查记录](SDG_DATA_ARCHIVE_QA_20261204.md#正式-g1-采集前复核)。恢复可信场景初态并开启站立策略；选择 unitree_g1 → sinopec_test_tube → 新建正式批次，数据根 `~/fasim_data`、预设 act_train、every=10、默认轮数=3。首次在“随机化物体位姿”中记录初始位姿，再用“一键数采”每次采 3 轮，裁剪时间保持 2.0/1.5 秒。等三轮完成后由用户重启 Isaac、重新打开场景并启动站立策略，再选择**同一批次**继续 3 轮；轮次自动递增，不为每组三轮另建批次。组内不 Stop/Play 或退出站立策略。性能修复暂缓；此节只提供人工操作，不启动自动重启或后台采集。

### 9.4 批量数据工具与删除

数据工具 → “批量处理 / 多选删除 / 删除整个批次” → 选择 pack、trim、info、shots、diag、fk 或 bench → “当前批次全部”或“多选会话”。先 pack 再做依赖 episode 的检查。每轮分别记录结果，汇总保存在 tools_时间.json；跳过或失败不代表处理成功。

删除选中会话会删除 raw/run_NNN 和对应 npz/run_NNN，要求输入 DELETE；删除整个批次要求输入 DELETE 加批次名，包含导出的 LeRobot 数据。菜单删除会记录编号上限，后续继续递增，不补洞、不重排。直接从文件管理器删除不保证更新编号记录。

不按任务失败自动删数据。删除 raw 不会从已有 LeRobot 数据集剔除该 episode，需要另导出新数据集。历史原始帧已裁剪的会话禁止批量重新 pack/trim，以免覆盖完整产物。完整性筛选允许单相机、不同相机尺寸不同以及无相机的状态样本；这不代表这些样本满足当前 ACT 训练输入要求。详见 [相机导出检查](SDG_DIAGNOSTICS.md)。

**验收 C**：随机化、短样本、完整样本、回放、小批量分别通过，且原始帧可追溯。

## 10. 导出 LeRobot 数据集

### 10.1 准备可复现的环境

```bash
cd ~/lerobot_ros2
./init.sh setup-train-env
./init.sh setup-infer-env
```

第一条创建独立环境并安装 Torch 2.7.1/cu128、LeRobot 0.5.1；第二条给该环境补齐本地 ROS interface、composer 配置读取和机器人／相机插件。第二条是本版新增入口，旧分支先更新父仓代码。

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

该 G1D 推理链路要求 `ee_absolute_gripper`：16 维双臂末端绝对位姿（位置及 xyzw 四元数）加左右夹爪开关量，0 为闭合、1 为张开。默认 `absolute` 是关节指令，不能拿来喂当前末端推理接口。换机器人后必须重新核对动作 frame、顺序和夹爪语义。 W2在2026-12-06首次抽检发现旧夹爪导出推断不适用RG75：原始指令有开合，导出却全为张开；同时需要明确USD world到运控原点的转换。现已通过通用export配置修复，50轮数据通过重新导出与核验；详见[W2导出质检](W2_SDG_EXPORT_QA_20261206.md)。旧错误QA集不可训练，不能因采集成功就跳过动作语义验收。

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

W2 的 20 步冒烟、72 轮训练／8 轮留出的 500 步短训练及 checkpoint 重载已于 2026-12-06 通过，结果、命令和限制见 [W2 短训练验收](W2_ACT_SMOKE_20261206.md)。这证明本机训练链路可运行，不代表 W2 策略已通过仿真闭环。

- 离线训练不需要 Isaac、ROS 运控或相机话题。当前同时安装 ROS 插件的 `.venv-train` 在清理 `PYTHONPATH` 后，插件自动发现可能打印缺少 `rclpy` 的异常日志；LeRobot 0.5.1 会捕获这些导入异常。本次训练正常结束，但仍须检查实际退出码和 checkpoint，不能把所有 ERROR 都当作可忽略。
- 检查收敛迹象时，不能只看 ACT 的总 loss（含 KL 项）。固定离线样本，使用 `policy.eval()`、checkpoint 自带预处理／反归一化、真实图像和关节观测，对比初始模型、均值基线和多个 checkpoint 的动作误差。预测输入不含未来 action；100 帧动作块末尾的 padding 不参与指标。
- 除归一化误差外，分别报告左右 EE 位置误差、四元数归一化后的符号不变角误差、夹爪开闭指标；首动作与整个动作块分开。离线角度指标中的归一化不意味着模型原始输出就是单位四元数，也不意味着闭环部署处理已验收。
- 用 `--dataset.episodes='[0,1,...]'` 可选择训练回合；训练和评估应按完整 episode 分开。**当前 0.5.1 的回合筛选不会自动重新计算数据集级归一化统计**：若使用完整导出集的 `meta/stats.json`，只能称诊断留出集；严格独立验证还需在训练回合上单独拟合统计并固定到评估流程。
- 当前 ACT 实际消费 `observation.state` 和视觉特征；自动登记在配置中的 `observation.ee`、`observation.objects.*` 不会自动拼入机器人状态。换模型后应重新核对，不能把这一行为推广到所有策略。

### 11.2 W2 正式训练记录

W2 全部 80 回合的 80k ACT 训练于 2026-12-07 完成，训练退出 0、8 个 checkpoint 和离线重载通过；命令、监测、拟合指标及四元数连续性待办见 [W2 正式 80k 训练](W2_ACT_80K_20261206.md)。该运行使用独立输出目录，从头训练；不要与 72／8 划分的 500 步诊断模型混淆。全量训练后的离线样本属于训练数据拟合检查，不是独立验证集。训练完成与在线闭环验收是两个独立状态，用户未要求时不自动启动推理。

四元数动作除单帧单位范数外，还应按 episode／手臂检查相邻符号连续性；q 与 -q 物理等价，但分量回归可能在符号跳变附近产生低范数输出。对模型要同时检查首动作和完整 chunk 的原始范数，不能只看归一化后的角误差。需要连续化或更换表示时，另建数据版本并重新计算统计、评估／训练，不原地改已训练数据；部署侧还需核对归一化及近零范数处理。

2026-12-07修正后110回合（102,044帧）的新一轮80k训练已完成，退出0、8个checkpoint完整、最终模型离线重载和3个训练集锚点预测通过；从头初始化，使用独立输出目录。旧W2 80k策略按用户要求删除，历史日志保留。在线闭环尚未验收，详见[110轮修正版80k训练](W2_ACT_110EP_80K_20261207.md)。

### 11.3 四元数修正版本的小批次验证

通用 opt-in 导出连续化配置与 `sdg.sh derive-lerobot` 已提供，G1/G1D 默认配置不变。W2 新派生版本全量数值／视频检查通过，并用相同16回合对旧、新数据各训练1000步；翻号边界预测明显改善，普通未训练样本指标仍有波动，未进行新的正式80k或在线推理。命令、统计精度处理、产物与结果见 [小批次修复验证](W2_QUATERNION_FIX_TEST_20261207.md)，配置说明见 [导出契约](SDG_EXPORT_CONTRACT.md)。

W2 于2026-12-07用新契约追加采集，27轮后遇到Isaac启动异常，完成启动保护与两次冷启动验证后补齐30轮（28,638帧）。普通export读取冻结契约，逐帧EE/夹爪及四元数连续性检查通过；与修正后的80轮合并为110轮（102,044帧），合并数值、视频哈希和官方loader检查通过。新增30轮RAW/NPZ经全量数值和三路视频验证后已清理，释放约197.11 GiB；两份LeRobot、旧80轮源和旧失败run_051保留。完整证据见[追加采集记录](W2_SDG_APPEND30_20261207.md)，异常边界和恢复步骤见[启动恢复](W2_ISAAC_STARTUP_RECOVERY_20261207.md)。未进行新训练或在线策略推理。

## 12. 在仿真中闭环推理

本节使用正式推理入口。下方 import/topic 检查用于首次部署或排障，日常只需 source ROS、运控工作空间和训练环境，再运行 inference 命令。历史故障与本机调试配置见附录 A，不是启动必做步骤。

### 12.1 启动前检查

先复现第 5 节资产／运控，再确认三路 ROS 图像。场景初态、机器人关节、末端和相机定义应与训练数据一致。关闭编排与回放，不能同时给机器人发送目标。

移动相机还要对齐控制模式和时序。W2的HEAD_GAZE依据双手中点自动注视，EE策略仍可沿用；但当前推理入口不执行项目task_queue，也未显式设置/确认采集阶段的BODY_LOCK和HEAD_GAZE。不要将数据导出通过当作部署视角已对齐，也不要只在推理时锁头。先统一腰高、头姿、模式与准备/归位阶段，再做有界的已录制EE目标回放。已核实的控制器行为、入口缺口和验收边界见[W2头相机与EE审计](W2_HEAD_CAMERA_EE_AUDIT_20261207.md)。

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

本机该仓库在 main，当前提交 `d6253cc`（G1优化），工作区干净，本地比跟踪远端领先 1 提交。**新电脑仅 clone 旧 main 不等于已获得全部修复**；交接时应确认远端已包含该提交。本次不修改或提交策略仓库。

外部 runner 用 Python 3.11，通过 `127.0.0.1:18791` 与 Isaac 行为脚本连接；不 source ROS，不把外部 venv 装进 Isaac。

### 13.2 资产与控制权

G1 场景为前述项目下的 `env/G1/room.usda`，articulation 根为 `/World/G1/G1_Lower/pelvis`。启用 `omni.behavior.scripting.core`，检查 `/World` 的 `OmniScriptingAPI` 和脚本绑定：

```usda
uniform asset[] omni:scripting:scripts = [@../../../../../../../robot-policy-deployment/src/g1_policy_deployment/isaac_sim/g1_sim_controller.py@]
```

约定 `~/FaSim-Isaac` 与 `~/robot-policy-deployment` 为同级目录，站立仓库必须使用 `robot-policy-deployment` 这个名称。当前 G1 场景已改用跨仓库相对脚本引用，不绑定用户名；若修改仓库布局，需要重新设置脚本绑定。换 articulation 根还要核对控制脚本的 `ROOT`。

G1 内部 ROS 节点使用 `split_body`、`enableBody=false`、`ocs2_arm_controller`、`isaac_waist.info`。腿／腰在 `isaac_sim` 描述中只提供 state，防止与站立策略争抢指令。G1 SDG 实际 DOF 为 33，不是产品宣传的关节数。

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

初始倾斜和动作晃动仍存在；这不是持续 world 保持控制。本版 G1 两轮一键采集及 G1D 两轮回归均通过，不构成长期成功率或 G1 ACT 验收。物理句柄失效曾发生，不能声称已根治。遇到持续 TF 重建或 runner 断开仍需查日志，详见 [TF 与插入记录](G1_TF_INSERT_VALIDATION_20261203.md)。

## 14. 排障与交接检查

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

## 附录 A：可选排障与本机复测记录

本附录按症状查阅，不属于主线部署的必做步骤。主线和跨机器交接统一使用 `exts/fasim.replicator.sdg/scripts/sdg.sh`（在扩展目录下即 `./scripts/sdg.sh`）。

`tools/sdg-local-test.sh` **不是依赖或安装步骤**，只是本机 G1D 调试期间创建的包装脚本：设置独立数据目录、固定旧 runtime/socket 目录以及 lerobot_ros2 路径，然后转调正式 sdg.sh。保留它便于复测旧记录；新机器人、同事机器和 G1 测试不要照搬其中路径。正式流程使用本机 sdg.local.json 配置默认路径、任务 YAML 配置任务、菜单批次选择实际会话输出。

| 补充模块 | 适用情形 |
|---|---|
| [G1D 运控和推理复测](G1D_LOCAL_RETEST.md) | HOLD→OCS2后立即退出、自碰撞配置、本机数据隔离 |
| [两轮SDG数据与工具验收](G1D_SDG_DATA_QA_20261202.md) | 首轮检测器为空、采集完成/任务成功区分、裁剪和导出边界 |
| [交互批次操作](SDG_INTERACTIVE_BATCHES.md) | 日常菜单、数据布局和分项验收 |
| [批次维护与归档](SDG_BATCH_MAINTENANCE.md) | 批量处理、删除语义、131条训练来源归档 |
| [G1最新姿态与TF实测](G1_EE_FRAME_AUDIT_20261203.md) | 初始倾角、动作晃动、时间轴与待修问题 |
| [TF 与反馈插入](G1_TF_INSERT_VALIDATION_20261203.md) | 当前修复、失败恢复、插入参数与实测限制 |
| [本版四轮数据验收](SDG_RELEASE_QA_20261203.md) | G1/G1D 新批次、相机、FK 与版本交付范围 |
| [后续开发建议](SDG_NEXT_DEVELOPMENT.md) | 仅供后续规划，不是本版已实现能力 |
| [G1站立与一键采集验收](G1_SDG_RETEST_20261202.md) | G1专章的本机运行证据，不作为插管成功率结论 |

首次采集误判时先看 session.json 的 done_checker 是否启用，再用录制物体位姿复算原判据；不能直接放宽阈值或仅凭编排退出码标成功。修改采集模块后重启 Isaac，让冷启动路径重新加载。工具异常也要区别数据损坏与诊断启发式误报。

附加操作：[批量处理、删除和历史归档](SDG_BATCH_MAINTENANCE.md)。方案讨论：[EE 指令记录与双足改进](SDG_EE_AND_HUMANOID_OPTIONS.md)，不属于已验证部署步骤。

## 附录 B：诊断修正与历史方案

当前交接版本继续使用 `joint_pos_cmd → FK → EE 指令`，不需要修改运控 common/WBC 来采集参考。URDF 模型快照、按机器人选择模型、相机帧目录及 diag 统计修复保留，详见 [SDG 数据诊断](SDG_DIAGNOSTICS.md)。

[控制器内部 EE 参考采集归档](SDG_CONTROLLER_EE_REFERENCE_ARCHIVE.md) 记录一种已在 G1D 动作采集中验证过的方案，含源码补丁与限制；运行代码已撤回，不属于安装步骤，也不要按历史说明开启 controller_reference。


### 配置化随机布局 v2（2026-12-04 开发验证）

新增 opt-in `schema_version: 2`，支持受限 prim 选择、带 footprint 的矩形区域采样、自由刚体/普通 Xform、固定 seed/episode、preview、恢复基线和布局 manifest。完整可执行配置、实验命令与边界见 [SDG_RANDOMIZATION_V2.md](SDG_RANDOMIZATION_V2.md)。未指定版本仍走旧 axes/follow/place_on；G1/G1D 未迁移。新任务优先先用独立配置和数据目录验收，不自动覆盖正式 randomize。

W2 布局应用在线通过；早期随机动作暴露可达范围/底盘偏移，前移50 mm并修正USD与控制器原点后，两个已知失败样本已完整通过。2026-12-06 已开启该任务随机化并完成 PhysX 下首20轮连续批量验收（见 W2_SDG_BATCH_20261206.md）；这不证明整个随机域都可达。物体合法采样、编排完成、任务成功和采训推闭环分别验收。静态目标框已进入 layout manifest，但回放/重渲染尚未消费此文件，不能仅因 RGB 能看到白框就宣称闭环完成。


### 新机型导出：夹爪端点与运控坐标系

SDG现支持可选任务级 `export.schema_version: 1`，显式配置夹爪0/1端点、固定运控坐标系；采集冻结配置，导出统一转换EE动作/观测和物体位姿。旧任务未配置时保持原行为。历史数据用 `sdg.sh export --export-config` 补充，禁止与已有快照冲突；操作、schema、回归范围见 [导出契约](SDG_EXPORT_CONTRACT.md)。W2第一次抽样发现的问题与修复验收见 [质检记录](W2_SDG_EXPORT_QA_20261206.md)。不要在推理侧重复减去已导出转换的偏移。

## W2 Approach 超时排查实例（2026-12-06）

见 [run_051 诊断与准备姿态修正](W2_RUN051_DIAGNOSIS_20261206.md)。先确认自碰撞保护/FSM 切换是否早于编排超时，并区分实测关节与指令关节；不能把停机后的残差直接当不可达，也不能通过放宽到达判定掩盖保护停机。


2026-12-07执行链路阶段记录：[W2 SDG EE回放与推理基础](W2_EE_REPLAY_AND_INFERENCE_FOUNDATION_20261207.md)。80k训练已完成；固定模式EE回放原速存在动态滞后，半速改善。新推理入口为实验模板，尚无在线策略闭环或真实step/ack桥验收，handbook/skill仍非最终版。


同日后续：[W2真实在线策略短测试](W2_ONLINE_POLICY_SMOKE_20261207.md)已打通三相机、32维状态、ACT、EE/夹爪与运控反馈，共8次重规划160步；尚无完整任务成功率或严格step/ack验收。独立准备后接管的项目命令在`Fiveages/2026-11 act test/inference/README.md`。当前训练仍含MOVEJ准备/回位，后续按阶段派生任务段数据，本次未改数据/重训。

同日完整策略尝试任务失败；[W2脉冲诊断](W2_POLICY_PULSE_DIAGNOSIS_20261207.md)确认重规划边界存在大幅目标跳变，且同步图像压缩阻塞结果交付。双臂各1,200条目标与运控回显按序匹配；独立540步固定目标/平滑轨迹对照未复现大幅回拉。最短驻留不等于严格锁步或轨迹连续；先分层检查原始预测、发送、回显、实测与接缝，不先调大n_action_steps或逐点等待来掩盖问题。控制/模型/观测根因边界及尚未实施的开发顺序见报告，当前不能标记策略闭环通过。

后续[执行基础修复验收](W2_EXECUTION_FOUNDATION_FIX_20261207.md)：已实现有界异步NPZ存档和通用可选候选段检查，只在W2项目启用检查阈值；同一执行入口完成320步平滑参考、578步录制动作＋2步末保持，全部送达/回显，换段间隔中位50ms。参考动作模式是执行验收工具，不是SDG回放或策略。原模型、20步前缀重测在第二段因右手41.35mm/14.35°接缝被发送前拒绝并暂停；不标为任务成功，不重训、不扩大前缀。原速任务约5cm动态跟踪误差仍未解决，G1/G1D既有入口未改、未做新在线回归。

[第二段离线诊断](W2_CHUNK1_DIAGNOSIS_20261207.md)逐元素复现原预测并核对训练loader动作对齐；该样本主要表现为实测进度落后旧目标、模型首动作跟随头图中的进度重估，以及60–85ms观测年龄未转换为明确动作时间语义。相同录制动作经当前EE入口执行时比原采集更滞后，需区分drive目标FK与上游EE参考的控制层级；真实渲染帧龄尚未量化。未发现该第二段直接切入MOVEJ，不以放宽阈值、平滑或立即重训替代时序/控制契约验收。


2026-12-08[观测时间与动作交接修复](W2_OBSERVATION_HANDOFF_FIX_20261208.md)：SDG主动观测桥新增render-product simulationTime元数据；W2实验入口启用`observation_handoff`的同线程预热、每路源时间不早于末帧驻留完成时刻的门槛及限时等待。图像实际比关节采样早约23–25ms，已量化但未回插成严格同步。900步参考动作通过；两次原模型/20步策略各发40步，第二段通过，第三段34.9/34.5mm接缝被原阈值拒绝、零发送并暂停。980条双臂目标和回显均按序匹配，40项离线测试通过。新鲜观测与预热改善了交接，但保持末目标等待会令换段间隔增加；尚非严格step/ACK、实时延迟补偿或完整任务成功，控制层级与动态跟踪差异继续待查。未改数据、重训或修改G1/G1D旧入口。


2026-12-09[W2控制层级分层对照](W2_CONTROL_LAYER_AUDIT_20261209.md)：同一录制轨迹重复两轮，200Hz只读记录drive目标、实测关节和刚体TCP，1160条动作全部送达/回显。目标缓存回显约0–5ms，EE目标→drive FK动态偏移左约90ms/右120–125ms，drive→实际另约100ms，原采集action→实际约100ms。当前FK标签重新作为上游EE目标会增加一层MPC动态；同步采样不等于lag=0。未重训/调参/放宽阈值/平滑；建议先显式动作层级，再验证默认关闭的带时标EE轨迹入口，不能据此直接改全局drive或声称旧数据可恢复上游参考。

2026-12-09 的 [W2 时标 EE 参考实验](W2_TIMED_EE_REFERENCE_20261209.md)仅保留对照结果。本次提交不含本机时标发送器、实验配置或运控补丁。标准入口继续使用 Pose。实验中额外的 MPC 动态滞后有所减少，策略依然触发接缝保护。参考接收回执不能证明 MRT 已采用或物理到位。旧 110 轮数据只有驱动目标 FK，无法据此还原完整的上游参考。SDG 尚未接入控制器参考采集。
