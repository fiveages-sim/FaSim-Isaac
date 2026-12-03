# SDG 数据平台部署与交接手册

版本：v0.2，2026-12-02。主线：G1D 类轮式人形机器人，从环境配置到 ACT 仿真闭环。

本文面向已经有一部分仓库、机器人资产或运控的开发者。先判断缺哪一层，再从对应章节开始。新电脑按第 1—12 节执行；接新机器人重点看第 3—8 节；双足机器人另读第 13 节。已有配置先检查，不要重新安装整套环境。

验证范围必须分清：G1D 的 ACT 采训推闭环有既往成功记录；G1 已完成编排与数据采集，不等于完成策略闭环。本次整理核对了代码、飞书记录和本机数据产物，并做了分项在线复测；各次验证范围见附录，不表示所有机器人或任务都已验收，也未重新训练80k。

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
| FaSim-Isaac | `feature/ros2-control-node` | `26c5fc832a03`，另有本次未提交修改 |
| FaSim 的 `robots` | `feature/fix-newton` | `560990b9e4ea` |
| `environment/fa-project-usd` | `feature/sinopec-test-tube-picking` | `e0845675c7a2` |
| lerobot_ros2 | `feature/uv` | `d9fdfcf9715e`，另有本次未提交修改 |
| ros2_ws | `main` | `9723c3692c14` |
| `src/arms_ros2_control` | `main` | `90c1c56e0658` |
| `src/ocs2_ros2` | `ros2` | `c6dd39476e29` |
| `src/robot-descriptions` | `feature/agilex` | `54ac68178f00` |
| description 的 `humanoid/Unitree` | `feature/g1-isaac-control` | `c5aff8051fdd` |
| description 的 `common` | `main` | `058e793a7bc3` |
| `ocs2_wbc_controller` 嵌套子模块 | `main` | `e261b45de560` |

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

lerobot 的 interface、composer 按父仓 gitlink 初始化。不要执行“所有子模块更新到 main”来修复 SDG 环境。本次记录中的 interface／composer 实验补丁已经回退，不需要手工补回。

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

`joint_pos` 是实测观测，`joint_pos_cmd` 是驱动目标；EE action 来自指令关节的 FK。planning URDF 要与本轮运控一致。`auto` 查找临时目录时可能遇到多个旧缓存，必要时显式指定当前 URDF 并与数据一起留档。

日常使用推荐直接启动 `./exts/fasim.replicator.sdg/scripts/sdg.sh`，依次选择机器人、任务、新建或选择批次。新采集组织为 `<数据根>/<机器人>/<任务>/<批次>/{raw,npz,lerobot}`；批次保存采集预设和配置快照，采集前可快速调整输出根和轮数。旧数据保留原目录。完整操作和两轮验收步骤见 [SDG 交互菜单与批次验收](SDG_INTERACTIVE_BATCHES.md)。下面的环境变量用于配置本机默认根目录，不必每采一批都修改。

统一输出根：示例 YAML 的 `output.dir` 留空，自动使用 `FASIM_SDG_DATA`，未设置时使用当前用户的 `~/fasim_data`。显式填写 YAML 路径时，它优先于环境变量，必须与采集数据根保持一致。推荐在仓库根目录保存一次本机配置：

```bash
./exts/fasim.replicator.sdg/scripts/sdg.sh configure \
  --data-root "$HOME/fasim_data" \
  --runtime-dir "$HOME/fasim_data/.runtime" \
  --lerobot-repo "$HOME/lerobot_ros2"
./exts/fasim.replicator.sdg/scripts/sdg.sh configure --show
```

配置保存在忽略提交的 `config/sdg.local.json`，`run.sh` 和正式 `sdg.sh` 都会读取；不创建或移动采集数据。更换测试目录时只需再次指定 `--data-root`。保存后重启 Isaac，重新调用 SDG 即可。已有终端环境变量优先；旧的 `config/fa_sim.local.conf` 若还有这三个变量的赋值，请移除，避免 Isaac 启动时再次覆盖共享配置。单独从桌面启动 Isaac 不会执行 `run.sh`，仍需自行传入相同环境变量。

`--show` 显示当前终端的配置，不代表已启动 Isaac 的环境；用 `doctor` 检查实际连接。未配置 runtime 时默认使用数据根下的 `.runtime`。不同 Isaac 实例应使用不同 runtime 目录。

`done_when` 当前是插管几何判据，不是通用表达式：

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

正式预设 `act_train` 为 20 fps、640×480、三相机及 joint／ee／object；`smoke` 为基础短样本。200 Hz 场景下 `every=10` 得到仿真时间 20 fps。有效图像更新频率和墙钟速度仍需另查。

**通过标准**：字段和实际 Stage 一致，成功／失败判据经人工校验，数据路径无歧义。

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

已有技能优先由 YAML 组合。新能力才新增函数、注册并导入。详细字段看 composer 的 `docs/ROBOT_CONFIG.md`、`TASK_CONFIG_YAML.md`、`SKILLS_REFERENCE.md`。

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

失败按顺序定位：先看 Isaac 扩展／图节点是否启用，再看 SDG socket／Python／任务映射，最后看编排的首条异常、物体查询和运控接口。隔离 SDG 启动问题的等价命令：

```bash
cd ~/lerobot_ros2
source .venv/bin/activate
source ~/ros2_ws/install/setup.bash
motion-generation --workspace "$HOME/FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/motion/G1D" \
  --robot unitree_g1d --task-key pick_tube_full --scene default \
  --no-reset --no-ensure-ros2-stack
```

**验收 B**：完整任务动作、抓取、交接、插入、归位都正常。编排退出码 0 不等于物理任务成功；当前 composer 曾吞异常返回 0，SDG 以完成判据兼容这个问题。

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

### 9.2 完整样本与回放

```bash
./scripts/sdg.sh capture --robot unitree_g1d --task sinopec_test_tube --preset act_train
./scripts/sdg.sh motion --robot unitree_g1d --task sinopec_test_tube --scene default
./scripts/sdg.sh status
./scripts/sdg.sh stop
```

记录实际输出的会话路径，再执行以下命令；将示例 `run_XXX` 换成刚采集的目录：

```bash
SESSION="$HOME/fasim_data/unitree_g1d/sinopec_test_tube/run_XXX"
./scripts/sdg.sh info "$SESSION"
./scripts/sdg.sh pack "$SESSION" --robot unitree_g1d
./scripts/sdg.sh diag "$SESSION/episode.npz"
./scripts/sdg.sh shots "$SESSION" --segment
```

检查三路图像是否及时更新、关节／末端无 NaN、左右夹爪有闭合、物体字段齐全、动作与图像时间对应。用 SDG 菜单回放刚通过质检的数据；回放时不要同时运行编排或策略。CLI 参数看 `live --help`，状态用 `live-status`，结束用 `live-stop`。

### 9.3 批量采集命令

先做 2 轮验收，再扩大到 10 轮。以下自动命令直接使用任务相机配置，显式固定 `every=10`；它不是读取上一次 smoke 预设。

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

`--dry-run` 仍需 Isaac 扩展在线。`--no-export` 保留完整原始帧，方便先筛选再导出；默认自动导出成功后可能清理部分帧。`--restart-hint-every` 只是提醒，不会自行重启 Isaac。轮数不等于成功轨迹数，检查失败重试、`.capture_failed.json`、完成判据和自动 HOME 收尾。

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

任务目录传给 `export` 会收集其中的会话，不只是刚才 10 轮。若有历史批次，先整理成独立待导出目录，或逐条导出；不要混入 smoke、不同相机参数或另一机器人数据。自动过滤会跳过显式失败／损坏会话，但历史手工数据仍要人工检查任务结果。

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

该 G1D 推理链路要求 `ee_absolute_gripper`：16 维双臂末端绝对位姿（位置及 xyzw 四元数）加左右夹爪开关量，0 为闭合、1 为张开。默认 `absolute` 是关节指令，不能拿来喂当前末端推理接口。换机器人后必须重新核对动作 frame、顺序和夹爪语义。

当前 `export-check` 支持 `--video-backend pyav`，默认也为 PyAV，与参考训练一致。本机默认 TorchCodec 曾因与 Torch 的二进制不兼容导致检查失败；这不代表视频文件损坏。

### 10.3 已有 G1D v2 基线

| 项目 | 核对值 |
|---|---|
| 数据集 | `~/lerobot_datasets/g1d_tube_v2`，LeRobot v3.0 |
| 数据量 | 131 episodes，83,420 frames，20 fps |
| 状态／动作 | 32 维关节状态／16 维 EE＋夹爪 action |
| 图像 | head、wrist_left、wrist_right，640×480 |
| 训练产物 | `~/act_runs/g1d_tube_v2_80k` |
| 最后 checkpoint | `checkpoints/last → 080000` |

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

## 12. 在仿真中闭环推理

本节使用正式推理入口。下方 import/topic 检查用于首次部署或排障，日常只需 source ROS、运控工作空间和训练环境，再运行 inference 命令。历史故障与本机调试配置见附录 A，不是启动必做步骤。

### 12.1 启动前检查

先复现第 5 节资产／运控，再确认三路 ROS 图像。场景初态、机器人关节、末端和相机定义应与训练数据一致。关闭编排与回放，不能同时给机器人发送目标。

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

本机该仓库在 main，基线 `8c0578137073`，控制脚本和 Unitree runner 另有未提交改动。飞书后续修复涉及这些工作区改动；**新电脑仅 clone main 不等于已获得全部修复**，交接时需由该仓库负责人提供对应补丁或已发布提交。本手册不替它合分支，也没有改动这两份本地文件。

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
5. 按第 9 节先设置独立数据根，任务 YAML 的 `output.dir` 保持留空；复用当前 Isaac 时，`FASIM_SDG_RUNTIME` 仍指向该实例的 socket 目录。在另一个终端执行正式入口，先验一轮，再扩到 2—3 轮：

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

### 13.4 G1 特有验收

除通用验收外，还要记录骨盆／机体漂移、物体查询时刻与下发时刻的坐标一致性。站立稳定不代表插管精度足够。已记录失败包括交接掉管、规划静默期无反馈超时，以及单轮 replan 在机体摆动后的误差。

SDG 已保留逐帧基座反解的 FK 标签处理；被回退的 composer `align_segments` 和 interface 超时补丁不能作为现有能力。不要用调整试管几何原点或放宽成功阈值掩盖机体漂移。G1 的训练／推理部署需保持站立策略和基座语义一致，另做验收；本次不标为 ACT 闭环已完成。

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
| 推理看不到相机 | ROS Camera 变体、三路话题、profile 映射、NumPy／cv_bridge 路径 |
| 检查视频报 TorchCodec 符号错误 | 先按训练配置用 PyAV；不要重采数据或盲目升级整个环境 |
| source 提示某包 local_setup 缺失 | 工作空间 install 残留；确认该包是否必需并重建，不把日志警告隐藏掉 |

不要把全局 `pkill -9` 或删除整个 `/tmp` 当成排障步骤。先定位自己启动的进程，回到原终端正常退出；仅在确认为缓存失效时清理当前机器人对应缓存。新版 emit 缓存会保留 planning URDF 副本并拒绝缺失文件的旧命中。

交接最少保留：父仓和子模块 SHA、未提交补丁说明、场景及模型、SDG／编排配置、实际 workspace、成功原始样本、数据集、完整 checkpoint、运行命令、成功与失败日志、每个验收点的结论。新机器人优先改配置；只有字段或接口无法表达需求时才改源码，并补回归验证。

本文依据：当前本地实现、G1D v2／80k 训练产物，以及[原始踩坑记录](https://lcnnwa8es0bc.feishu.cn/wiki/T5JowIMBpiemfPkSu0lcVHRMnjb)。原记录保留历史实验顺序，本文按最终代码状态整理；历史记录中的假设、建议和已回退实验不作为已完成能力。

## 附录 A：可选排障与本机复测记录

本附录按症状查阅，不属于主线部署的必做步骤。主线和跨机器交接统一使用 `exts/fasim.replicator.sdg/scripts/sdg.sh`（在扩展目录下即 `./scripts/sdg.sh`）。

`tools/sdg-local-test.sh` **不是依赖或安装步骤**，只是本机 G1D 调试期间创建的包装脚本：设置独立数据目录、固定旧 runtime/socket 目录以及 lerobot_ros2 路径，然后转调正式 sdg.sh。保留它便于复测旧记录；新机器人、同事机器和 G1 测试不要照搬其中路径。正式流程通过任务 YAML 的 output.dir 和当前终端环境变量配置路径。

| 补充模块 | 适用情形 |
|---|---|
| [G1D 运控和推理复测](G1D_LOCAL_RETEST.md) | HOLD→OCS2后立即退出、自碰撞配置、本机数据隔离 |
| [两轮SDG数据与工具验收](G1D_SDG_DATA_QA_20261202.md) | 首轮检测器为空、采集完成/任务成功区分、裁剪和导出边界 |
| [G1站立与一键采集验收](G1_SDG_RETEST_20261202.md) | G1专章的本机运行证据，不作为插管成功率结论 |

首次采集误判时先看 session.json 的 done_checker 是否启用，再用录制物体位姿复算原判据；不能直接放宽阈值或仅凭编排退出码标成功。修改采集模块后重启 Isaac，让冷启动路径重新加载。工具异常也要区别数据损坏与诊断启发式误报。

附加操作：[批量处理、删除和历史归档](SDG_BATCH_MAINTENANCE.md)。方案讨论：[EE 指令记录与双足改进](SDG_EE_AND_HUMANOID_OPTIONS.md)，不属于已验证部署步骤。
