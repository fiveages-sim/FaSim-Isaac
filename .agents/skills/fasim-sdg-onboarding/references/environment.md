# 环境盘点与补齐

新机按[手册第 1、2 节](../../../../docs/SDG_HANDBOOK.md)核对 FaSim `feature/consolidate-skills`、编排侧 `feature/judge` 及其锁定的各级子模块。已有环境先核对实际检出版本和本机配置。

- 在 FaSim 根目录对 `robots`、`environment/fiveages_env`、`environment/fa-project-usd` 使用 `git submodule update --init --checkout -- <路径>`。W2 再执行 `git -C robots submodule update --init --checkout -- humanoid/FiveAges/Gen2`。首次安装所需资产的命令和本次提交对照表见手册第 1.2 节。
- 按上一级仓库记录的提交检查所需子模块。`git submodule status` 的 `+` 表示版本不匹配，`-` 表示未初始化，`U` 表示冲突。detached HEAD 属正常情况。不要为消除 detached HEAD 切到资产主线，或运行 `--remote` 和按分支更新的菜单。
- G1/G1D 需要 Unitree 描述，W2 还需 M6_CCS 和夹爪描述。G1 另核对站立策略。运控描述仓库与 FaSim 的 USD 资产仓库分别检查。

## 1. 判断是否真的缺环境

先看盘点脚本输出，再检查本地覆盖：

- FaSim 启动：`config/fa_sim.local.conf`，未配置的值回落到 `config/fa_sim.conf`。SDG 共享路径：`config/sdg.local.json`（忽略提交），用菜单或 configure 设置；环境变量优先，启动配置中的旧赋值也可能覆盖它。
- 记录实际 SHA 和未交付的本机改动；父仓 push 不会自动交付子模块／独立策略仓库的修改。
- lerobot_ros2：`.fa-env.toml` 和 `.fa-env.local.toml`；后者可能覆盖前者的 ROS 工作空间。
- `run.sh --help`、`run.sh --list-kit-profiles`、`init.sh --help` 和 `sdg.sh --help` 是当前分支的 CLI 真源。
- ROS 2 Jazzy/Python 3.12 是这套参考部署环境；Isaac SDG 使用 6.2.0 及以上，升级版本必须复测扩展。参考机器实际为 6.2.0-rc.14，不能把它写成所有 6.x 均验证。

## 2. 缺失项对应操作

### 运控工作空间

先读该工作空间 README 与 init 脚本，确认是源码构建还是二进制依赖。参考 ros2_ws 的源码初始化入口：

```bash
bash init_repo.sh --private --ocs2=source --arms=source --common=source
```

只有缺源码或需要源码构建时才执行。确认机器人 description 及嵌套模块正确后，在工作空间根构建：

```bash
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build --symlink-install --executor sequential \
  --packages-up-to unitree_g1_description unitree_g1d_description \
    unitree_dex_description robot_common_launch ocs2_arm_controller \
    ocs2_wbc_controller adaptive_gripper_controller basic_joint_controller \
    arms_target_manager \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

这是一条按机器人选择的增量编译命令，不是整个工作空间全量构建。新机器人替换Unitree description/夹爪包并补上自定义controller；修改xacro后重跑该命令，不重新init。必要包包括当前机器人的 description、robot_common_launch、控制器、OCS2 与对应消息接口。通过 `ros2 pkg prefix <package>` 确认来自选定 workspace，不能仅看“目录存在”。新增/修改 xacro、YAML、info 后要重建，并重启 Isaac 以加载新 install。

### FaSim

菜单 4 可以准备对应 Isaac 版本的 Jazzy underlay。先运行 `./init.sh --check-sdg`。缺扩展时执行 `./init.sh --install-sdg` 或选菜单 6。该安装器检查当前仓库的扩展链接以及 Kit 的依赖表。菜单 5 另外安装环境隔离并修改脚本授权。切换安装位置后，核对 `ISAACSIM_DIR` 和本机启动配置是否一致。

本机覆盖示例，路径用当前机器值：

```bash
ISAACSIM_DIR="${HOME}/isaacsim"
RUN_PHYSICS_BACKEND=newton
RUN_KIT_PROFILE=newton-physx
RUN_SET_CPU_PERFORMANCE=auto
RUN_ROS2_WS="${HOME}/ros2_ws"
RUN_ISAAC_ROS_WS="${HOME}/FaSim-Isaac/isaac_jazzy_ws"
```

这是参考采集启动组合，但 `newton-physx` 预设不会切换求解器。**启动完成 → 在 Isaac 内切到 PhysX 并读回确认 → 打开任务 USDA → Play/内部运控就绪 → SDG 采集**；每次重启同样执行。此流程跳过 `--usd` 和 `--autoplay`，双足 G1 由站立策略触发 Play。当前 SDG 按 PhysX 的刚体/tensor 功能验收。可在 Isaac 内调用 `SimulationManager.switch_physics_engine("physx")`，再检查 `get_active_physics_engine()=="physx"`；不得在普通系统 Python 中调用。Kit 名称、资产 `Physics` 变体和实际求解器需一起检查，不要仅凭 `newton` 字样强制改资产变体。由 FaSim `run.sh` 依次 source underlay/运控 workspace；不要绕过其 ROS 动态库处理直接照搬系统终端环境。

批量重启若未生成PhysX就绪证据，先区分启动/场景初始化、引擎切换与socket服务各阶段。2026-12-07 W2第27轮后的重启在任务USDA加载前报`Cannot create a PhysicsScene without a USD stage`并持续重复Newton初始化警告；监督脚本的统一socket超时并不证明socket本身有错。用户要求异常即停时，保留已采RAW和批次/随机化续采编号，停止后续轮次，不通过延长超时或自动重试掩盖未定位的异常；收尾恢复临时启动配置。具体记录见仓库`docs/archive/w2/collection/W2_SDG_APPEND30_20261207.md`。

该次W2恢复通过“Kit启动先禁物理步进 → 脚本同步STOP → 确认有效匿名stage → 切PhysX并读回 → 恢复物理步进 → 加载任务/Play”完成，两次冷启动及剩余3轮通过。配置`/app/player/playSimulations=false`仅限启动保护，PhysX就绪后须恢复true；不要以固定等待若干app update代替阶段检查。底层最早PLAY触发源尚未复现，不宣称SDK已修复。实现和证据见仓库`docs/archive/w2/collection/W2_ISAAC_STARTUP_RECOVERY_20261207.md`。

### lerobot_ros2

新机按[手册第 2.3 节](../../../../docs/SDG_HANDBOOK.md#23-lerobot_ros2-编排环境)安装。核对父仓、composer 实际 SHA 和当前虚拟环境，`all-motion` 使用父仓锁定版本。复现时跳过 `update-submodules`。父仓锁定的 composer 可能仍要求外部机器人配置。接入自包含项目时先按手册核对能否独立加载，再分别检查 `motion-preflight --help` 和 `motion-verify --help`。若入口缺失，记录缺项，按手册使用独立环境，保留现有采集环境。

已有可用环境时不重复 all-motion。对照本地覆盖核实 workspace；用 `command -v python motion-generation`、`python -m pip show numpy lerobot` 和 import 路径确认实际解释器与包来源（若环境没有 pip，用 `uv pip show --python <python> ...`）。

更新编排接口后，用新终端执行 `sdg.sh motion --check --robot <robot> --task <task>`，让启动器验证真实导入。若 `Lazy import` 前出现 `WbcCurrentState.BASE_TRACKING` 缺失，先用 `./init.sh doctor` 核对消息来源。工作空间已配置但旧 uv 环境未自动加载时，在 lerobot_ros2 运行 `./init.sh env` 刷新后重试。不要用手工补枚举的方式绕过版本检查。预检通过后仍需在线确认控制器和完整任务。

编排环境保持 ROS/cv_bridge 所需 NumPy ABI。不要为“缺 LeRobot”直接往编排环境执行 `install-lerobot`；它可能升级 NumPy。当前父仓 `.gitmodules` 已无 `submodules/lerobot`，旧机器残留 editable 安装不能当作新机器的安装依据。训练／导出按 [采训推参考](training-inference.md) 使用独立环境，并核对实际 checkpoint 配置；双足还需 [站立策略仓库](humanoid.md)。

## 3. 运行前核验

在已加载正确工作空间的终端核对包来源。下例使用 G1D，其他机器人换成对应的描述包和控制器。

```bash
ros2 pkg prefix robot_common_launch
ros2 pkg prefix unitree_g1d_description
ros2 pkg prefix ocs2_wbc_controller
```

展开实际 xacro，传 `ros2_control_hardware_type:=isaac_sim` 和实际 `isaac_prim_path:=...`，确认输出包含 `IsaacSimSystem` 及正确 prim。展开只是静态检查，不启动控制器。

Isaac 打开测试场景并按该机器人的启动顺序 Play 后，再验：

```bash
ros2 node list
ros2 control list_controllers -c /controller_manager
ros2 control list_hardware_interfaces -c /controller_manager
timeout 10 ros2 topic echo /clock --once
timeout 10 ros2 topic echo /joint_states --once
```

有命名空间时替换控制器和话题路径；只要求本次模式需要的控制器 active。然后进入接入流程的验收 A。

升级机器人描述后，用新生成的 planning URDF 核对 USD 装配。比较同一帧、同一坐标系下的左右 TCP 间距和实测关节 FK，避免共同的底盘平移掩盖装配偏差。若双侧有方向相反的恒定误差，检查臂型、初始变换和固定关节锚点。W2 的 M6_CCS 曾出现每侧 6 mm 的偏差。使用相同随机布局复测，不放宽放置判据。
