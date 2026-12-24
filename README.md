# FaSim-Isaac

FaSim-Isaac 将机器人与场景 USD、Isaac 内置 ROS 2 运控和 SDG 数据采集放在同一条仿真工作流中。项目维护场景与动作编排 YAML，`lerobot_ros2` 提供编排、训练和推理入口，机器人描述和控制器来自独立的 ROS 2 工作空间。

## SDG 快速入口

| 目标 | 从这里开始 |
|---|---|
| 新电脑部署、接入已有机器人 | [SDG Handbook](docs/SDG_HANDBOOK.md) |
| 新项目目录、动作编排、Judge 与分阶段验证 | [项目编排 Skill](.agents/skills/fasim-project-motion-generation/SKILL.md) |
| 让智能体盘点环境或接入采集任务 | [fasim-sdg-onboarding](.agents/skills/fasim-sdg-onboarding/SKILL.md) |
| 配置随机化、成功判据、导出与回放 | [文档目录](docs/README.md) · [扩展接口](exts/fasim.replicator.sdg/README.md) |
| 排查旧版本问题 | [历史记录与替代关系](docs/archive/README.md) |

SDG 支持按机器人、任务和批次管理数据，一键启动项目编排或随机化采集。采集从仿真读取 RGB-D、关节、末端和物体状态，支持任务判定、裁剪、打包、质检与 LeRobot 导出。G1 保留原工作区。G1D 试管与 W2 方块接力在项目根目录组织编排。新结构参考 [Siemens 叶片单轮接入](docs/SDG_HANDBOOK.md#73-绑定到-sdg)，自动采集可同时核验编排 Judge 和仿真几何。W2 的完整在线策略仍待验收。

### 已安装 Isaac Sim 时一键安装插件

在仓库根目录运行。参考环境为 Ubuntu 24.04、Python 3.12、ROS 2 Jazzy 和 Isaac Sim 6.3。非默认安装可先执行 `export ISAACSIM_DIR=/实际安装目录`。

```bash
./init.sh --install-sdg
./init.sh --check-sdg
```

第一条命令安装 SDG、ROS2 Control 和舵轮扩展，第二条只读核查链接与 Kit 依赖。安装使用 Python 3.11+，可重复执行。它不会拉取资产、编译 ROS 工作空间或修改脚本授权。升级 Isaac 后重新执行。新电脑按手册第 1、2 节补齐资产、运控和编排环境。

### 运行第一轮

W2、G1D 使用支持项目发现的 composer，原有 SDG 机器人键和任务键不变。先按[手册第 7 节](docs/SDG_HANDBOOK.md#7-motion-generation-接入接口物体和流程)核对 composer 版本、机器人键、编排任务和场景预设，再做一键编排与采集预检。

1. 在 FaSim 根目录执行 `./run.sh --physics physx --kit-profile sdg`（6.3 默认统一入口即以 PhysX 启动；若仍用 6.2 则需先确认/切回 PhysX）。启动完成后确认实际引擎为 PhysX，再打开任务 YAML 的 `scene_usda`。W2 接力选 `env/W2/default.usda`，G1D 试管选 `env/G1D/default.usda`，G1 仍选 `env/G1/room.usda`。每次重启重复此顺序。
2. G1D 和 W2 直接 Play。双足 G1 按手册第 13 节让站立策略触发 Play。`ROS=fiveages` 已启动内部控制器时，避免为同一机器人再启动外部控制器。
3. 另开终端回到仓库根目录，执行以下命令。`motion --check` 验证任务映射和编排接口导入，不发送动作。

```bash
SDG=./exts/fasim.replicator.sdg/scripts/sdg.sh
"$SDG" doctor
"$SDG" motion --check --robot fiveages_w2 --task parcel_relay
"$SDG"
```

菜单中选择机器人、任务和独立批次，先验证一键编排。恢复物体初态后再做一轮一键数采，核对 `session.json` 中的任务判定和相机质量。G1/G1D 对应 `unitree_g1` 或 `unitree_g1d`，任务为 `sinopec_test_tube`。

## 仓库与仿真环境初始化

### 1. 新机克隆与 SDG 资产初始化

本分支搭配 lerobot_ros2 `feature/judge` 开发新项目。完整验证工具见[编排版本对照](docs/SDG_HANDBOOK.md#23-lerobot_ros2-编排环境)。下列命令适用于新电脑，已有仓库先查看 `git status -sb` 和本机配置。仅安装 Isaac 插件时只需 FaSim 仓库和上面的插件安装命令。

```bash
cd ~
git lfs install
git clone --branch feature/consolidate-skills --no-recurse-submodules git@github.com:fiveages-sim/FaSim-Isaac.git
git clone --branch feature/judge --no-recurse-submodules git@github.com:fiveages-sim/lerobot_ros2.git
cd ~/FaSim-Isaac
git submodule update --init --checkout -- robots environment/fiveages_env environment/fa-project-usd
git submodule status -- robots environment/fiveages_env environment/fa-project-usd
```

W2 还需在 FaSim 根目录执行以下命令。

```bash
git -C robots submodule update --init --checkout -- humanoid/FiveAges/Gen2
git -C robots submodule status -- humanoid/FiveAges/Gen2
```

**资产保留上一级仓库指定的提交。** 子模块处于 detached HEAD 属正常情况。新机部署跳过下面的菜单 1、2 及 `--update`，避免跟随资产仓库的分支更新。按[手册第 1、2 节](docs/SDG_HANDBOOK.md#1-拉取仓库并核对分支)复核提交，并准备运控和编排环境。

### 2. 运行初始化脚本

```bash
./init.sh
```

脚本运行后首先选择操作类型：

#### 操作 1：初始化仓库（拉取子模块并切换到目标分支）

进入后勾选要初始化的子模块（列表来自顶层 `.gitmodules` 与 `submodules_visibility.conf`）：

- **public** 项默认勾选；**private** 项默认不勾选（需要对应仓库访问权限）
- 终端：↑/↓ 移动、空格勾选、`a` 全选、`n` 仅 public、Enter 确认、`q` 取消
- 非交互终端（管道/CI）：回车=仅 public，`a`=全选，或输入序号在 public 之外额外勾选
- 勾选嵌套子模块时会自动勾上其顶层父模块（例如 `robots`）
- 多次运行是**追加**：只 `update --init` 勾选项，不会卸载已有子模块

脚本会自动完成子模块初始化、分支切换并更新到最新提交。

#### 操作 2：更新子模块

不进入勾选菜单。已检出的子模块（含以前勾过的 private）会更新；尚未初始化的 public 会补拉；尚未初始化的 private 跳过。嵌套 public 会带上其顶层父模块。

默认保留当前分支，避免调试分支被切走。当前是 detached HEAD 时，改用 `.gitmodules` 的 `branch`（缺省 `main`）。本地改动会先暂存，落后远程时用 merge，冲突会列出文件。

```bash
./init.sh --update                      # 或 -u，保留当前分支
./init.sh --update --default-branch     # 或再加 -d，切换到 .gitmodules 分支
```

交互菜单第 2 项会再问一次是否切换到默认分支。主仓库本身不会 `git pull`。

#### 操作 3：加载 ArtVIP 场景

用 Isaac 自带的 Python 运行 `tools/artvip_kitchen.py download`，把官方数据下到 `environment/ArtVIP/`。场景组件在 `environment/artvip-usd`，不再转换出 `ArtVIP-fasim`。

#### 操作 4：配置 Isaac ROS2 Jazzy Workspace

可选 Isaac Sim 版本（菜单会查询 GitHub 最新 3 个稳定 tag，失败则回退 `config/fa_sim.conf`），下载对应 ROS workspaces，提取 `jazzy_ws` 到 `isaac_jazzy_ws/`，安装 rosdep / colcon 依赖，构建工作空间并写入 `~/.bashrc`。也可通过环境变量指定：`ISAAC_SIM_VERSION=6.3.0 ./init.sh`

#### 操作 5：安装完整扩展、环境隔离和脚本静默

只改本机 Isaac 安装目录（默认 `${HOME}/isaacsim`，可用 `ISAACSIM_DIR` 覆盖），不拉子模块、不构建 ROS 工作空间。重装 Isaac 后需要再选一次。正在运行的 Isaac 要重启后才生效。

- **舵轮控制节点**：`exts/fasim.steering.nodes` → `extsUser/`，写入 full / fabric / streaming kit（兼容 6.2 的 newton kit）。Linkhou / Taku 用 `SwerveController`，避免 ScriptNode 关掉 Action Graph。
- **ROS2 Control 节点**：`exts/fasim.ros2.nodes` → `extsUser/`，同上 kit。提供 `ROS2ControlLaunch`（in-process ControllerManager / emit_control，G1D·G1·W2 等）。
- **SDG 扩展**：`exts/fasim.replicator.sdg` → `extsUser/`，写入所用 kit 的扩展依赖。启动后用 `sdg.sh doctor` 检查通信。
- **ROS / pink 策略**：`./run.sh` 设 `FASIM_FULL_HOST_ROS=1`——保留完整 `/opt/ros` LD+AMENT（workspace 在前），只清 PYTHONPATH，并请求禁用 `isaacsim.robot_motion.pink*`（与 apt pinocchio/eigenpy 冲突）。原版 `isaac-sim.sh` 仍走强隔离（剥掉 `/opt/ros` LD），好让 pink 示例能开。
- **脚本静默**：`opt_in = true` 与 `ignoreWarningDialog = true`（授权残留 ScriptNode、跳过 ArtVIP 行为脚本弹窗）。

#### 操作 6：一键安装 SDG 与配套扩展

等价于 `./init.sh --install-sdg`。安装器检查同名路径，首次修改前备份 Kit 配置。安装路径与现有链接冲突时会停止并提示检查。

### 3. 启动 Isaac Sim

```bash
./run.sh              # 普通 GUI
./run_headless.sh     # Headless Streaming
```

启动时先展示已保存的默认配置，再选：

1. **使用已选默认配置**（直接启动）
2. **重新选择**：物理引擎 PhysX/Newton、GUI Fabric 模式开关（`isaac-sim.sh` / `isaac-sim.fabric.sh`）、CPU performance、ROS2 工作空间、Kit 预设档位（及 headless 实例号）

重新选择后可写入 `config/fa_sim.local.conf` 作为下次默认。

以下为通用启动示例（6.3 起 PhysX 与 Newton 统一通过 `isaac-sim.sh` / `isaac-sim.streaming.sh` 启动，并通过启动参数选择默认激活引擎；GUI 下按需加 `--fabric` 启用 `isaac-sim.fabric.sh`）。SDG 任务按上方「运行第一轮」的顺序启动，先确认 PhysX，再打开场景。

```bash
./run.sh -y --physics physx --cpu auto --ros-ws ~/ros2_ws
./run.sh -y --physics physx --fabric                 # → isaac-sim.fabric.sh
./run.sh -y --physics physx --kit-profile sdg        # → SDG 采集推荐档位
./run_headless.sh -y --physics newton --instance 1   # → isaac-sim.streaming.sh（Newton）
./run_headless.sh -y --physics physx --instance 0    # → isaac-sim.streaming.sh（PhysX）
```

另：若 `RMW_IMPLEMENTATION=rmw_zenoh_cpp`，自动启动 Zenoh router，退出时清理。

### 配置说明

脚本共用 bash 配置文件；运控工作空间路径按本机填写：

| 文件 | 说明 |
|------|------|
| `config/fa_sim.conf` | 仓库默认配置（提交 git）：Isaac 路径、版本列表、apt 依赖等 |
| `config/fa_sim.local.conf` | 本机覆盖（gitignore）：交互保存或手改 |

```bash
cp -n config/fa_sim.local.template.conf config/fa_sim.local.conf
# 编辑 ISAACSIM_DIR / RUN_PHYSICS_BACKEND / RUN_ROS2_WS 等
```

---

## 文件结构

```
FaSim-Isaac/
├── init.sh                       # 一键初始化；选项 6 或 --install-sdg 安装配套扩展
├── run.sh                        # Isaac Sim 普通 GUI 启动（交互选配置）
├── run_headless.sh               # Headless Streaming 入口
├── exts/fasim.steering.nodes/    # 舵轮控制 OmniGraph 节点
├── exts/fasim.ros2.nodes/        # ROS2ControlLaunch / emit_control
├── exts/fasim.replicator.sdg/   # 数采、随机化、编排启动与回放
├── tools/artvip_kitchen.py       # 下载官方 ArtVIP
├── config/
│   ├── fa_sim.conf               # 共用配置（init / run）
│   └── fa_sim.local.template.conf

├── submodules_visibility.conf    # 嵌套子模块 public / private 配置
├── robots/                       # 机器人 USD 资产（Git 子模块）
├── environment/
│   ├── fiveages_env/             # 场景 USD 资产（Git 子模块）
│   ├── fa-project-usd/           # Fa Project USD 资产（Git 子模块，private）
│   ├── ArtVIP/                   # 原版下载（gitignore）
│   └── artvip-usd/               # 场景组件（payload 官方 ArtVIP）
└── isaac_jazzy_ws/               # ROS2 Jazzy 工作空间（由 init.sh 操作 4 生成）
```

`robots` 内按类型分子目录：人形（humanoid）、机械臂（manipulators）、夹爪（grippers）、灵巧手（dexhands）、传感器（sensors）、支架（stands）等；`environment` 下为场景与项目相关 USD。具体机型与文件名可直接在对应目录中查看。

---

## ArtVIP 场景

原版数据不入库。`./init.sh` 选 **3** 只下载官方数据。场景组件在 `environment/artvip-usd`，机器人 `env/artvip` 直接 payload `scenes/*.usda`。

```bash
python tools/artvip_kitchen.py download              # environment/ArtVIP/
```

未设置 `HF_ENDPOINT` 或 `--endpoint` 时，下载走 `https://hf-mirror.com`。厨房里的开关门、灯光和物理调整写在 artvip-usd 的 object USDA 里，见 `environment/artvip-usd/README.md`。机器人场景文件只保留摆放、物理变体和 GPU 配对缓冲。

---

## License

This package is licensed under the Apache License 2.0. See the [LICENSE](LICENSE) file for details.
