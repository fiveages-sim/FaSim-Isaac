# FaSim 合成数据采集（sdg）

在**正在运行编排**的 Isaac Sim 会话里旁路采集训练数据：相机 RGB-D、关节角
（实测 + 指令）、末端位姿（实测 + 指令）、交互物体位姿。

采集挂在 `physics step` 回调上，与渲染/控制在同一个 `app.update()` 时钟里，
不接管控制。图像渲染和数据写盘仍会消耗资源，正式采集前应检查控制稳定性、墙钟吞吐和相机有效更新频率。

---

## 阅读入口与适用范围

新电脑按[SDG Handbook](../../docs/SDG_HANDBOOK.md)完成部署。[接入 Skill](../../.agents/skills/fasim-sdg-onboarding/SKILL.md)用于盘点已有环境和新增任务。本文说明采集接口，旧版话题采集对照和早期实验见[归档目录](../../docs/archive/README.md)。

## 快速开始

一键编排和一键采集支持存量工作区及自包含项目根目录。新项目按[项目编排 Skill](../../.agents/skills/fasim-project-motion-generation/SKILL.md)组织并独立验证。[W2 叶片示例](configs/fiveages_w2/tasks/siemens_transfer_blade.yaml)按项目任务键绑定，启用 `motion.require_judge` 后自动采集会核对本轮报告及独立放置判据。接入前先查[工作区绑定和 Judge 验收](../../docs/SDG_HANDBOOK.md#7-motion-generation-接入接口物体和流程)。

新机按[手册第 1、2 节](../../docs/SDG_HANDBOOK.md#1-拉取仓库并核对分支)获取本分支及配套编排环境，初始化父仓指定的资产提交。W2 另需 robots 内的 Gen2。复现任务时跳过 FaSim 菜单 1、2。

在 FaSim 根目录运行 `./init.sh --install-sdg`、`./init.sh --check-sdg`。使用 `./run.sh --physics physx --kit-profile sdg` 启动并确认实际引擎为 PhysX 再加载项目场景。G1 等站立策略触发 Play，G1D、W2 直接 Play。另开终端进入扩展目录。

```bash
cd ~/FaSim-Isaac/exts/fasim.replicator.sdg
./scripts/sdg.sh doctor
./scripts/sdg.sh motion --check --robot unitree_g1d --task sinopec_test_tube
./scripts/sdg.sh
```

在菜单中选择机器人、任务和批次。先验证独立编排，恢复初态后再执行一键数采。核对每轮任务标签和相机检查结果，详见[交互与批次](../../docs/sdg/SDG_INTERACTIVE_BATCHES.md)。

## 部署

### 前置

| 项 | 要求 |
|---|---|
| Isaac Sim | 6.2.0 及以上；参考机器为 6.2.0-rc.14，换版本需复测，6.0/6.1 不作为本链路部署基线 |
| Python（终端侧） | 3.10+，需 `numpy` + `PyYAML` |
| Python（导出 LeRobot） | 需 `lerobot` + `pyarrow` + `av`（见下） |
| ROS 2 | 采集 CLI 不依赖 ROS；内部运控、动作编排、物体查询及在线末端回放需要相应 ROS 环境。 |

### 1. 让 Isaac 加载扩展

使用上面的安装命令或 `./init.sh` 菜单 6，完成后重启 Isaac。菜单 5 还会更改启动环境与脚本授权。

**验证加载成功**：Isaac 终端应打印：

```
[sdg] ========================================================
[sdg] 数采扩展已就绪
[sdg]   扩展根目录 : .../exts/fasim.replicator.sdg
[sdg]   数据根目录 : /home/<user>/fasim_data
[sdg]   指令 socket: /home/<user>/fasim_data/.runtime/capture.sock
```

或者跑 `./scripts/sdg.sh doctor`，`Isaac 进程` 与 `指令 socket` 都正常即可。

### 2. 终端侧解释器

采集、状态和停止命令通过 Unix socket 与 Isaac 扩展通信，CLI 解释器需要 NumPy 和 PyYAML。项目编排还需要 lerobot_ros2 的 `.venv` 及对应 ROS 工作空间。导出使用独立的 `.venv-train`。

内置 FK 使用 NumPy。只有 `fk --self-test` 交叉验证才需要 Pinocchio。

`sdg.sh` 会自动挑合适的解释器；也可显式指定：

```bash
export SDG_PYTHON=/path/to/python3        # 主 CLI
export SDG_FK_PYTHON=/path/to/python      # FK 工具使用 NumPy 和 PyYAML
export LE_ROBOT_PYTHON=/path/to/python    # export（需要 lerobot）
```

### 3. LeRobot 导出（可选）

导出使用 `lerobot_ros2` 的 `.venv-train`。按手册第 10 节指定解释器并验证视频解码、夹爪和 EE 语义。检查自身安装时先看 `./scripts/sdg.sh export --help`。编排环境 `.venv` 保持 ROS 所需的 NumPy 版本。

### 4. 自检

```bash
./scripts/sdg.sh doctor
```

检查项：扩展根目录、数据根目录、Isaac 进程、指令 socket、崩溃残留
（残留 socket / `status=capturing` 的会话 / 0 帧空目录）。

---

## 配置：机器人与任务隔离

机器人资产路径、相机和采集项主要在配置目录中隔离。当前代码仍包含参考任务映射与插入任务判据，适配边界见下文：

```
configs/
├── _default.yaml                 # 全局默认（输出目录、物理参数）
└── <robot_key>/
    ├── robot.yaml                # 机器人级：怎么找到它、怎么读它的位姿
    └── tasks/
        └── <task_key>.yaml       # 任务级：场景、相机、交互物体
```

### `robot.yaml` —— 机器人级

| 字段 | 作用 | 换机器人要改吗 |
|---|---|---|
| `articulation_prim` | Isaac 里 articulation 的根 prim | ✅ 必改 |
| `base_prim` | 底盘 prim（世界→机体换算） | ✅ 必改 |
| `ee_prims` | 名义 tcp frame（诊断对照用） | ✅ 必改 |
| `ee_links` | **末端真值来源**：父刚体 + 固定偏移 | ✅ 必改 |
| `planning` | **末端指令位姿来源**：运控 URDF + ee_frames | ✅ 改 `ee_frames` |
| `gripper_joints` | 夹爪关节名 | 视情况 |
| `expected_dof_count` | 关节总数（自检用） | 视情况 |

### `tasks/<task>.yaml` —— 任务级

| 字段 | 作用 |
|---|---|
| `scene_usda` | 场景文件（相对仓库根或绝对路径） |
| `variant_selection` | 打开场景后要切的 variant（如 `ROS: fiveages`） |
| `cameras` | 相机列表：`name` / `prim` / `resolution` / `depth` |
| `tracked_prims` | 需要记录位姿的物体：`<label>: <prim_path>` |

### 接入一个新机器人 / 新任务

```bash
mkdir -p configs/<new_robot>/tasks
cp configs/unitree_g1d/robot.yaml configs/<new_robot>/robot.yaml
# 改 articulation_prim / base_prim / ee_links / planning.ee_frames
$EDITOR configs/<new_robot>/tasks/<new_task>.yaml
```

新项目的 `motion.workspace` 指向项目根，`motion.robot` 对应 `env/<Brand>/robot.yaml` 的 `key`，`motion.task` 对应 `task_configs/<robot_key>/` 内的任务键。同名任务按机器人区分。`motion.scene` 可覆盖任务默认预设，CLI 的 `--scene` 优先。先运行 `motion --check` 验证实际编排环境中的绑定。内置判据包括插管和 [placement_sequence](../../docs/sdg/SDG_PLACEMENT_COMPLETION.md)。其他任务须确认评估语义，必要时采用人工验收。

若目录下只有一个候选，`sdg.sh` 会自动选中；有多个才问。

### `ee_links` 与 `planning` 为什么要分开

这是本项目最容易混淆的一点，但必须分开：

| | `ee_links` | `planning` |
|---|---|---|
| 给出什么 | 末端**实测**位姿 | 末端**指令**位姿 |
| 数据来源 | `RigidPrim` 直读 PhysX | 运控 URDF + 关节指令角做 FK |
| 训练用途 | observation | **action** |
| 依赖 | 无 | 需要运控那份 planning URDF |

为什么实测不能直读 tcp：tcp 是纯 Xform（fixed joint 的子 frame），而
newton kit 关了 PhysX→USD/Fabric 同步（`updateToUsd=false` /
`fabricUpdateTransformations=false`），所以 `XformPrim` 任何后端都读到
**authoring 静态值**（实测 765 帧偏离 0.0mm）。必须读父刚体再叠固定偏移。

为什么指令位姿要用 FK：指令位姿只存在于运控 MPC 内部，Isaac 侧只有关节
指令角 `joint_pos_cmd`（`get_dof_position_targets`，与实测无时间滞后）。
用运控**自己加载的那份** planning URDF 做正解，与 `eeFrame` 同源。

### `planning.urdf` 的解析规则

```yaml
planning:
  urdf: auto          # auto=从运控缓存自动找 / none=关闭 / <path>=显式
  cache_dir: ""       # 留空 = $OCS2_PLANNING_URDF_DIR 或 /tmp
  ee_frames:          # 对应运控 .info 里的 eeFrame / eeFrame1
    left: left_tcp
    right: right_tcp
```

运控缓存布局（见 `robot_common_launch/common/robot_utils.py`）：

```
$OCS2_PLANNING_URDF_DIR (默认 /tmp) / ocs2_ros2 / <robot> / planning_urdf / <hash>.urdf
```

hash 由 xacro 映射参数决定、无法复算，所以按 **mtime 取最新**（改过配置会
生成新 hash）。多机器人、多配置或旧缓存并存时，最新文件不一定属于当前会话；应核对日志或显式填写本次运控使用的路径。

设 `urdf: none` 可关闭 FK。末端回放退回实测位姿时，语义已不同于指令轨迹；误差需要在当前机器人上测量，不能沿用参考实验的数值。

---

## 数据字段：什么是真值，什么是命令

`episode.npz` 里同一个量常常有两份，混用会让训练效果变差：

| 字段 | 语义 | 训练用途 |
|---|---|---|
| `joint_pos` | 实测关节角（PhysX） | **observation** |
| `joint_pos_cmd` | 下发给 drive 的目标关节角 | **action** |
| `<side>_pos` / `_quat` | 末端实测位姿（刚体读） | **observation** |
| `<side>_cmd_pos` / `_cmd_quat` | 末端指令位姿（FK 反算） | **action** |
| `<side>_pos_xform` / `_quat_xform` | Xform 直读的静态对照值 | **忽略**（仅诊断） |
| `obj/<label>_pos` / `_quat` | 交互物体位姿（刚体读） | observation |
| `<cam>_rgb` / `<cam>_depth` | 相机图像 | observation |
| `<cam>_K` / `cam/<cam>_pos` / `cam/<cam>_quat` | 相机内参 + 世界位姿 | 点云/标定/投影 |

### 相机内参是什么（合成数据的基石）

**一句话**：内参把「图像上的像素坐标」换算成「相机眼里的三维方向」，是相机的
出厂规格。

相机拍到 2D 图，但训练/建图需要 3D。同一个物体在图像上是 `(320,240)` 这个
像素点，但它可能在正前方 1 米或 3 米 —— **像素坐标本身不含深度**。内参就是
那个换算公式的系数。

`run_03` 实测：

```
fx = 465.51    fy = 465.51     焦距（以像素为单位）
cx = 320.0     cy = 240.0      主点（光轴打在图像上的位置）
```

矩阵形式：::

    K = [ fx   0   cx ]      [465.51    0    320]
        [  0  fy   cy ]  =   [   0   465.51  240]
        [  0   0    1 ]      [   0     0      1 ]

| 参数 | 含义 | 你的值说明 |
|---|---|---|
| `fx`/`fy` | 焦距（像素）。越大视野越窄 | 465.51 → 水平视场约 69° |
| `cx`/`cy` | 光轴与图像平面交点 | 320/240 = 640×480 的正中心 |

`fx == fy` 说明像素是方的。若不等，说明渲染分辨率与相机 aperture 的宽高比
不匹配、画面被拉伸。

**三个关键用途**：

1. **深度图 → 点云**（最常用）::

       X = (u - cx) * Z / fx
       Y = (v - cy) * Z / fy
       Z = Z                    # u,v 是像素坐标，Z 来自 depth

   没有内参，深度图只是一张灰度图。

2. **三维点 → 像素**（投影）：::

       u = fx * X / Z + cx
       v = fy * Y / Z + cy

   用来验证「机器人在图像里的位置」与 `joint_pos` 是否一致。

3. **多相机融合**：两个相机看同一物体，靠各自内参 + 外参才能把点云拼到
   同一世界系。

**内参 vs 外参**：内参（`K`）描述相机内部（焦距/主点），外参
（`cam/<name>_pos` + `_quat`）描述相机在哪、朝哪。合起来才是一次完整投影::

    世界坐标 ──外参──> 相机坐标 ──内参──> 像素坐标

内参每帧不变（焦距固定），所以逐帧存是冗余的；外参**必须逐帧存** —— 腕部
相机随手臂运动，位姿一直在变。

**相机世界位姿怎么读的**：来自 Replicator 的 `camera_params` annotator 里的
`cameraViewTransform`，**不是**刚体读取。注意它是**世界→相机**的 view matrix
（不是相机→世界），所以相机位姿要求逆：::

    R_cam_from_world = R_view.T
    t_cam = -R_cam_from_world @ t_view

该矩阵是行主序 4×4 展平（平移在 `[3],[7],[11]`）。内参则必须从
`cameraProjection` 推（`fx = 0.5*P[0]*W`），**不能用 `cameraAperture` 比例算**
—— 本机 aperture 是 16:9 而渲染 640×480 是 4:3，那样算会得到 fy 错 34%。
详见 `scripts/probe_camera_params.py`（升级 Isaac 后用它复核字段）。

**为什么 action 必须是 cmd 不是 actual**：

```
编排:   目标 → 运控 → 实测 = 目标 − 7~9mm      ✅
回放:   实测 → 运控 → 实测 − 7~9mm            ❌ 稳定偏下
```

实测末端比指令低 `mean 7.2mm / max 32mm`、`dz +6.4mm`（实测值）。
用实测当 action，部署时运控会二次叠加同一个稳态误差 —— 这就是
「抓取位置稳定偏下 2-3cm」的成因。

---

## 回放的行为（重要）

回放结束后**停在最后一帧的姿态，不把控制权交还运控**，也不复位关节。

原因：交还时运控重新激活，它的初始状态和当前姿态有偏差 → 关节被猛拉
（表现为「机器人突然抽一下」），偶尔还会把控制器状态机搞乱。而实际流程是
回放完看一眼 → 关仿真（环境随之重置），交还没有任何后续使用者。

需要旧行为时加 `--restore-cm`（复位关节 + 恢复控制器）。

---

## 命令一览
| 命令 | 作用 | 需要 Isaac |
|---|---|---|
| `sdg.sh` | 交互式主菜单 | 否（采集时需 Isaac 在跑） |
| `capture` | 开始采集 | Isaac 需在跑 |
| `status` / `stop` | 查看/结束采集 | Isaac 需在跑 |
| `list` | 列出已有会话（帧数/相机/是否已 pack） | 否 |
| `pack` | 会话 → `episode.npz`（含指令位姿反算） | 否 |
| `diag` | 一键体检（7 项） | 否 |
| `shots` | 相机联络图 | 否 |
| `bench` | 评测指标（帧率/对齐/体积/完整性） | 否 |
| `trim` | 切任务片段 | 否 |
| **`export`** | **导出 LeRobot 数据集** | 否（需 lerobot 环境） |
| **`export-check`** | **校验导出产物能否被官方 loader 加载** | 否（需 lerobot 环境） |
| `fk` / `fk-diag` | FK 对拍 / 回放体检 | 否 |
| `live` | 同实例回放（joints / ee） | 是 |
| `doctor` | 环境自检 + 崩溃残留检查 | 否 |

`fk` / `diag` / `fk-diag` 会优先找带 pinocchio 的 python
（`SDG_FK_PYTHON` 可指定）；找不到也能跑 —— 本项目的 FK 是**纯 numpy** 实现，
pinocchio 只用于可选的对拍自检。

---

## 数据体检

采完后将 `SESSION`、`ROBOT` 和 `EPISODE` 分别设为实际会话目录、机器人键和打包后的 NPZ 路径，逐项检查后再训练。

```bash
./scripts/sdg.sh pack "$SESSION" --robot "$ROBOT"   # 看「末端指令位姿」是否写入
./scripts/sdg.sh diag "$EPISODE"               # 7 项体检，末尾给结论
./scripts/sdg.sh shots "$SESSION" --segment        # 拼图，人眼确认画面
```

`diag` 的 7 项：

1. 末端位姿是动态值还是死值
2. 末端 vs FK 交叉验证（应 < 5mm）
3. 关节角口径（有没有 `joint_pos_cmd`）+ drive 稳态误差
4. 时间轴（帧间隔来源、抖动）
5. 末端与交互物体的接近量
6. 物体位姿（静止的不该动、被操作的要动）
7. 相机（RGB 统计、深度范围、RGB/深度尺寸一致性）

**注意**：`shots` 只做量化检查（全黑/全白/冻结/尺寸不符），画面内容仍需
人眼看拼图 —— 看得到物体、夹爪、抓取过程才说明采到了有用的图像。

---

## 采集频率与物理步频

`every` 的语义是**每 N 个物理步采一帧**，所以帧率不是独立参数，而是：

```
每帧仿真时长 = every / physics_hz      （physics_hz 是"设定值"）
```

### 设定值 vs 实际值（务必分清）

| | 是什么 | 本机值 | 影响什么 |
|---|---|---|---|
| **设定值** `physics_hz` | 物理步长配置，`dt = 1/hz` | **200 Hz**（场景 `physxScene:timeStepsPerSecond`） | **仿真时间轴**、帧率换算、export 的 fps |
| **实际值** `physics_hz_wall` | 墙钟每秒真跑多少物理步 | **约 177 Hz**（RTF≈0.89；3 相机采集时约 130 Hz） | 只影响"跑得多快"，**不改时间轴** |

**时间轴一律用设定值换算。** 用实际值会让数据整体偏 13%（177 vs 200），
表现是回放时手"到得早/晚"，很难查 —— commit `5c75702` 曾把 5.876ms
（177Hz 的步长）当真值"修正"5ms 硬编码，被 `fix01` 反证。

两者都显式落在配置和代码里：

```yaml
# configs/_default.yaml
record:
  physics_hz: 200              # 设定值：与场景 timeStepsPerSecond 一致
  physics_hz_wall_baseline: 177 # 实际值：本机实测基线，只用于日志预估
```

```python
# scripts/live_capture.py 模块级常量（配置留空时的兜底）
PHYSICS_HZ_SETTING_DEFAULT = 200.0   # 设定值
PHYSICS_HZ_WALL_BASELINE   = 177.0   # 实际值基线（诊断用，不参与换算）
```

按 177 基线，`every=10` 的 20 fps 仿真时间在墙钟上只能跑到约 **17.7 fps**
—— 这正是旧文档里 "every=10 ≈ 17.7fps" 的来历：那个数字是**墙钟帧率**，
不是仿真时间帧率。两个都合理，但不能混着说。

### 按任务配置

物理步频定义在**场景资产**里，不同任务用不同场景就可能是不同步频，
所以它是任务级配置：

```yaml
# configs/<robot>/tasks/<task>.yaml
record:
  physics_hz: 200      # 与场景 physxScene:timeStepsPerSecond 一致
```

采集开始时会读场景的实际配置值与之对账，不一致打 WARN（**以场景为准**）：

```
WARN 物理步频不一致：unitree_g1d/xxx 声明 100 Hz，场景设定 200.00 Hz。
     **以场景为准** —— 该任务的 record.physics_hz 需要更新，否则
     every 换算出的帧率会错 2.00x
```

启动时会分三行打印清楚：

```
物理步频（设定值）: 200.0 Hz  dt=5.000ms
                    [scene: physxScene:timeStepsPerSecond] 本任务 every=10
→ 每帧仿真时间 50.00 ms = 20.00 fps（仿真时间口径，时间轴以它为准）
物理步频（实际值）: 本机基线约 177 Hz (RTF≈0.89)
→ 预计落盘 17.7 fps 墙钟（相机越多越低；只影响跑多快，不改时间轴）
```

没写 `physics_hz` 也能跑（用场景实测值），只是菜单里的帧率档位会标"未知步频"。

### 常用档位（200Hz 场景）

| `every` | 每帧仿真时长 | 帧率（仿真时间） |
|---|---|---|
| 5 | 25 ms | 40 fps |
| 7 | 35 ms | 28.6 fps |
| **10** | **50 ms** | **20 fps** ← 推荐 |
| 20 | 100 ms | 10 fps |
| 40 | 200 ms | 5 fps |

实际墙钟帧率会低于这个值（受 RTF 限制，实测 3 相机时约 13 fps 墙钟）。
**跨方案比较时用 `physics_steps / duration_sec`**（物理步/秒），
那是与渲染开销无关的真实仿真速度。注意它量的是"实际值"，
不要拿它做时间轴换算。

---

## 目录结构

```
exts/fasim.replicator.sdg/
├── configs/                      机器人/任务配置（唯一需要改的地方）
├── fasim/replicator/sdg/
│   ├── live_capture.py           ← 实际采集逻辑（由扩展调用）
│   ├── live_replay.py            同实例回放（joints / ee）
│   ├── fk.py                     纯 numpy FK（末端指令位姿 + 离线对拍）
│   ├── pack.py                   会话 → episode
│   ├── episode.py                episode 格式
│   ├── config_io.py              配置加载
│   ├── renderer.py               层2 离线渲染
│   └── scripts/extension.py      随 Isaac 加载的 socket 服务
└── scripts/
    ├── sdg.sh                    统一入口（无参数 = 菜单）
    ├── sdg_menu.py               交互式主菜单
    ├── cli.py                    子命令实现
    ├── camera_shots.py           相机联络图
    └── probe_camera_params.py    相机参数字段探针（升级 Isaac 后自查用）
```

---

## 已知限制 / 后续

- **物体回放**只做了「复位到第 0 帧后交给物理」（`--no-reset-objects` 可关）。
  逐帧强制摆放物体未实现 —— 那份给纯渲染合成数据用，需要时再加。
- **`_xform` 字段**是诊断对照值，训练时必须忽略。
- 相机参数依赖 `camera_params` annotator（Isaac 6.2 实测可用）。升级后跑
  `python.sh scripts/probe_camera_params.py` 复核字段与布局。
