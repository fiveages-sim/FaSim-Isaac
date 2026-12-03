# 项目迁移后复检与资产能力对照（2026-12-03）

这是附加验收记录，不改变 handbook 的部署顺序。范围为当前本机工作树以及当天 fetch 后可见的 description 远程分支；未修改、编译或切换 ros2_ws，也没有实际启动其他型号。

## 1. 残留清理

doctor 扫描整个数据根，不局限于当前选中的 G1D。因此旧 G1 会话一直出现，并不说明新的 G1D 采集异常。

G1 run_009、run_015、run_016 已移到 `~/fasim_data/.doctor_archive/20261203_legacy_g1/`。009 元数据停在 501 帧，实际有 511 帧，全部可读，另存了 `episode.recovered.npz`；没有把中断会话标成任务成功。015、016 为零帧，保留归档以便追溯。另清理了确认拒绝连接的旧 socket。最后 doctor 显示“崩溃残留检查：无异常”；当时 Isaac 未运行。

## 2. 新数据验收

本次实际文件位于 `~/fasim_data/<robot>/sinopec_test_tube/`，不是之前命令示例中的 `fasim_data_handover/project_migration_20261203`。

| 机器人/会话 | 原始帧 | 裁剪帧 | 结束原因 | 左/右 FK 指令与实测位置平均差 |
|---|---:|---:|---|---|
| G1 / run_017 | 327 | 300 | manual | 4.0 / 3.6 mm |
| G1D / run_158 | 659 | 624 | task_completed | 7.5 / 7.4 mm |
| G1D / run_182 | 649 | 629 | task_completed | 7.4 / 7.3 mm |

逐帧读取全部原始 NPZ：capture_errors 均为 0，数值字段无 NaN/Inf；sim_step 间隔均为 10，在 physics_dt=0.005 下对应 20 Hz 仿真采样。三路 RGB/深度均为 640×480，逐帧图像可读，各路 RGB 哈希数等于帧数，没有整帧重复。此项不能代替人工判断曝光、遮挡和视角，也不能将有限深度等同于深度精度验收。

已检查的内容包括三路相机内参及位姿、关节实测和指令、双臂末端位姿及 xform 位姿、试管及两个管架的位姿。G1 为 33 关节，G1D 为 32 关节。

通过正式 `sdg.sh pack` 在临时目录独立重建，使用缓存 URDF 与逐帧 base 姿态进行 FK。G1 使用 `31adc1fb9e44e538.urdf`，G1D 使用 `0f9470065ffe0a2f.urdf`。重建结果与已有 episode 的 `joint_pos_cmd`、左右 `*_cmd_pos` / `*_cmd_quat`、`base_pos` 最大差均为 0。上表误差是指令与实测的跟踪差，不是 FK 算法误差。

注意：完整 `episode.npz` 包含 FK 派生 EE 指令；当前 `episode_trimmed.npz` 保留 `joint_pos_cmd`，但不保留完整 episode 的所有派生 EE、相机和 base 字段。关节动作训练可继续使用裁剪结果；需要 EE 动作训练时不能直接假设裁剪文件已具备这些字段。本次没有改裁剪格式或启动新训练。没有采集的语义分割、力/力矩等通道不属于本次验收。

用户已确认 G1D、G1 的迁移后流程无报错。本次文件检查支持“项目目录迁移后，现有两条采集/编排链路可共存”的结论；不据此宣称其他机器人和所有非 SDG 扩展均经过在线回归，也不宣称 G1 已达到抓取成功要求。

## 3. 本机路径

新增正式 `sdg.sh configure`，用法见 handbook 第 6 节。配置只在本机 `config/sdg.local.json`，不提交。已有环境变量优先；旧 `fa_sim.local.conf` 的同名赋值可能再次覆盖 Isaac，迁移时应清理。本机已将旧的 g1d_retest 数据根覆盖移除，保存当前实际使用的 `~/fasim_data`、`~/fasim_data/.runtime`、`~/lerobot_ros2`。没有移动新数据，也没有自动重启仿真。

新增路径配置测试覆盖 shell 特殊字符和空格、环境变量优先、非法配置拒绝。仓库 16 项测试通过，bash 语法与 git diff 空白检查通过。

## 4. 内部运控资产与 description 对照

检查依据不是名字里有没有 fiveages，而是资产含 `fasim.ros2.nodes.ROS2ControlLaunch`，且 description 能选择 `isaacsim_ros2_control/IsaacSimSystem`。有些 xacro 通过 `robot_common_launch` 的 simulation_hardware 宏间接选择插件，因此只 grep `isaac_sim` 不足以判断。

| Isaac 资产/传入机器人 | 本地 description 源码 | 已检查远程支持位置 | 结论 |
|---|---|---|---|
| Unitree G1 / unitree_g1 | 支持 | Unitree origin/feature/g1-isaac-control | 本地 xacro 展开确认插件及 prim；用户在线流程通过 |
| Unitree G1D / unitree_g1d | 支持 | Unitree origin/main、feature/g1-isaac-control | 同上 |
| FiveAges W2 / fiveages_w2、fiveages_w2r | 支持 | 各自 description origin/main；W2 另有多个功能分支 | 源码匹配，本机安装包不足，未在线验收 |
| RobotEra Star1、XbotL | 支持 | description 父仓库 origin/feature/agilex | Star1 安装空间缺 head.xacro；其余有安装依赖缺失 |
| Zerith H1 | 支持 | description 父仓库 origin/feature/agilex | 源码匹配，未完成本机展开/运行验收 |
| LimX TRON2B_DACH | 支持 | description 父仓库 origin/feature/agilex | 同上 |
| UR5e | 支持 | description 父仓库 origin/feature/agilex | 资产为 demo 模式；未运行验收 |
| Dobot CR5 | 本地旧版未支持 | Dobot origin/main 已支持共享硬件宏 | 资产先行，本地 description 待更新和编译 |
| Galbot One / galbot_one、galbot_charlie | 本地旧版未支持 | Galbot origin/main 已支持 | Robot 变体决定型号；不是固定单一型号 |
| Galbot G1 / galbot_foxtrot | 本地旧版未支持 | Galbot origin/main 已支持 | G1 资产对应 foxtrot，不是 galbot_g1 |
| Galbot Zero | 本地旧版未支持 | Galbot origin/main 已支持 | 本地待更新和编译 |
| Galbot S1 | 支持共享宏 | Galbot origin/main | 源码匹配，未运行验收 |
| AgileX Piper、Piper_H、Piper_L、Piper_X | 当前 piper_description 未支持 | 本次扫描的远程分支未发现对应支持 | 四个资产均传 piper，不能认为四个型号已分别适配 |

上述源代码支持项都找到相关 `.info`，但文件存在不等于模式、TCP 和碰撞参数已验收。当前 G1 资产用 split_body，G1D 用 full_body；不能把 G1 当普通全身控制部署。其余多数资产为 full_body，CR5/UR5e/Piper 为 demo。

本次未改其他型号，也未将远程 description checkout 到本地。除 G1/G1D 外，本机 xacro 展开普遍受缺少安装包或旧安装空间影响，所以不应直接承诺“选 fiveages 后全部能启动”。远程父仓库 main 的子模块指针也不保证等于各 description 子模块的最新 main。

## 5. 当前工作树中的项目级编排结构

已找到以下 `robot.yaml` 与项目内任务配置：

- `Aimbo/2026-04 Bosch German&Poland POC/`：项目根 robot.yaml、task_configs。
- `Fiveages/2026-11 Standard Moving Boxes/`：项目根 robot.yaml、task_configs。
- `Siemens/2026-06 Wind Turbine Blade Detection/`：项目根 robot.yaml、task_configs。
- `Sinopec/2026-10 Test Tube Picking/`：`motion/G1/` 和 `motion/G1D/` 分别作为 workspace，各有 robot.yaml、task_configs，env 链接到项目自身的场景。

Sinopec 采用两个 workspace 是为同一项目下两款机器人分别选择配置，不要求所有项目都采用相同层级。SDG 通过 task YAML 的 motion.workspace / robot / task 明确定位，不再依赖 lerobot_ros2 内的旧 Sinopec 任务路径。这里列的是本地已检出的项目，不是未检出远程分支的完整项目目录。
