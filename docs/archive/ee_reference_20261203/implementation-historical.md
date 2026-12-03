> 历史实现记录：2026-12-03 已撤回运行代码。下文开关、命令和“当前”均描述撤回前版本，不用于现行部署。当前结论见 [归档总说明](../../SDG_CONTROLLER_EE_REFERENCE_ARCHIVE.md)。

# 实验模块：控制器 EE 参考旁路采集 v1

2026-12-03。本模块独立于已归档 handbook 主线。已完成编译与离线验证，G1D 在线时序／性能验收待重启后采样。本版不更改已有 FK action、回放或训练／推理接口。

## 原理与支持范围

`ROS=fiveages` 是资产选择内部运控图的一种配置约定，不是 EE 记录必须具有的名字。FaSim 的 ROS2ControlLaunch 根据 description 生成配置，再调用 Isaac 的 Ros2ControlManager.setup；ControllerManager 在 Isaac 进程内加载标准 ros2_control 控制器，IsaacSimSystem 从 articulation 读状态、写关节目标。read/update/write 由物理 post-step 驱动，可按 update_rate 降频。MPC 求解另有工作线程，不意味着每个物理步都同步求完一次 MPC。

外部 launch 通常把 ControllerManager 放在另一个进程，通过相应硬件接口连接仿真。source 同一个工作空间或设置 use_sim_time，并不会使两个进程的执行顺序自动锁步。外部方式也可以加记录通道，但需要跨进程传输、时间戳及一致性协议。

**本版仅支持同一 Isaac 进程内的 WBC 控制器。** 原因是选择了改动较小的进程内 C ABI 缓存，不是因为资产必须叫 fiveages。不支持外部进程读取，也未接 G1 的 arm controller。以后可扩展共享内存或其他传输，不能让当前 SDG 悄悄加载另一份库假装已连接。

依据：本机 Isaac 扩展 `docs/Overview.md`、`test_integration.py` 的时序测试及 FaSim 启动代码；官方概述见 [Isaac ROS 2 Control](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/ros2_tutorials/robot_control/tutorial_ros2_control.html)、[Controller Manager](https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html)。

## 改了哪些层

| 层 | 本次改动 |
|---|---|
| ocs2_controller_common | 新增固定容量的只读采集缓存与 C ABI，按控制器完整节点名区分生产者；更新／读取用 try_lock，不等待采集线程 |
| ocs2_wbc_controller | 控制周期末输出快照；仅有 SDG 订阅者时采样当前 MRT 已采纳策略对应的参考 |
| SDG | 按机器人配置读取同进程已加载的库，记录时间差、有效标记与参考；pack 原样保留，diag 输出附加报告 |
| G1D robot.yaml | 开启本机实验配置；其他机器人未开启 |

未修改 fasim.ros2.nodes 的启动逻辑、Isaac 自带扩展或其二进制、description、控制目标生成和发布逻辑。lerobot_ros2 不需要修改。

控制器采集发生在已有 MRT update/evaluate 线程，`getCommand()` 与 active policy 对应；不读取 MPC 线程中刚写入但尚未采纳的“最新参考”。参考在 control_time 和命令前瞻时间各插值一次（位置线性插值、方向 slerp），没有新增 FK、IK 或 MPC 求解。记录依旧可能受到后续限幅、保护、关节保持覆盖；所以命名为 reference，不能称为硬件最终执行的 EE。

缓存最多支持 16 个控制器，复制固定大小记录，不通过 ROS 话题、不调用 Python、不落盘。没有订阅者时只检查是否启用。生产者争用时跳过并计数；读者争用时标无样本。重建控制器会改变 epoch，旧读者明确失效。通道注册失败不影响控制，但 SDG 显式启用该功能后会报错。

## 数据含义与连续性

原有 `joint_pos_cmd`、FK 生成的 `left_cmd_pos/right_cmd_pos` 等保持原有语义。新增字段位于 raw 和完整 episode 的 `controller_ref/` 名称空间：

- `pose`、`future_pose`：形状 (2,7)，左右手 xyz＋xyzw，分别为控制时刻与前瞻时刻的参考；记录 frame 和左右 TCP 名称。
- `control_time`、`period`、`sample_sim_time`、`physics_step`、`age_sec`：控制器与采集器各自时刻，以及采集时刻减控制时刻。
- `epoch`、`sequence`、`policy_generation`、`policy_time`、`planned_mode`、`arm_mask`、`coupled`：生产者生命周期、快照和当前策略来源。
- `valid`、`same_tick`、`status`、`dropped`、`read_us`：时效／模式检查、时间戳一致性、异常原因和采集侧耗时。
- `fsm` 是 C++ FSMStateName 的内部枚举（OCS2=4），不是 `/fsm_state` 的发布编码，不能直接比较整数。

`valid=true` 要求双臂独立参考有效、frame/TCP 匹配、数值有限、四元数正常，且年龄在配置范围内。**valid 不等于完全同一物理步**；时间差绝对值不超过 1 微秒时记 same_tick，但这只表示时间戳相等，不证明同一物理步。回调先后、降频和时间重置是否导致固定偏移，需要在线检查。不会自动平移时间戳以制造对齐。

没有新目标消息时，仍可存在正在执行或保持的有效参考。但 HOME、HOLD、关节运动及某些切换阶段没有笛卡尔参考；这些帧保留全套字段、valid=false、pose 为 NaN，并标 no_cartesian_reference。耦合／单臂模式不作为双臂独立 action 使用。不要把这些 NaN 当作原有关节／图像损坏，也不要填旧 EE 值伪造连续参考。

**不直接采用“OCS2 用参考、HOME 用 FK”的混合训练标签。** 两者属于不同控制层级，拼接可能跳变。后续更稳妥的方案是：统一从最终关节命令投影成连续 EE action，内部参考作为独立诊断字段。如果把 FK 移至控制器、复用其模型，可以消除 SDG 额外管理 URDF 的需求，但仍需 FK 运算，并处理 command 限幅／硬件写入阶段和浮动基座。该方案本版未实现。

本版完整 episode 保留参考；trim 的精简产物与 LeRobot export 尚不使用它。当前 80k 模型不应因新增字段而改变输入或 action 语义。

## 开关与重启

SDG 的 `configs/unitree_g1d/robot.yaml` 末尾：

```yaml
controller_reference:
  enabled: true
  controller: /ocs2_wbc_controller
  frame: world
  left_tcp: left_tcp
  right_tcp: right_tcp
  max_age_sec: 0.015
```

controller 必须匹配实际节点完整名称，带命名空间时一起改；frame/TCP 来自实际规划模型，不是任意别名。15 ms 是首轮观测阈值，不是已经测得的同步精度。不要放宽它掩盖时钟偏差。

设 enabled=false 即恢复不读取参考的路径，配置会在下一轮 arm 时读取；其他机器人缺此配置时默认关闭。新 C++ 库需要完整退出并重启 Isaac，不能只 Stop/Play；SDG Python 更新也按重启加载。若报找不到同进程库／生产者，先检查重启与 workspace，不自动退回假装完成实验。

已经编译 ocs2_controller_common、ocs2_wbc_controller。后续仅修改这两包时，在 ros2_ws 根执行：

```bash
source /opt/ros/jazzy/setup.bash
source ./install/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --executor sequential \
  --packages-select ocs2_controller_common ocs2_wbc_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

这是已有依赖环境的增量编译；新电脑首次部署仍用 handbook 的 packages-up-to 命令。

## G1D 首轮菜单验收

1. 完全退出旧 Isaac，经 FaSim run.sh 启动；打开 G1D 原场景，ROS=fiveages，Play。确保没有推理、回放或其他编排在发送目标。
2. 启动正式 sdg.sh，选择 G1D → sinopec_test_tube → **新建批次 ee_reference_v1_日期**，act_train、every=10、2 轮，仍放统一 fasim_data。不要覆盖既有训练归档。
3. 环境自检 → 一键起编排／只预检。物体初态正确后，用“一键数采”运行两轮。采集启动应显示“EE reference 只读采集已启用”。
4. 采集结束查看 session.json 的 controller_reference；数据工具 → diag（或批量 diag）查看完整 episode 的“控制器 EE 参考”报告。不要选 episode_trimmed 做本模块验收。
5. 首轮应看到动作阶段有 ok、HOME/HOLD 有 no_cartesian_reference；检查 age_ms_range、same_tick、policy_generation／sequence、producer_drops。持续 clock_mismatch_or_stale、frame_mismatch、producer_expired 或 reference_sampling_error 都要定位，不能直接拿来训练。
6. 检查原有图像、关节、FK 指令和动作流程没有退化。新参考与 FK 不要求逐值相等：两者代表不同层级，比较时只选有效、坐标一致的帧。
7. 性能对照需另建 enabled=false 批次，保持场景、相机、采样率一致。对比 RTF、控制周期／掉帧、读者耗时；本次离线测试不能替代这个实验。

无需运行新调试包装脚本；菜单与原命令入口不变。

## 首版离线检查（在线后续结果见下一节）

- 两个实际 ROS 包编译成功；安装库的 C ABI 可由 Python 读取。
- 原生双线程压力测试：100,000 次写入尝试，验证快照无撕裂、计数一致、重复注册拒绝、停止订阅与重新注册失效保护。
- FaSim tests 共 35 项通过，含新通道的时间差／过期、frame 不符、HOME、采样异常、单臂／耦合、生产者销毁、pack 保留字段及旧数据兼容检查。
- 在实际安装库上连续读取 3,000 次，采集侧读取／校验耗时 p95 约 42 微秒；仅为离线微基准，不含 WBC 插值、相机、NPZ 落盘或仿真竞争，不能推算整体 RTF。
- Python 语法与 diff 空白检查通过。首版此时尚未进行在线采样；后续已完成两轮用户采集和静置时序观测，结果见下节。新标签闭环和完整性能对照仍未验证。

原生测试复跑方式（在 ros2_ws）：

```bash
EE_COMMON="$PWD/src/arms_ros2_control/libraries/ocs2_controller_common"
g++ -std=c++17 -O2 -pthread -I "$EE_COMMON/include" \
  "$EE_COMMON/src/telemetry/EeReferenceCapture.cpp" \
  "$EE_COMMON/test/test_ee_reference_capture.cpp" -o /tmp/test_ee_reference_capture
/tmp/test_ee_reference_capture
```

FaSim 测试中，设置 SDG_EE_REFERENCE_LIBRARY 为已编译的 common 库绝对路径可运行原生集成项；未设置时这些项明确 skip，不代表通过。使用实际安装库时需 source 同一 ROS workspace，让动态依赖可解析。

## 2026-12-03：诊断修正与物理步时序验证

这一节是实验验收记录，不替代主线的 FK action。

### diag 的模型和相机路径

日常仍从「数据工具 → diag → 当前批次全部」进入，无需改菜单操作。

- 模型默认优先使用会话保存的 `fk_model` 快照；其次读取采集配置、批次的 `config/robot.yaml`，最后才读当前机器人配置。没有机器人身份时，不跨机器人选择缓存。旧数据没有模型快照，若使用同机器人最新缓存，会明确提示它不一定是采集时的版本。
- 新采集在 arm 时复制配置所选的 URDF 到 `raw/<run>/model/`，记录 SHA256、末端 frame、选择时点。pack 沿用这份快照。旧会话首次 pack 时可保存 pack 所用的模型，但明确标记 `selected_at=pack`，不能冒充采集时模型。复制批次交接时保留 `raw/<run>/model/`。`urdf: auto` 仍是缓存候选规则，快照不证明候选一定等于控制器实际加载的文件；需要严格一致时显式配置 `planning.urdf`。
- `planning.urdf`、`planning.cache_dir` 支持环境变量和 `~`；相对路径以所属机器人 YAML 的目录为基准。显式 URDF 不存在时报错；显式缓存目录为空时，不再悄悄换到其他目录。
- 相机首先遵守显式目录，自动模式保留原始 episode 路径，再识别 `npz/<run>` 对应的 `raw/<run>`，最后兼容 metadata 中的原会话路径。不会因为解析了 episode 的软链接，就去 `npz/<run>/frames` 找图像。
- 相机 prim 仍在任务 YAML 的 `cameras[].prim` 配置。离线 `--frames-dir` 指的是已落盘的帧目录，不会修改场景中的相机 prim。

需要复核自定义模型、迁移后数据或非标准目录时，可显式覆盖：

```bash
./exts/fasim.replicator.sdg/scripts/sdg.sh diag "$EPISODE" \
  --urdf "$PLANNING_URDF" \
  --ee-frame left=left_tcp --ee-frame right=right_tcp \
  --frames-dir "$FRAME_DIR"
```

上述 frame 名只是示例，按机器人的 planning 模型填写。也可用 `--robot <配置key>` 切换当前机器人配置，或 `--session-dir <原始会话>` 指定会话来源。普通批次不需要这些参数。

统计现在分开显示双臂有效数、单侧有效数、双臂有效且时间戳相同的交集、参考年龄和 controller period 分布。单臂模式不再与耦合模式混为一项；旧数据原始状态保留，但报告会给出单侧覆盖率。15 ms 边界增加纳秒级浮点容差，旧文件不会被改写。移除了“最大关节差乘固定臂长”的末端误差推算，改为显示已有 FK 指令与实测末端的实际距离。运动幅度小、亮度变化小、物体名字包含 rack 等都不能直接证明数据坏了。

相机统计补上缺帧、损坏帧、相邻完全相同图像对数；深度无效比例按总像素数计算。某一检查没有完成时，不再输出“全部通过”。退出码：0 表示已执行的完整性检查通过，2 表示发现完整性问题，3 表示 FK 或相机检查未完成。退出码 0 不代表任务成功、参考适合训练或图像曝光与物理步严格同步。

### 时序结果：本步更新与 ROS 时间戳要分开

已核对进程 maps：Isaac 实际加载自带的 controller_manager **4.47.0**（不是系统安装的 4.48.1），Isaac `isaacsim.ros2.control` **0.1.6**，`use_sim_time=true`。官方该版本代码在时钟启动后，用 trigger clock 的差值计算 controller_actual_period，再用节点当前时间调用控制器。因此传给单个控制器的 period 不一定等于调用 controller_manager 时传入的物理步长。相关源码：[controller_manager 4.47.0](https://github.com/ros-controls/ros2_control/blob/4.47.0/controller_manager/src/controller_manager.cpp)。

本机 G1D 的两次静置观测（不发运动指令）：

| 观测 | 结果 |
|---|---|
| 第一轮，5 秒墙钟 | 707 次更新，物理步长约 5 ms；period 为 0/5/10 ms 的次数为 166/376/165 |
| 现有 legacy 回调与 post-step order=1000 | 707/707 次读到相同序号，延后回调没有消除时间差 |
| 第二轮，物理步前后对照 | 707/707 步在前后回调之间恰好产生一次新快照，无读错误 |
| 第二轮时间戳年龄 | 230 帧为 0 ms，477 帧为 5 ms |
| 第二轮 controller period | 0/5/10 ms 分别为 138/432/137 次 |
| 第二轮 Python 读取及校验耗时 | P95 约 131 μs；不是整个平台的性能或 RTF 对照 |

**已证明这次观测读到的是本物理步内刚发布的快照，时间戳落后不等于快照落后一个物理步。** 仍未消除控制器时钟的滞后和 period 波动；根因与 ROS `/clock` 异步更新机制一致。要从根本上保证控制计算的时钟与物理时间一致，应在 Isaac 内置控制器后端提供同步仿真时钟，并让 controller_manager 的 trigger clock、节点时钟与 read/update/write 使用一致时间，同时处理暂停、重置、降频。只把 SDG 的时间戳加 5 ms，或把 WBC 收到的 period=0 改成常数，不能解决这个问题。

当前安装包只提供该后端的二进制和 Python setup/teardown 接口，没有找到对应 C++ 实现源码或同步时钟设置接口。本轮没有修改系统 controller_manager、其他控制器时钟或二进制插件。不要把“物理步内更新观测通过”称为“控制时钟问题已修复”。

### 新采集记录与下一轮验收

启用 `controller_reference` 时，采集器使用 SimulationManager 的有序 pre/post-step 回调；没有启用的机器人维持原采集路径。可在机器人配置中调整观测顺序，默认值为：

```yaml
controller_reference:
  # 其余 controller/frame/TCP/max_age_sec 设置见上文
  pre_step_order: -1000
  post_step_order: 1000
```

pre-step 只非阻塞读取一次原生快照序号；post-step 保存数据时比较 epoch、物理步编号、序号差和丢写计数，不等待、不发送控制指令、不改控制器时间。新增字段：

- `cycle_observed`：本次前后观测之间物理步推进一次，且生产者恰好成功发布一次、无丢写；这证明更新落在该观测区间，不能证明异步控制器的计算起点或相机曝光时刻。
- `cycle_status` / `updates_in_cycle`：区分没有更新、多次更新、重启、快照读取失败等；控制器降频时“本步没有更新”可能是正常现象，不能伪装为同一步更新。
- `cycle_start_sim_time` / `cycle_start_physics_step`：保存前观测点，便于复核。
- 原 `control_time`、`period`、`age_sec`、`same_tick` 原样保留。`same_tick` 仅表示时间戳相等。`valid_arms` 单独标记单侧可用参考。

这次只验证了静置阶段的时序观测。**正式采集的新回调、模型快照与动作阶段仍需下一批验收**：重启 Isaac，恢复场景，按原菜单新建批次（例如 `ee_reference_cycle_test`），采两轮后执行当前批次 pack 和 diag。查看新报告的“物理步内恰好更新一次”及其中双臂有效数，再检查相机和 FK 项。HOME/HOLD 无笛卡尔参考仍属正常。当前不要求 same_tick 变成 100%，也不把新参考直接写入 ACT action。

`tools/sdg_timing_probe.py` 仅为可选排障工具，不是日常采集入口。需要时在 Script Editor 配置 `SDG_PROBE_ROBOT`（机器人配置 key，可省略以沿用上次 SDG 机器人）后运行，默认写 `/tmp/sdg_timing_probe_bracket.json`。一次仅观察 5 秒；运行期间不要同时开启数采、编排或推理。

## 动作阶段后续验收

`ee_reference_v2_test` 两轮已完成动作过程验收：保存帧 659/646，带笛卡尔参考的动作帧 424/420，全部通过物理步内更新观测；会话模型快照、FK 复算和相机完整性检查通过。时钟偏差及 period 波动仍存在，尚未验证所有机器人和严格性能对照。具体数据与公共控制器改动边界见 [v2 动作阶段与运控审查](validation-historical.md)。
