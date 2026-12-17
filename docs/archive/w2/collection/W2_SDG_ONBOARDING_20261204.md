# W2 桌面接力接入检查（2026-12-04）

## 最新状态：随机化数采与两阶段成功判定通过

正式W2任务现已启用随机化及placement_sequence，完成两轮相邻布局的一键采集，第二轮没有重载场景；完整数据质量、误差、失败样本和限制见 [数采验收记录](W2_SDG_COLLECTION_20261204.md)。目标框随机范围现为XY各±20 mm。回放、训练、推理仍未验收。

以下保留当天早期的接入历史，配置与最新进度以上述验收记录及项目SDG_ONBOARDING为准。

## 早期阶段：SDG 注册，随机化悬置

新增 `exts/fasim.replicator.sdg/configs/fiveages_w2/robot.yaml` 和 `tasks/parcel_relay.yaml`，绑定项目 motion/W2；32 DOF 组合 USD 预期、双 RG75、动态末端/FK、三路相机、smoke/act_train 预设与回放配置已补齐。randomize/done_when 均为空，未自动采集或标注任务成功。配置、prim 映射、FK 和 motion --check 通过；具体入口见项目交接文件。

用户授权测试后，经 SDG run_motion 启动器执行项目 control_check：HOME 等待、HOLD、OCS2、BODY_FREE/BASE_LOCK/独立双臂确认均成功，退出码 0。修订后的 YAML 在进入 OCS2 后再次设置和确认模式；控制检查 8 块、完整 parcel_relay 14 块。当前回到 HOLD 并保持 BASE_LOCK；退出 OCS2 会恢复默认身体模式，尚未调参。完整抓放仍待用户下一步一键编排验证。

/get_prim_attribute 已可用，左右 task_grasp_tip 在线读取成功。采集预设为头部+上下躯干相机，10 fps 冒烟 / 20 fps 完整采集；未开始采集，画面、回放及训练推理仍待测。未修改 lerobot_ros2 子模块或平台源码。证据在 log/w2_onboarding_20261204/sdg-control-check-post-entry.log、ros-after-sdg-control-check.json、sdg-live-tip-check.json。以下章节保留前阶段历史状态，当前状态以本节及项目交接文件为准。


## 同日后续：精确目标框与在线状态

场景改为右侧 220 mm 取件框（方块中心 XY 各 ±85 mm），中央/左侧各 50 mm 目标框（框中心各 ±30 mm）；白线在净目标范围外侧。新增 parcel_relay 项目任务共 13 个技能块，复用 HOME/模式/pick/place/move_relative，运行期动态查询目标、全程 BASE_LOCK；未修改 lerobot_ros2 子模块或平台公共代码。

Zenoh 在线只读检查：WBC/双 gripper/joint_state_broadcaster 均 active、配置 200 Hz；22 个关节数据有效，约 5 秒窗口收到 986 个 joint_states，clock 推进 4.94 s。FSM=HOLD，当前底盘 UNLOCKED；执行任务时由 YAML 显式锁定。物体与无刚体目标框 GetEntityState 成功。未发送运动命令。

发现 live 缺少 get_prim_attribute：项目 env 层补 ROS2ServicePrim 节点，另增加几何估算的双侧 task_grasp_tip（RG75 局部 Z=0.215），robot.yaml 使用 ee_tip 转换。需 Stop、重载场景再 Play 验证新增服务与 tip，之后才执行单步；尚未完成 HOME/接触/完整抓放验收。新布局 100 轮离线 USD 通过，composer 的发现、合并、技能与 pick/place 参数检查通过。

记录位于 log/w2_onboarding_20261204/ros-live-{readonly,modes}.json，修订前备份 precision-relay-before.tar.gz。通用随机化方案见 [设计提案](../../design/SDG_RANDOMIZATION_DESIGN.md)，仅设计，未实现新 schema。以下章节为首次交付历史记录，其“未启动在线检查”等状态已由本节更新；具体当前任务状态以项目 SDG_ONBOARDING.md 为准。

## 首次交付记录


本次完成资产骨架、仓库更新、W2 运控依赖编译和静态验证。**未启动 Isaac Play、未执行 HOME/抓放、未采集或训练推理。** 项目当前只提供 `home_only` 冒烟任务，完整接力流程尚未编排，也尚未注册为 SDG 菜单任务。

项目入口：[env/W2/room.usda](../../../../environment/fa-project-usd/Fiveages/2026-11%20act%20test/env/W2/room.usda)。详细布局、任务约定与后续步骤在 [项目交接文件](../../../../environment/fa-project-usd/Fiveages/2026-11%20act%20test/SDG_ONBOARDING.md)。

## 配置接入能力

| 功能 | 当前判断 | 依据与边界 |
|---|---|---|
| 模块化资产、双 RG75/type1、内部运控 | 现有资产与配置能表达；运行待验 | ROS=fiveages，full_body/mobile_base_tcp，IsaacSimSystem；22 个控制关节均匹配 USD |
| 项目内任务包、禁用重复外部运控 | 配置支持；静态 loader 通过 | extends fiveages_w2，独立 env 链接及隐藏 .meta |
| 右侧方块、中央/左侧白框各自 XY 随机化 | 配置支持；100 轮离线 USD 通过 | 生产 randomize.py 原样执行 USD 回退，未运行物理 settle/ROS |
| 右手 pick/place，左手 pick/place | 现有注册技能可组合 | 需要先验证 type1 TCP、抓放姿态、双臂可达性与撤手，再写完整任务 |
| 白框随目标 frame 移动 | USD 支持；动态服务/编排在线待验 | 每个框带 placement_center；不能把随机目标写死为世界坐标 |
| 纯视觉标记位姿的采集、回放 | 不能宣称配置即可完成 | live_capture.py 对 tracked_prims 仅建 RigidPrim；Xform 标记需补非刚体记录/恢复能力或另行验证受支持的资产方案 |
| 接力全过程自动成功判断 | 现有配置不足 | completion.py 是单物体/架子插入几何判据，无法证明右手交接阶段、左手接取及释放；首轮需人工审核 |
| 三路头/腕相机采集 | 当前资产未具备 G1D 同款布局 | 此场景发现头部和两路躯干 Camera；RG75 当前无腕部 Camera。相机数量可配置，但不能复用不存在的 G1D prim |
| ACT 采训推全闭环 | 尚未验证 | 还需采样、回放、动作语义、数据集导出、训练和在线推理逐层验收 |

因此资产、启动和随机化不需要改公共源码；若要求**接力全自动成功筛选以及移动视觉标记的完整离线回放**，当前不能承诺只改 YAML。没有添加虚构 schema、复制插管判据或改动公共 Python/C++ 来掩盖缺口。

## 仓库与编译

对 ros2_ws 下 44 个已初始化仓库 fetch；保持原分支，能快进的当前分支执行 ff-only：

- ros2_ws main：9723c36 → 36db8ea。
- Galbot description main：5543883 → 1f26fb7。
- HighTorque description main：4f1c33c → f389cfa。
- W2 description e9f3819、W2 common 902a67a、WBC c91239e、arms_target_manager b57d167、OCS2 c6dd394 等当前分支已最新。
- detached HEAD 子模块仅 fetch，未切分支或强制跟随 gitlink；未初始化的模块未拉取；原有 ARX 等本地改动保留。

依赖闭包构建完成 **47 packages / 3min39s**。命令：

```bash
source /opt/ros/jazzy/setup.bash
source ~/FaSim-Isaac/isaac_jazzy_ws/install/setup.bash
cd ~/ros2_ws
CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build --symlink-install --executor sequential \
  --packages-up-to fiveages_w2_description jodell_description robot_common_launch \
  ocs2_arm_controller ocs2_wbc_controller adaptive_gripper_controller \
  basic_joint_controller arms_target_manager --cmake-args -DCMAKE_BUILD_TYPE=Release
```

只有 modbus_ros2_control 既有测试代码的编译 warning，构建成功。source 整个 ros2_ws/install 仍有既有 dexcap_ros2_control/local_setup.bash 缺失提示；W2 的 emit 和 composer 导入均成功，未扩大到修复无关包。

emit_control 生成的控制 URDF 使用 IsaacSimSystem，prim=/World/FiveAges_W2/base_link；激活列表包含 joint_state_broadcaster、ocs2_wbc_controller 和左右 adaptive gripper。RG75 使用通用夹爪模板，尚需在线验收开合方向/归一化语义。USD 与 URDF 的两个主夹爪行程上限一致（0.038372 m）；这不等于 type1 抓取 TCP 已标定。

为与 xacro 默认 chassis=linkhou_s2 一致，本项目显式选择 LinkhouS2_V1；未改机器人共享默认 V2。Pad=type1 只在项目 env 选择，description 的 RG75 默认 pad/TCP 尚需与其交叉标定。当前 info 使用 left_tcp/right_tcp，不能直接把默认 left_eef/right_eef 的 0.22 m 当抓取中心。

本机 lerobot `.fa-env.local.toml` 原指向旧 `~/fa_w2_ws`，已备份并改为 `~/ros2_ws`。FaSim 的 newton-physx 启动 profile 保留；项目不锁死 Physics variant，由 VariantSwitcher 选择。本次离线检查在 session layer 临时选 physx，不改变资产源文件。

## 验证证据与备份

本机 `log/w2_onboarding_20261204/`（gitignored）保存 build.log、emit.log、生成 URDF/YAML、仓库前后盘点、validate_scene.py 和随机化明细。离线结果：零 composition errors、一个 articulation、一个 PhysicsScene、双 RG75/type1、22 个控制关节覆盖、100 轮随机位置边界/目标 frame 跟随/恢复初态检查通过。Composer 项目发现、home_only 及三项对象元数据加载、四个动作技能注册通过。

当前选中变体的 38 个 asset 属性检查未发现缺失的非 MDL 文件；OmniPBR.mdl、gltf/pbr.mdl 依赖 Kit 的材质解析，仍须运行时检查。额外扫描全部未选中变体时，遇到既有 AcePro2/Action6 的 materials.usda 解析错误，因此不能把本次结果扩展为整个 robots 资产库通过；这些相机不在当前场景选中的组合中，本次未改动。

修改文档前备份：`log/w2_onboarding_20261204/handbook-skills-before.tar.gz`，SHA256 `763c663fcbd62239ed1882ab608060debf3690f0f08cd55b3a21d799d011caa3`。原本机配置保存在同目录 `lerobot-fa-env.local.toml.before`。

未提交、未推送；日志中的绝对路径属于本机证据，项目 USD/任务配置使用相对资产引用及共享 profile。


## 2026-12-04 桌面碰撞、HOME 路径和多目标放置修正

本次只做资产查询兼容与编排验证，随机化、数采、训练和推理继续暂停。改前备份：`log/w2_relay_debug_20261204/before.tar.gz`；env 原件另存 `room-before-query-schema.usda`。没有修改 lerobot_ros2 子模块或运控源码。

### 最终项目配置

- 不再调用控制器 HOME。现有 home_1 的抓取点约 z=0.819 m，夹爪包络可能进入方块区；home_2 更低（约 z=0.613 m）。StateHome 进入时总先选 home_1，运行时切换命令 101/102 对应 home_1/home_2，但当前 composer fsm skill 不接受这些选择码。不要把“FSM 确认 HOME”当实际归位完成。
- 用现有 `joint.movej_to_config` 分两段初始化：工作腰姿 `[-0.5, -1.4, -0.9, 0]`，然后双臂高位待机。保持上身竖直，较原 home_1 前移约 98 mm、升高约 82 mm；底盘没有导航或移动命令。双臂待机由 matching planning URDF 的 FK/IK 计算，TCP 标称 `(0.40, ±0.40, 1.08)`，任务抓取点约 z=1.075 m。实测收尾 TCP 约 z=1.079 m。离线夹爪包络抽样不是完整碰撞检测。
- 进入 OCS2 后确认 `ARMS_INDEPENDENT / BASE_LOCK / BODY_LOCK / HOME_JOINT_OFF / 双臂 ENABLE`。全程不切换停用手臂，右手释放后先上撤，再向右撤开。原 ARM_DISABLE 仅保持关节角，BODY_FREE 会带动闲置臂碰桌；再次 ENABLE 还受新策略连续性门控。
- 原 HOME 腰姿锁住后中央高接近点不可稳定到位（约 26 mm 误差），仅前移约 63 mm 仍约 17 mm；最终工作腰姿通过离线多个高度检查和在线全程验证。抓放接触点、0.215 m task_grasp_tip 与白框位置没有改。
- 位置到位容差 10 mm（原 3 mm），姿态容差仍为 0.05 **四元数距离**，约 36.4°，不是 rad。阶段超时上限保持 8 s，正常到位即推进；没有靠缩短超时强行继续。项目 RG75 `gripper_action_wait=0.6` s，覆盖共享 Wuji 配置的 2 s。
- 连续 `single_arm.place` 会保留前次解析出的 `object_prim_path`。左段只换 object_key 曾导致再次放回中央，虽然进程退出 0。现每个 place 块写 `object_prim_path: ""`、`place_position: null`，强制按本段 object_key 重新查询。最终日志分别命中 handover_zone 和 destination_zone。这是配置规避，公共实现未修改。
- `home_only`、`control_check`、`raised_standby_check` 均使用同一高位待机，不再通过原低位 HOME；主任务17块，结束后高位 HOLD、BASE_LOCK、HOME_JOINT_OFF。SDG replay 模式同步 BODY_LOCK/HOME_JOINT_OFF；**回放本身未测**，其初始工作腰姿仍需由场景/任务恢复。

### 真实运行证据

最终运行 `relay-final-target-fix.log`：全17块退出0，50.8 s，0次阶段到位超时；右手实际把物体移至中央，左手再抓起移至左侧。最终 GetEntityState：方块中心 `(0.679513, 0.349764, 0.760000)` m，目标 XY `(0.68, 0.35)`，中心偏差 **0.54 mm**，yaw约 **-1.02°**。50 mm 方块与50 mm净框同尺寸，中心误差小不等于旋转后整个投影严格包含；尚未设置通用自动成功标签。完整指标见 `verification-summary.json`，原始观测见同名 jsonl 和 `final-target-state.json`。只证明本轮固定布局，不证明随机化成功率。

OCS2期间腰偏航波动 0.000333 rad；双臂持续启用，没有重新启用超时。BASE_LOCK 约束规划输入，不是把物理底座焊死在世界；初始沉降/被动力应与主动底盘移动区分。收尾退出 OCS2 后 body_state 会恢复默认5，但回拉仍false、底盘0锁定、FSM2 HOLD。

### Isaac 查询故障与恢复

本次最早两轮测试受 tensor view invalidated 干扰：clock/FSM正常但所有实际关节不动，不能当 HOME 通过。Kit 日志在监测脚本首次 GetEntityState(base_link) 时记录 collision mesh resync；本机 Isaac6.2 的 experimental RigidPrim 会补写缺少的 PhysxRigidBodyAPI。监测已改为 joint/EE/odom 话题。env项目层提前给 base_link、两侧 RG75/gripper_base、parcel 写该 API，并在停止状态重载。其后 Stop→Play 恢复运动；完整任务无新增 tensor失效。完整任务后的单次底座查询也返回实际位置和速度，未新增失效日志，证据 `base-query-after-schema.json`。这只覆盖本项目用到的刚体，不宣称 SDK 查询行为已修复。

重跑前先恢复方块/底盘初态（Stop→Play；修改 env 后重新加载），再选 SDG `fiveages_w2 / parcel_relay` 的一键编排。初始路径只验过新场景与本项目高位待机；从碰撞后低位、持物或任意姿态不能直接把初始化当避障恢复。


## 2026-12-04 提交前收尾复核

用户发现双臂同时回待机时 type1 pad 互相穿过。回看实测轨迹，两侧 pad 轴线最小距离约36.6 mm；仅验TCP到位不足以排除工具相撞。主任务改为右臂先回高位待机、左臂保持，右臂到位后左臂再回位（共18块），没有改抓取/放置点。在线全流程53.6 s、无阶段超时；收尾轴线最小间距约281 mm，扣除两侧各60 mm保守包络半径后约161 mm。此为实测采样包络检查，不是加入pad碰撞体或通用避障。证据：log/w2_return_randomize_20261204/sequential-return.log 与 jsonl。
