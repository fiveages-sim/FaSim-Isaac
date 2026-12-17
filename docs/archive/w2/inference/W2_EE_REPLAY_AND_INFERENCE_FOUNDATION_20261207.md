# W2：EE 回放执行链路与推理基础（2026-12-07）

状态：修正110轮数据的80k训练完成；SDG EE 回放能执行操作段，但原速动态跟踪尚不等同原编排；新推理基础已实现接口、离线测试和 ACT checkpoint smoke，**没有运行在线策略闭环**。handbook/skill 继续作为迭代中的交接材料。

## 先提交的采集/训练基线

- fa-project-usd：`83e954d`，项目四元数连续化配置与接入/训练状态。
- FaSim-Isaac：`a267bb4`，通用可选四元数连续化导出、历史 LeRobot 派生工具及测试、W2 配置、handbook/skill 与采集/训练报告、资产 gitlink。
- 仅本地提交，没有推送；原有 robots 修改保留。提交之后的新回放报告和 lerobot_ros2 推理基础属于下一阶段工作，不在上述 SHA 中。

80k：`~/act_runs/w2_parcel_relay_110ep_quatcontinuous_act_80k_20261207`，exit 0，最终 loss 0.029，8 个 checkpoint 完整，400 个日志窗口指标有限，数据 metadata 哈希未变。三个训练集锚点重载预测均有限，不能据此宣布泛化或在线任务成功。详见 [训练记录](../training/W2_ACT_110EP_80K_20261207.md)。

## 回放方法与边界

用户明确允许独立准备阶段设置 OCS2、锁底盘/腰及初始姿态；回放期间禁止 FSM/模式切换。

1. 由 newton-physx 启动，实际引擎先切为 PhysX，确认后加载项目 room.usda、Play。就绪证据 `physics-ready.json` 为 before=newton、after=physx。
2. 独立准备只执行已有安全初姿的三段关节定位：工作腰高、抬高双臂、左臂外侧待抓。它不执行 pick/place，不调用任务队列；之后 HOLD→OCS2，设置并读回 BASE_LOCK、BODY_LOCK、HOME_JOINT_OFF、双臂 enable、独立双臂、HEAD_GAZE。准备进程退出，销毁模式发布器。
3. **实际回放入口是 SDG `sdg.sh live --drive ee`**，不是重跑 motion-generation 编排。外部 ROS 节点只记录指令、反馈、时钟、关节及模式，在异常时可停止回放并暂停时间线，不发送 FSM。
4. 原成功回合 raw/NPZ 已按此前要求删除。使用保留的 `w2_parcel_relay_30ep_quatcontinuous_20261207` 中 episode 27（run_028），从 LeRobot 提取既有 EE action/observation 和夹爪标签，生成明确标注来源的 EE-only NPZ。仅重建两列已标定夹爪指令，不伪造完整 q_cmd；不能用于全身关节回放。
5. EE action 是 FK(q_cmd) 导出结果，不是原 planner 的上游目标消息。动作 xyzw 转为 SDG NPZ 所需 wxyz；已位于 controller world，因此临时 `replay.ee.target_frame=world`，不再次减机器人平移。现有 W2 默认回放配置为 base_link，本次没有悄悄修改其长期默认值。
6. 原记录有1054帧；只测帧340–917（end=918 排他）的 OCS2 操作段。原速分为340–399短段和400–917续段，中间有停顿；半速为340–917连续段。比较时另取共同的400–917窗口。完整 episode 的 MOVEJ 初始/回位不能据此认定可由统一 EE 控制等价复现。

诊断时临时覆盖如下字段，结束后已逐字恢复原 task YAML 和本机启动配置：

```yaml
replay:
  reset_objects: false
  homing_seconds: 3.0
  ee:
    target_frame: world
    fsm: null
    mode_commands: []
    mode_settle_sec: 0.0
```

回放前通过服务恢复记录中的方块位置（controller world→USD world 加0.05m X）。白色目标框没有恢复到随机布局，仍为默认位置，故本次**不评估可视白框对齐或 placement_sequence 成功标签**。最终落点仅和数据记录的目标中心比较。不能把物理方块转移成功写成整个随机布局回放验收通过。

## 实测结果

三次 SDG 返回 completed，分别60、518、578帧；监测的 `/fsm_command` 和 `/mode_command` 消息数均为 **0**，模式读回保持既定约束。双臂每个回放 EE 位置指令逐项与输入数据核对一致；homing 发布另行排除。控制器返回了目标反馈，但其 Pose 接口没有逐指令序号确认，因此不能说每帧都被独立完整求解。

以下均为**共同窗口400–917**，位置欧氏误差 P95：

| 指标 | 左手 | 右手 |
|---|---:|---:|
| 原记录：实际 EE 相对导出 action | 25.7 mm | 18.3 mm |
| 原速回放：实际 EE 相对 action | 53.3 mm | 36.2 mm |
| 半速回放：实际 EE 相对 action | 29.9 mm | 21.0 mm |
| 原速回放实际 EE 相对原记录实际 EE | 26.7 mm | 18.1 mm |
| 半速回放实际 EE 相对原记录实际 EE | 4.95 mm | 4.18 mm |

测量按每条发布指令的接收 wall time 对齐紧随其后的实际 EE 反馈，没有做最优时移拟合。反馈采样年龄最大约18ms；原记录来自USD动态刚体/TCP、回放反馈来自运控 current_pose，因此也含两种测量路径差异。

原速共同窗口最大跟踪位置误差左65.0mm、右52.6mm；主要出现在运动阶段，不能用中位数几毫米掩盖。半速测试不改控制器参数、不改动作、不放宽阈值，仅改变播放速率。此结果支持动态滞后是重要因素，但不是对唯一根因的证明：源目标语义（FK vs planner）、控制器插值、独立准备状态、分段停顿仍需控制变量复验。

- 原速实际发布间隔中位约0.05仿真秒，P95约0.065秒；半速中位约0.10秒，P95约0.115秒。不能以 wall sleep 代替仿真时间。现有 SDG 每 update 最多一帧，晚到后仍可能压缩后续间隔，尚无逐帧 dwell/ack 契约。
- 最终方块 USD XY：原速(0.658149,0.341335)，半速(0.661281,0.342182)；记录目标(0.663287,0.342287)，距离分别约5.23mm和2.01mm。3mm旧目标阈值未被放宽；没有中间阶段完整物体监测，不能给自动成功标签。
- HEAD_GAZE 保持启用。原速操作段头 yaw 相对原记录 P95约3.93°、最大4.63°；半速整个操作段 P95约2.16°。腰 yaw 差异很小。EE 轨迹相似不保证头部相机画面完全相同；这次没有 RGB 像素等价验收。

结论：固定控制模式下，只发 EE/夹爪可以完成这条记录的双臂物体转移，**无需在操作段逐技能切 FSM**；原速跟踪差异仍明显，不应直接把未来在线失败归咎于策略。

## lerobot_ros2 新基础

新增 `examples/IsaacSim/inference_runtime/`，原 `inference.py`、`online_infer/`、训练、编排、所有子模块均未修改。详见该目录 README。

- 显式观测/动作契约，state 名称严格对应，缺项不补零；相机时间、年龄与时差检查。
- 独立策略线程、单请求上限、预测超时/过期拒绝；chunk 长度和执行前缀分开。
- 仿真时间逐帧保持执行器，卡顿不突发补发、空队列不发零、时钟回拨/停滞终止；严格 step/ack 仅有接口和 mock，**真实 Isaac bridge 尚未实现**。
- ACT 与 Diffusion 分开适配；ACT 实际80k模型离线 smoke 已通过，Diffusion 只做 tensor/history 测试，无真实模型运行证据。RTC/流匹配未实现。
- 配置驱动的 EE/夹爪 ROS 发布器，不提供 FSM/mode 修改 API。两机型模板默认 online_ready=false，真实 guard 和观测适配未接通前不允许直接发布。

调度、线程、数据契约及模型历史共22项测试通过；另用真实W2 checkpoint与显式profile联合校验。测试过程中修正了metadata shape list/tuple兼容和策略类型注册顺序，未修改数据、训练或旧推理入口。

本次发现两项在线接入缺口：

1. W2训练输入是 head/body_upper/body_lower，已有通用 lerobot camera profile 写的是 head/left_hand/right_hand。必须按真实 capture prim 对齐图像来源，不可按名称/张量尺寸猜 alias。
2. 数据有32个 USD DOF，当前 ROS joint_states只有22个受控关节。需要明确其余观测来源或有证据的映射；原推理补零行为不能当成跨机型适配。

后续顺序：只读传感器/状态契约 → 单步仿真桥及反馈 → 同源 GT 回放与插值对照 → 在线 ACT → 不同前缀/模型。当前没有自动替换 G1D 路径，也没有在线 G1D 回归证据。

## 本机证据与复现限制

`log/w2_inference_foundation_20261207/`（运行证据，不随 git 分发）：

- `build_replay.py`、`run028_from_lerobot.npz`、`replay_source.json`：输入来源；实际测试窗口以各 summary 为准。
- `prepare.py`、`prepare.log`、`prepare-half.log`、`prepared.json`：独立准备，最后一个 JSON 为半速前读回。
- `observe_replay.py`、`{short,manipulation,half_speed}.jsonl`、同名 summary/CLI日志及 SDG `.replay_*.json`。
- `tracking_comparison.json`、`head_comparison.json`、`final_layout*.json`：误差与最终位置。
- `runtime-checkpoint-smoke.log`：新 ACT 适配器以第40000帧训练样本输出有限100×16；不算在线或泛化验收。

运行测试需要保留的本机数据/checkpoint及临时诊断覆盖；恢复默认配置后直接运行 live 可能发送配置中的 FSM/模式命令，不能照抄命令而省略隔离准备。新基础单元测试及离线命令在 lerobot_ros2 的 README，后续维护按实际测试结果更新，不把模板当完成的推理平台。
