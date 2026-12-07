# W2 头部相机与 EE 策略的控制一致性检查

## 结论与验收边界

用户担心的视角分布变化确实可能发生，但不是“输出EE就一定丢失头部跟随，输出关节就一定没有问题”。关键是采集与部署的头部控制律、腰/底盘约束、起始姿态和时序是否一致。

本次只读取控制器/推理源码并分析真实采集记录，未运行学习策略或EE轨迹回放。不能把以下静态检查写成在线推理通过。30轮采集保持原有模式，没有为了消除疑虑中途锁头、改变任务或混入另一种相机运动方式。

## 实际采集行为

- W2实际加载`fiveages_w2_description/config/ocs2/mobile_base_tcp.info`；install文件是指向源码的链接。
- 初始模式为`HM_DUAL_CUSTOM_LOCK + HEAD_GAZE`。项目编排在OCS2操作阶段明确发送`BODY_LOCK`、`BASE_LOCK`、`HOME_JOINT_OFF`和双臂使能，头部继续GAZE。
- 本次30轮监测中，48,180条带头部状态的记录全部为`head_state=2`（GAZE）。OCS2操作阶段主体为`body_state=3`（LOCKED）。HOLD/MOVEJ时状态消息仍可显示GAZE配置，这不代表这些FSM状态正在运行OCS2注视求解。
- 头部确实运动：逐回合yaw跨度约11.15–15.92度，pitch跨度约0.55–14.94度。证据：`log/w2_resume3_to110_20261207/head-audit.json`。
- 清理RAW前另保存约4.1 MiB的诊断参考：`log/w2_resume3_to110_20261207/camera_reference/`，含30轮相机外参、头关节实测/指令与帧号时间轴，不含原始图像或深度。相机位姿保留SDG原始USD world/wxyz约定；不能未经转换当作ROS optical frame。后续可与LeRobot视频及EE标签联合核对视角。
- 当前数据`observation.state`有32维，包含`head_joint1`、`head_joint2`（第14、17零基列）；16维action只有双臂EE和两夹爪，没有头或腰的独立目标。ACT能观测头部关节状态，但不能直接下达头部目标，也不能因此保证泛化到任意视角。

## HEAD_GAZE到底跟随什么

本机控制器实现位于：

`/home/fiveages/ros2_ws/src/arms_ros2_control/libraries/ocs2_humanoid/ocs2_wheel_humanoid/include/ocs2_wheel_humanoid/constraint/HeadMidpointGazeConstraint.h`

及同包`src/constraint/HeadMidpointGazeConstraint.cpp`。

约束通过状态FK计算左右末端位置和相机位姿，将双手中点投影到头部相机图像中心附近。雅可比只保留头部关节列；该注视约束不会主动用腰或手臂去完成转头。它既不识别方块颜色，也不自动知道“现在只看左手/右手”。W2当前水平和垂直角度死区各10度。

因此，同一控制器和HEAD_GAZE模式下，EE推理仍能触发头部跟随；头部并不是必须由ACT输出才能运动。但这是带死区的软约束，不是EE到头部关节的唯一映射。起始头姿、求解状态、速度、时延和手臂实际轨迹不同，会得到不同的视角；手臂冗余解还可能改变遮挡。更换为关节action，只有连头/腰也纳入目标且执行语义一致时，才会更直接约束这些自由度；仍不能承诺图像逐像素相同。

## 当前推理入口存在的具体不一致

`/home/fiveages/lerobot_ros2/examples/IsaacSim/online_infer/core.py:1056`附近的启动模式只发送`ARMS_INDEPENDENT`、`HOME_JOINT_OFF`和可选`BASE_LOCK`，随后使能双臂。它没有显式要求或验收W2的`BODY_LOCK`和`HEAD_GAZE`。其“编排也不发body模式、默认BODY_VERTICAL”的注释不适用于当前W2项目。

W2默认`CUSTOM_LOCKED`仅锁`body_joint1/2`，`body_joint3/4`未列入自定义锁；采集操作阶段的`BODY_LOCK`则是另一种约束。若直接使用该推理入口，不能依靠当前编排YAML自动继承锁腰效果：推理不执行task_queue，切HOLD/OCS2还会重置模式。腰运动将同时影响头部与躯干相机，这是比“EE是否能控制头”更明确的部署配置缺口。

此外，采集包含MOVEJ准备/归位和OCS2操作两个阶段，推理主循环保持OCS2。全程EE标签不能表达这些FSM切换；开头腰高调整、末尾回位、头部保持/注视的阶段差异需要单独处理。只修四元数不会解决控制阶段差异。

## 建议的下一步

优先保留现有数据与HEAD_GAZE，部署前统一如下条件：

1. 使用同一W2模型、TCP、参考系和控制参数，恢复相同的腰高、待机及初始头姿。
2. 在推理初始化的HOLD/OCS2切换前后明确设置并读回`ARMS_INDEPENDENT / BASE_LOCK / BODY_LOCK / HOME_JOINT_OFF / LEFT_ARM_ENABLE / RIGHT_ARM_ENABLE / HEAD_GAZE`，运行中检查这些约束。它们是现有运控命令；当前推理入口尚没有等价的通用启动模式列表配置，不能虚构一个YAML字段就声称接入完成。未来可在推理父仓加配置入口，不必修改`lerobot_ros2`子模块。
3. 在训练前或正式策略部署前，先用一条已录制的正确EE目标做有界回放，保持同样初始条件，比较头关节轨迹、相机外参、双手投影和末端误差。这能区分控制执行差异与学习误差；本次未执行。
4. 明确策略负责的片段。可将准备/归位作为固定控制流程，只用OCS2操作段另建训练数据版本；不要默默裁改已经验收的110轮全流程归档。

若希望固定头部，应让采集与推理都从相同`head_positions`开始并保持相同锁头模式，另建数据版本重新验证。只在推理中关闭GAZE，会主动制造与当前训练图像的不一致。现有110轮无需仅因头部运动就判废，但“数据已通过导出验收”和“EE闭环执行/视角已对齐”是两个不同结论。

本次未修改控制模式、推理源码、控制器或`lerobot_ros2`子模块，未训练、未进行学习策略在线推理。
