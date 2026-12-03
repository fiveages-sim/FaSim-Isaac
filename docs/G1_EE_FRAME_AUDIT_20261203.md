# G1 EE 与站立姿态实测（2026-12-03）

后续进展见 [TF 修复与分段插入验证](G1_TF_INSERT_VALIDATION_20261203.md)：本页保留早期诊断记录，其中“尚未修复”描述的是当时状态。

本轮仅诊断，没有改运控、任务或站立策略代码。最后主动退出站立 runner，Isaac 日志确认 `Session drive parameters restored; simulation remains paused`。编排动过物体，下一轮需恢复任务初态。

## 实测与限制

用户恢复场景后启动 Unitree policy runner。临时物理采样 `/tmp/g1-tilt-audit-restored` 共 828 帧，零采集错误，不含图像。编排日志 `/tmp/g1-tilt-motion-restored.log` 显示 9 个 block 完成，不代表插管成功。采样在编排结束前停止，不能作为完整任务训练集。

静止段使用帧 100–274；动作段从帧 275 起。双腕前向轴按 wrist/TCP 的 +X 定义。基座姿态是使用实际关节和动态末端物理位姿经 FK 逐帧反算的估计，不是独立的骨盆传感器真值。

| 指标 | 静止站立段 | 采到的动作段 |
|---|---:|---:|
| 基座平均俯仰 | −3.52° | −2.69° |
| 基座俯仰极差 | 0.016° | 2.31° |
| 基座 XYZ 位移极差 | 0.10 / 0.23 / 0.012 mm | 16.35 / 8.34 / 0.29 mm |
| 左/右腕前向轴相对世界水平倾角 | 3.33° / 3.31° | 含任务主动转腕，不作为纯晃动指标 |
| 左/右腕前向轴相对机体水平倾角 | −0.19° / −0.21° | 同上 |

因此初始倾斜主要来自站立姿态，而不是两只夹爪各自偏了数度。当前任务抓取本来就规划了下倾 30°，不能把动作过程中的全部倾角都归为误差。FK 指令与实测位置平均差左/右约 2.4/2.5 mm，仍不等于直接记录原始笛卡尔目标。

## 确认的独立时间轴问题

实际参数：arms_target_manager 的 marker_fixed_frame 和 control_base_frame 都为 base_link；robot_state_publisher use_sim_time=true。任务抓取、插入已使用 world，交接中的一些动作明确使用 base_link。

5 秒只读 TF 采样 `/tmp/g1-tf-stamps.json`：关节 TF 时间 61.85–64.925 s，world→base_link 时间 231.67–234.72 s，偏差约 169.8 s。G1 资产 `robots/humanoid/Unitree/G1/payloads/ROS/fiveages.usda` 的 ROS_Control/ReadSimTime resetOnStop=0，ROS_Clock/ReadSimTime resetOnStop=1。Stop/Play 后前者累计、后者归零。

接口对所有动态 TF 使用一个 newest_stamp 检测回退，因此持续触发 TF buffer 重建。应先统一时间源及 resetOnStop 语义，再测试世界系保持；不要只关掉警告。当前没有修改该资产。

## world 目标为何仍可能随身体移动

`PoseBasedReferenceManager.cpp::processPoseStamped` 收到目标时执行 world→base_frame 转换，并将无 header 的 Pose 交给后续处理；`parsePoseStampedToState` 也是这一模式。MoveL 的参考缓冲随后在控制坐标系构造轨迹。因此“消息标为 world”不自动等于“整个执行期间保持 world 锚定”。还需检查并实现每个控制周期的浮动基座补偿，而不是改一个 frame 字符串。近期可在参考管理器保留原始 world 目标与 frame 标签，每次根据同步的基座状态转换；先修时间轴，再做固定 world 目标站立扰动实验。

## 不走 ROS 话题采集 EE command 的具体位置

1. 运控公共库 `ocs2_controller_common/src/reference/PoseBasedReferenceManager.cpp`：目标回调保留原始目标/frame；`rebuildTargetTrajectoriesFromArmReferenceBuffers` 等路径保留实际参考轨迹。`publishCurrentTargets` 可帮助找到现有目标变量，但它主要发布目标缓存，不能直接当逐控制周期插值参考。
2. G1 `ocs2_arm_controller/src/control/CtrlComponent.cpp::evaluatePolicy` 及 G1D WBC 对应更新路径：按 observation 的仿真时间记录实际使用的参考样本、策略版本、关节命令、FSM。分清当前 reference 与 MPC 已采纳的 reference 版本，异步 MPC 不能只读“最新写入”就认为已执行。
3. 增加只读共享内存环形缓冲或自有 C++/Python 绑定。推荐自有共享缓冲，不必修改 NVIDIA 私有二进制接口。每个机器人/实例独立名称；非阻塞写入、序号一致性、明确 xyzw/wxyz、长度单位、时间域和丢帧计数。不能在实时更新回调中同步写 JSON 文件或等待 Python。
4. SDG `scripts/live_capture.py` 在同一采样点读取缓冲，与关节/刚体真值一起保存；pack/export 增加原目标、插值参考、frame/time/source 字段。FK 保留为回退，不悄悄覆盖原标签或更改已训练模型的 action 语义。

这些属于待实施方案：Isaac 的刚体对象本身不拥有 OCS2 的 EE 目标。现在能直接读到的是 joint position targets；要直接取 EE command，必须从产生/消费 EE reference 的运控层增加观测接口。

## 本轮遇到的其他异常

前一次站立会话在用户未操作时出现 `Failed to get root link transforms from backend`，驱动恢复不完整；随后属性服务超时与零帧采集不能归为姿态误差。根因未确认，不声称已修复。用户恢复场景后的本轮运行超过 6000 policy cycles 后主动正常结束，没有再次复现该失效。

任务仍报告 tube_bottom 抓取偏移近零，需检查该辅助 prim 的几何语义后再决定是否修改。另发现 CLI pack 的自动会话筛选排除了本次无相机诊断会话；诊断直接调用底层 pack_episode 成功。此问题与 EE 控制无关，留待单独修复，未改筛选规则。
