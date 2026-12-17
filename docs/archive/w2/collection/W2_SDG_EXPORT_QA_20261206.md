# W2 LeRobot 抽样导出质检（2026-12-06）

**最终结果：夹爪和EE坐标问题已配置化修复；五轮重导出通过后追加30/30轮成功，全部50轮44,998帧已统一导出并通过全帧数值核验和官方export-check。** 最终数据集为批次 `lerobot/w2_parcel_relay_50ep_20261206`，详细记录见 [50轮验收](W2_SDG_BATCH30_EXPORT50_20261206.md)。下文保留首次失败诊断，旧QA错误集仍禁止训练。

## 首次抽检结论（修复前）

用户要求先随机抽查前20轮，使用SDG导出LeRobot并重点检查EE，数据通过后再采30轮，最后合并50轮。抽样导出已完成，但发现夹爪标签错误及部署坐标转换缺口，**未通过训练数据验收**。因此没有开始追加30轮，也没有生成50轮训练数据集；没有修改平台、编排、lerobot_ros2子模块或运控业务源码。前20轮原始数据和采集成功结果保留，无需因本次导出错误重采。

批次：`/home/fiveages/fasim_data/fiveages_w2/parcel_relay/w2_parcel_relay_001_20261205`。
抽样集：该批次 `lerobot/w2_parcel_relay_random5_qa_20261206`，仅用于诊断，不用于训练。
证据：父仓忽略目录 `log/w2_export_20261206/`，包含抽样清单、导出日志、官方export-check日志、逐帧parquet对照、全部20轮夹爪预检及坐标差证据。修改前handbook与skill参考已备份到backup/。

## 抽样与导出

使用Python Random(20261206)，从1–20均匀无放回抽5个完整episode：run003、009、011、012、020。保留回合内所有连续原始帧，未随机打散帧、未改采样频率。SDG正式export，action-space=ee_absolute_gripper、fps=20、robot-type=fiveages_w2、训练环境.venv-train，生成LeRobot v3数据、三路640×480视频、32维state、16维action、14维观测EE及物体/目标框字段，总计4336帧。

当前export读取原始frames，并不自动使用episode_trimmed.npz。此次抽样与用户要求的原始数据一致；后续如需去除初始化/回位段，须明确裁剪训练语义，不能因已有trimmed文件而误称导出已裁剪。

## EE和时间轴检查

5个episode的全部parquet行逐帧核对：

- action前14维精确匹配episode.npz中的FK指令末端，四元数正确由wxyz转换为xyzw；没有错误地拿实测EE代替指令EE。
- state与源joint_pos一致，observation.ee与源实测EE一致，所有检查的数值有限；导出action四元数最大模长误差约5.96e-8。
- episode/frame_index连续，时间戳为frame_index/20，没有跨episode错配。
- 指令末端位置最大单帧步长约17–19 mm（50 ms）；指令↔实测平均约5.1–5.7 mm，包含整段运动，不代表稳态精度或实际部署误差。
- observation.ee保留源wxyz，action为xyzw；不能将二者直接按同一顺序解释。observation.ee在当前feature中没有逐维names，应在后续通用导出元数据中明确frame和四元数语义。

这些检查证明数据转换一致，不证明在线ACT推理坐标已正确接通。

正式sdg.sh export-check使用LeRobotDataset与PyAV可正常加载4336帧，抽查的首/中/末帧可解码且无非有限数值；数值检查明确报两次GRIPPER_NEVER_CLOSED，最终退出码5，质检拒绝成功。该拒绝与全部parquet逐帧对照一致。

## 阻断一：夹爪全部被导成张开

原始joint_pos_cmd两路RG75均有0（闭合）和约0.038372 m（张开），物理任务也正常抓放。抽样4336帧中左爪619帧、右爪638帧处于闭合指令；导出action最后两维全部为1，闭合帧都为0。直接调用当前导出转换对全部20轮预检，同样没有任何闭合标签。

根因位于export_lerobot.py的_gripper_switch_series：它从轨迹极值和初始样本推断closed/open/idle，并将接近idle的值保持上一状态。W2的URDF初始值与闭合限位均为0；热启动回合首帧又可能是张开限位。该推断无法区分这些语义，最终两路全部保持/解释为张开。G1D上零位位于两端点之间的旧假设不能直接泛化到RG75。

建议后续修复读取显式机型配置，例如现有robot.yaml中replay.grippers的position_at_zero=0、position_at_one=0.038372，或同等的通用导出映射；不得根据首帧猜闭合端。需要保留G1/G1D兼容回归，并增加“初始值等于闭合限位、从张开状态开始、开合序列和抓取阶段一致”等测试。首次抽检仅记录方案；后续修复见下方记录。

## 阻断二：EE部署坐标约定未闭合

导出的位置忠实保留USD世界坐标。项目机器人前移50 mm后，运控world/odom与USD world有固定X原点差，编排依靠motion_world_origin进行转换。这层编排转换不会自动作用于LeRobot导出或策略输出。

将5轮最后录制的实测末端与随后稳定HOLD的ROS反馈比较，USD减ROS的X差约50.09–50.18 mm，Y/Z接近零。它们不是严格同步样本，微小残差不作为精确标定，但与既有50 mm原点桥证据一致。现有在线推理build_cmd_from_action_vec及robot.send_action将EE数值直接构成Pose发布，未发现应用本项目motion_world_origin的转换。直接使用该USD-world action下发会有坐标偏移风险；未在线驱动验证。

建议后续将导出/部署目标frame显式配置化，记录源frame、目标frame及变换来源，选择在导出或推理入口的一处完成转换并对称处理观测；禁止硬编码“W2减0.05”、忽略旋转，或两边重复转换。先验证固定轨迹回放/实际目标对齐，再判断ACT输入输出链路可用。保持不修改lerobot_ros2子模块的既有限制。

## 数据量建议

50个成功示范可以作为第一版ACT基线；原ACT项目也展示每任务50个示范的结果，见[作者项目页](https://tonyzhaozh.github.io/aloha/)。这不是本W2任务的数据量保证：本任务虽几何简单，但中央与最终要求3 mm对齐，随机化覆盖、视角和动作语义仍会决定效果。

修复并通过导出质检后可按原计划累计50轮，按完整episode划分训练/验证，不能按相邻帧随机拆分造成泄漏；再用独立随机种子的在线任务成功率决定是否增加数据。优先补齐失败布局，不只重复相同分布。当前未训练或分配固定训练/验证集。


## 配置化修复（同日后续）

按用户授权实现可选 `export.schema_version: 1`；方案与配置见 [导出契约](../../../sdg/SDG_EXPORT_CONTRACT.md)。核心无 W2 专用分支，G1/G1D 未配置时维持原转换路径，未改 lerobot_ros2。新增捕获快照、历史 `--export-config`、跨回合/覆盖冲突守门，以及归档逐值核验的契约支持。

备份：`log/w2_export_fix_20261206/backup`。127项SDG pytest、31项扩展unittest通过，skill quick_validate通过；USD离线读取 motion_world_origin 为 `[0.05, 0, 0]` /单位四元数。全部20轮18,046帧预检均恢复双爪开合。

使用同一抽样清单重新导出独立数据集 `lerobot/w2_parcel_relay_random5_fixed_20261206`，五轮4,336帧逐行独立核对通过：左619/右638闭合帧与原始指令完全一致；EE动作/观测/四个物体参考位姿统一转换，关节state不变，时间轴连续20fps，四元数顺序正确。旧错误集保留QA_REJECTED标记，不覆盖。正式 `export-check` 已通过：4,336帧可加载，首/中/末帧解码正常，前2,000帧动作健全性及双爪0/1通过。追加30/30轮已成功，新增26,952帧、错误0，累计50轮44,998帧；全部新增轮次离线成功判据复核和代表样本diag通过。最终导出与验收见 [50轮记录](W2_SDG_BATCH30_EXPORT50_20261206.md)。
