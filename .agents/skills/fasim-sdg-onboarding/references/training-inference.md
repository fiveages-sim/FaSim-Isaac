# 采训推：按实际产物验证

先确认开发者需要批量数据、训练还是闭环推理。完整命令见仓库 `docs/SDG_HANDBOOK.md` 第 9—12 节；下面用于选入口和交付快速验证命令。

## 环境和数据约定

- `.venv`：NumPy 1.x，motion-generation 和系统 cv_bridge。SDG live 采集在 Isaac 内运行，不依靠终端里的 cv_bridge。
- `.venv-train`：PyPI LeRobot 0.5.1；参考 NumPy 2.2.6、Torch 2.7.1+cu128。`setup-train-env` 准备训练／v3 导出，`setup-infer-env` 补本地接口和相机插件。已有可用环境不重装。
- composer 元数据仍限制 NumPy 1.x；推理复用配置读取模块时 `--no-deps` 安装是当前兼容措施，不等于整个编排栈通过 NumPy 2 验收。
- 训练、离线导出用 `env -u PYTHONPATH`。在线推理必须 source ROS 与运控 workspace，再激活 `.venv-train`；显式 `LEROBOT_ROS2_DISABLE_CV_BRIDGE=1` 并检查实际 import。
- 当前父仓没有 LeRobot gitlink。旧 editable 包元数据 0.3.4 与源码版本不一致，不能靠 `pip show` 一项复现。

## G1D 基准（用于对照，不用于覆盖新任务）

本机已归档到 `~/fasim_data/unitree_g1d/sinopec_test_tube/archive_g1d_tube_v2_80k/lerobot/g1d_tube_v2`，原 `~/lerobot_datasets/g1d_tube_v2` 为兼容链接。新机器须另行传输该数据集与 checkpoint；拉代码不会获得它们。基准：v3.0，131 episodes，83,420 帧，20 fps，32 维 state，16 维双臂 EE 绝对位姿＋夹爪 action，三相机 640×480。

`~/act_runs/g1d_tube_v2_80k/checkpoints/last` 指向 `080000`。训练配置 batch 8、workers 4、chunk 100、n_action_steps 1、seed 1000、PyAV；历史成功推理覆盖 n_action_steps 100、20 Hz、wall clock。100 步约 5 秒才更新一次策略观测，不得表述为每帧重新预测。

新数据保留新名字，不覆盖 v2／80k。`ee_absolute_gripper` 的夹爪是 0=闭合、1=张开；不能把关节角填在这两维。换机器人核对坐标系、四元数 xyzw、关节顺序、相机视角和动作 schema，不照搬 16／32 维。

新夹爪不能只检查action两维是0/1：逐回合对照实际抓取阶段和原始joint_pos_cmd，确认闭合/张开标签方向正确且都有出现。URDF初始位与闭合限位重合时，靠轨迹首帧/极值推断idle可能失效；W2 RG75在2026-12-06抽检发现现有导出将全部夹爪动作写为张开，详见仓库docs/archive/w2/collection/W2_SDG_EXPORT_QA_20261206.md，原错误导出集不可用于抓取训练。现在通过可选任务 `export` 配置夹爪端点和运控静态参考系，采集冻结到session，历史数据用 `--export-config` 补充；schema及验收见仓库docs/sdg/SDG_EXPORT_CONTRACT.md。EE数值和四元数正确也不证明部署frame一致；录制USD world与控制器world/odom有偏移时，必须显式定义并验证转换，不能直接发布未转换的action。

更换运控或启动版本后先检查夹爪是否启用了接触限力。二值夹爪若只在全开时才应标 1，可按[导出配置](../../../../docs/sdg/SDG_EXPORT_CONTRACT.md)校准 `open_tolerance`。用新批次核对抓起、搬运、释放帧的逐侧标签。W2 在限力时的保持目标会跨过行程中点，即使两列都有 0 和 1，也可能把搬运标成张开。保留力反馈与原始快照，在导出层校准。

## 可给用户的快速命令

以下命令在对应现有路径上可运行；先替换当前机器目录。离线校验不会驱动机器人：

```bash
cd ~/FaSim-Isaac
env -u PYTHONPATH ./exts/fasim.replicator.sdg/scripts/sdg.sh export-check \
  "$HOME/lerobot_datasets/g1d_tube_v2" --repo-id g1d_tube_v2 \
  --video-backend pyav --lerobot-python "$HOME/lerobot_ros2/.venv-train/bin/python"
readlink -f ~/act_runs/g1d_tube_v2_80k/checkpoints/last
```

PyAV 与参考训练相同。不要因 TorchCodec 动态库不兼容就重采数据；先检查解码后端。

验收 A—C 通过且用户要求批量采集，才执行：

```bash
cd ~/FaSim-Isaac/exts/fasim.replicator.sdg
./scripts/sdg.sh auto --robot unitree_g1d --task sinopec_test_tube \
  --rounds 2 --every 10 --camera all --no-export
```

上面保留无批次 CLI 例子；要写当前菜单批次，先显式设置 FASIM_SDG_BATCH（见 handbook），或直接使用菜单一键数采。菜单选择不会传播到另一个 shell。

auto 的成功以 SDG `stop_reason=task_completed` 为准，显式失败不会导出；历史手工数据还需人工筛。导出任务根会包含多个批次；新流程只选当前批次 raw 或经筛选的会话。`--no-export` 保留原始帧；不要让自动导出清理帧后才补做质检。

归档删除用正式`raw-clean`完成来源哈希、逐值和全量视频核对后再执行。若Isaac退出后因“状态不明”拒绝清理，先核实进程、session状态和真实socket连接；只有确认无服务且连接返回ECONNREFUSED的失效socket才可清理，然后重新运行正式校验。不要修改空闲判定或绕过来源校验；本机证据见仓库`docs/archive/w2/collection/W2_ISAAC_STARTUP_RECOVERY_20261207.md`。

用户要求仿真推理且当前 scene／ROS 相机／控制器已验收，输出下面命令。它会实际驱动仿真，不作为环境问诊自动执行：

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/lerobot_ros2/.venv-train/bin/activate
export LEROBOT_ROS2_DISABLE_CV_BRIDGE=1
cd ~/lerobot_ros2/examples/IsaacSim
python inference.py --workspace "$HOME/FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/motion/G1D" \
  --robot unitree_g1d --task pick_tube_full \
  --dataset "$HOME/lerobot_datasets/g1d_tube_v2" \
  --train-config "$HOME/act_runs/g1d_tube_v2_80k/checkpoints/last/pretrained_model" \
  --n-action-steps 100 --hz 20 --clock wall
```

入口不复位场景，默认锁底盘；停止编排／回放后再运行。训练命令从 handbook 获取并用当前 LeRobot parser 校验，不能用旧 `--policy-path` 代替当前 `--train-config`。不要为文档验证擅自训练 80k。

### 移动相机与控制模式对齐

EE action不包含头/腰目标时，检查采集与推理是否使用相同的头部注视控制、腰/底盘约束、初始姿态及控制阶段。W2当前采集使用HEAD_GAZE和BODY_LOCK；本机推理core启动只显式设置BASE_LOCK等，不能假设会执行项目task_queue或继承BODY_LOCK。HEAD_GAZE在OCS2内根据双手中点和相机FK求解，有死区，不能保证相同EE目标唯一对应相同头姿。state含头关节只能提供条件信息，不能自动消除视角分布偏移。先核对模式读回，并在授权后用正确EE轨迹回放量化头姿/相机与末端差异，再区分控制问题和策略误差；不要只在推理端关闭GAZE、默默改训练集，或把全程MOVEJ+OCS2数据视为已经验证过的单一OCS2执行轨迹。具体证据和建议见仓库`docs/archive/w2/training/W2_HEAD_CAMERA_EE_AUDIT_20261207.md`。

### 固定模式执行链路验收（W2新证据）

用户要求回放期间只发EE/夹爪时，将独立准备与回放分开；本次用户已明确允许准备阶段进入OCS2并锁底盘/腰。SDG现有回放profile可能自动发FSM/mode，测试前明确关闭相应字段并读回模式，运行期间监测命令话题，结束恢复临时覆盖。不能以重跑编排代替SDG回放。

原始NPZ已清理时，可以从保留LeRobot提取既有EE/夹爪动作构造标注来源的EE-only回放输入，但不得伪造全身joint_pos_cmd、重复坐标变换或声称恢复了原planner消息。把MOVEJ准备/回位与OCS2操作段分开验收；静态随机目标框未恢复时不能宣布整个布局/成功判据回放通过。

回放completed、目标反馈存在、逐帧指令相符和实际跟踪误差是不同证据。W2原速回放动态误差高于原编排，半速明显改善；具体数据与边界见仓库`docs/archive/w2/inference/W2_EE_REPLAY_AND_INFERENCE_FOUNDATION_20261207.md`。现有Pose没有逐命令ID确认，不能把/clock推进冒充每帧被控制器完整执行。新的lerobot_ros2 inference_runtime仅为实验基础，严格step/ack桥尚未实现，不能替换已跑通G1D入口后直接称回归通过。

新机型部署先按真实capture prim核对相机；W2本任务训练使用head/body_upper/body_lower，不能映射成通用profile的头部/腕部视角。逐名核对USD state与ROS关节观测，缺少的被动/底盘状态不默认补零。

### W2在线短链路与策略起点

W2已有真实在线短测试：项目`Fiveages/2026-11 act test/inference/`提供配置与命令；证据见仓库`docs/archive/w2/inference/W2_ONLINE_POLICY_SMOKE_20261207.md`。顺序是独立关节/FSM准备进程退出，再开启SDG `observe-start`与`inference_runtime.online`；运行只发EE/夹爪并监测模式，结束暂停仿真并`observe-stop`。该观测桥按SDG task真实camera prim/分辨率发布RGB和PhysX完整DOF，不替换旧22关节话题；只在主动启用时生效。初版图像header时间戳是Kit缓存采样时刻；新桥另发render-product时间元数据，见下述观测交接章节。header仍不代表曝光或逐指令ack。

固定OCS2＋EE任务的策略起点应在准备完成、工作初姿到达、模式读回正确、观测有效之后。训练通常应对应这个任务段，关节回home不自动当作可复现的EE监督。当前W2 110轮仍含准备/回位：后续按每回合阶段/FSM记录另建派生版本，不按统一帧号裁所有回合，不因用户讨论该问题就擅自裁剪或重训。中途切模式需要显式阶段/动作契约，一次开头初始化不能替代。

启动ROS模块保留source后的PYTHONPATH，并用`python -m inference_runtime...`；覆盖PYTHONPATH会丢rclpy。二值夹爪回归输出可能略超[0,1]，须通过项目显式阈值映射，保留raw/applied日志；不悄悄改变其他机器人的连续夹爪语义。24项基础/模型契约测试和W2短链路通过，不代表G1D在线回归或完整任务成功。

## 短训练的离线验收

先用 handbook 第 11 节的 20 步配置验证加载、反向传播、保存及重载；用户要求检查收敛迹象时，再做有界短训练和固定样本比较，不自动扩到 80k。W2 的 20／500 步证据见仓库 `docs/archive/w2/training/W2_ACT_SMOKE_20261206.md`。

- ACT 总 loss 含 KL，不能独自证明动作学会。用 `eval()` 的零隐变量推理、checkpoint 自带预处理和反归一化，仅输入部署可得观测；排除未来 action，遮掉 action padding，分别比较首动作和 chunk 的 EE／夹爪误差，并保留未训练及常量均值基线。
- 离线留出按完整 episode 划分。LeRobot 0.5.1 的 `dataset.episodes` 过滤不重算元数据统计；完整集统计包含留出回合时，明确只是诊断划分，不能宣称严格独立验证。严格验证需训练回合独立统计。
- 本机 ACT 的自动配置可列出 `observation.ee` 和物体字段，实际机器人状态输入仍是 `observation.state`；通过只供 state＋图像的 checkpoint 预测确认，不按配置字段列表推断模型消费了所有真值。
- 清理 `PYTHONPATH` 后，已安装 ROS 插件可能在自动发现阶段报缺少 `rclpy`；本机 0.5.1 捕获后仍可离线训练。结合退出码、实际训练日志和 checkpoint 判断，不为消除这项日志混用编排／ROS 环境，也不忽略新的异常。

## 授权后的正式长训练

用户明确要求正式训练后，冻结数据版本和 episode 范围、初始化／续训方式、参数及独立输出目录。短训练使用留出划分不代表正式全量训练也有留出集；全量训练后的离线误差只能称拟合诊断。W2 全 80 回合的 80k 启动与验收记录见仓库 `docs/archive/w2/training/W2_ACT_80K_20261206.md`，以报告实际状态为准，不把启动记录当完成记录。

用户要求“启动后不用持续盯跑”时，使用与会话解耦的后台进程，保存实际命令、数据版本、日志、PID和退出码；确认初始训练步数推进且指标有限后交还对话，按用户提醒查询，不自行创建周期任务。启动通过与80k完成分别记录，不能预写完成。W2修正110轮的本机记录见仓库`docs/archive/w2/training/W2_ACT_110EP_80K_20261207.md`。

持续监测或后续查询时，检查日志步数推进、有限 loss／梯度、进程退出和 checkpoint 保存；异常停止后报告，不默认改代码重启。完成必须核对实际最终 step、退出码、last 指向、训练状态和完整预／后处理产物，再离线重载检查。只授权训练时，不顺带启动 Isaac 或在线策略。用户明确要求续训时使用官方 resume，不能靠复用已有输出路径模拟续训。

本机 W2 80k 于 2026-12-07 训练及离线重载通过，尚未在线闭环。检查原始预测四元数范数和 episode 内目标符号连续性：q／-q 等价不代表适合直接做分量回归；不能用归一化角误差掩盖完整 chunk 的低范数输出。W2 发现少量左手未来动作低范数与目标符号跳变邻近，修正方案须另建数据版本并验证，不原地改已训练数据、不自动重训。具体证据及待办见上述 80k 报告。

## 输出隔离与附加排障

通用四元数修复已提供 opt-in `export.quaternions: {mode: continuous, initial: largest_component_positive}`，仅用于绝对 EE action；省略保持旧行为。历史快照仍不允许冲突覆盖；原始帧已清理时，用正式 `sdg.sh derive-lerobot` 派生新 v3.0 版本，配置只含 schema_version/quaternions，禁止重复应用坐标变换或夹爪标注。该工具保留视频和时间轴，并以 float64 重算全局／逐回合动作统计，不继承旧 QA 标记。具体命令和限制见 `docs/sdg/SDG_EXPORT_CONTRACT.md`；W2 部分回合短训练结果见 `docs/archive/w2/training/W2_QUATERNION_FIX_TEST_20261207.md`。不改 G1/G1D 任务默认配置。

W2 四元数后续诊断见仓库 `docs/archive/w2/training/W2_QUATERNION_AUDIT_20261207.md`：当前 wxyz→xyzw 顺序正确，FK 矩阵转四元数逐帧分支切换产生 21 处左手翻号，G1D 基准未触发。低范数预测即使归一化仍可能方向错误；不能用部署归一化替代标签连续化与重训验证。修正时另建数据版本并重算统计，保留旧模型和契约；不要逐帧强制 w≥0，需按回合做时序符号连续化并核对跨回合起始符号。

正式入口始终是扩展的 `scripts/sdg.sh`。auto 用运行时批次／run 分配规则决定会话输出；任务 output.dir 不是 live 全局覆盖。先选批次并 dry-run 核对实际路径，不通过改 task_key 隔离数据。首轮保留原始帧（--no-export）。

历史误判、工具检查、本机包装脚本说明按需读 [调试补充](troubleshooting.md)，不将其中路径和实验命令放进主线步骤。

### 策略执行时反复伸出/回拉

先保留逐段完整模型输出、实际执行前缀、ROS目标/控制器回显/实测末端、模式与物理基座轨迹；比较段内步长和换段位置/姿态跳变，姿态用消除q/-q等价性的旋转角。收到目标不等于到位，统一仿真时基/最短驻留不等于可确认的物理锁步。若旧目标已到达而新预测仍大幅反向，不能用逐点等待或增大n_action_steps宣称修复。

按授权在独立准备后做固定目标、小幅平滑轨迹与人工段间停顿对照，运行期不切FSM；同时监听其他目标入口，区分注册发布者与实际插入指令。耗时需包含预/后处理和日志存档，不能只报GPU前向。发现候选轨迹异常时暂停留证，先设计接缝和时序验收，再决定模型/数据调整；不要默认改运控或重训。W2已验证的量化证据、对照范围和待开发能力见仓库`docs/archive/w2/inference/W2_POLICY_PULSE_DIAGNOSIS_20261207.md`，不得外推为G1D的已确认根因。

后续实验入口已加入有界异步存档：`diagnostic_archive.queue_capacity`/`drain_timeout_sec`，队满或存档失败停止，不静默丢记录；暂停后限时排空并检查结果。`continuity`可选配置位置/旋转步长、名义线/角速度上限及重叠诊断样本数；整段前缀发送前检查，q/-q等价不误报，夹爪不平均，拒绝段仍保存完整候选。W2已启用；不要把它的3cm/12°阈值当作其他机型默认值。重叠旧预测仅诊断，不是自动轨迹拼接，也未实现严格step/ACK。

先用相同入口的`--reference-actions`替代`--checkpoint`验证平滑/录制固定模式轨迹，NPZ须显式给出actions/action_names/period/source，chunks等于ceil(N/execute_steps)，末段保持数量单独记录。该模式标记execution_source=reference，不是策略，也不是SDG回放。通过后保持原模型和执行前缀做策略测试；若被continuity拒绝，不为继续跑而放宽阈值，应核对异常段零发送、NPZ完整、暂停成功，再报告。W2共900步参考验收及策略第二段拦截、37项离线测试见仓库`docs/archive/w2/inference/W2_EXECUTION_FOUNDATION_FIX_20261207.md`；仍有原速动态跟踪滞后，旧G1/G1D入口未改且未重新在线验收。

定位被拒段时先离线逐元素复现同一观测的预测，再用实际训练loader核对当前/未来action索引；交换图像/state只作离线局部敏感性诊断，不把不一致组合发给机器人。分别比较旧末目标、观测时实测、新首目标，以及观测/提交/交付/末指令时间；模型首动作跟随滞后实测回退，与旧目标已到位仍回跳是不同机制。相同stamp不证明真实渲染同步；完整前缀Dwell也不等于延迟补偿，不能悄悄固定跳过若干action。另检查训练action来自drive目标FK还是上游控制参考；坐标/数值正确不等于控制层级等价。W2离线49样本/39边界与第二段证据见仓库`docs/archive/w2/inference/W2_CHUNK1_DIAGNOSIS_20261207.md`；训练集抽查不作泛化指标，历史内部参考采集补丁仍未恢复，不将其当现有功能。


### 段间观测时间与预热

继续使用项目profile选择能力，勿按机型硬编码。实验入口可配置`observation_handoff: {timing_topic: /sdg/inference/timing, fresh_after_dwell: true, wait_timeout_sec: 2.0, warmup: true}`；W2本项目已启用。新桥的RGB/JointState header是包关联键，真实来源时间在timing元数据：图像用各render product的IsaacReadSimulationTime，状态用PhysX读取时刻。缺元数据不补当前时间；先核对桥代码版本和实际时间来源，重开USD不会自动加载修改后的Python模块。

预热须在正式policy线程、发动作前完成并丢弃预测，再取预热后新观测。每段末帧驻留完成后，所有必需传感器源时间均达到该门槛才请求新预测，等待有期限；相同header和新state不能证明相机新鲜。保留源/接收/选择/提交/交付/发送时间，渲染与关节时差和最老输入年龄分别统计；不能只报bundle年龄或GPU时间。当前完整前缀从action[0]执行，保持末目标等待，尚无自动延迟补偿/严格step-ACK；也不要用固定跳帧或逐点到位冒充修复。

W2本轮渲染差23–25ms，参考900步通过，策略重复两次均在第三段34.5–34.9mm处被原阈值拦截，见仓库`docs/archive/w2/inference/W2_OBSERVATION_HANDOFF_FIX_20261208.md`。40步送达不代表任务成功，30mm以下反向接缝也不代表无脉冲。已测边界新鲜仍回退时，应继续检查旧末目标/实测/新首目标与训练动作控制层级，不能再一概归因于旧观测。旧G1/G1D部署入口保持不变；本轮未在线回归其他机型，未重训。


### 区分控制层级再定位滞后

用同一录制轨迹，在原控制参数/阈值下对齐发送EE、缓存回显、FK(drive q_cmd)、FK(q_actual)和刚体TCP。drive目标必须从真实输出读取；`current_target_joint`可能只服务HOME/MOVEJ，不是OCS2持续输出；`current_target`可能只是缓存终点，不是MRT当前policy参考。用实际加载的planning URDF快照和独立基座位姿验几何，再做时间比较。记录physics时间和ROS stamp，别混用Kit timeline；拟合时间偏移不是常数延迟，P95不可相加。

同步读到q_cmd和q不代表动态lag=0；FK标签放到上游EE入口会再次经过控制器。W2已测上游→drive约90–125ms、drive→实测约100ms，静态USD D/K=0.1s与逐关节动态拟合吻合；见仓库`docs/archive/w2/inference/W2_CONTROL_LAYER_AUDIT_20261209.md`。不能外推为G1/G1D根因、盲关cached_ob_state、按参数名猜future_time_offset单位，或把hardware_latency数值直接当实际延迟。连续参考入口、下游动作适配器和上游参考采集属于不同开发项；明确用户范围后实施，不因诊断就自动调增益、改导出标签或重训。旧数据不能反推未录的完整上游参考。

### 时标 EE 历史实验与参考采集边界

标准 W2 部署使用 `w2_parcel_relay.json` 的 Pose 入口。时标控制器补丁、发送器和实验配置只在原实验机保留，不作为新任务的接入步骤。历史证据见 `docs/archive/w2/inference/W2_TIMED_EE_REFERENCE_20261209.md`。复核数据时应区分参考接收回执、MRT 实际采纳和物理到位，不能据此认定 G1/G1D 已回归或策略任务成功。

“controller EE reference”指控制器实际采用的上游轨迹，不是Isaac刚体真值；原始MoveL终点也不等于整条参考。现有动作是FK(drive q_cmd)，两者不能因同为xyz/quat就互换。SDG可通过可选、版本化的非ROS reference provider读控制器适配器，但纯物理状态不能恢复控制意图；旧内部捕获补丁仍是撤回归档。新增参考应独立保存时间、frame/TCP、phase/有效性/代际，保留FK与实测，无参考阶段不能填最后值混训。
