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

新夹爪不能只检查action两维是0/1：逐回合对照实际抓取阶段和原始joint_pos_cmd，确认闭合/张开标签方向正确且都有出现。URDF初始位与闭合限位重合时，靠轨迹首帧/极值推断idle可能失效；W2 RG75在2026-12-06抽检发现现有导出将全部夹爪动作写为张开，详见仓库docs/W2_SDG_EXPORT_QA_20261206.md，原错误导出集不可用于抓取训练。现在通过可选任务 `export` 配置夹爪端点和运控静态参考系，采集冻结到session，历史数据用 `--export-config` 补充；schema及验收见仓库docs/SDG_EXPORT_CONTRACT.md。EE数值和四元数正确也不证明部署frame一致；录制USD world与控制器world/odom有偏移时，必须显式定义并验证转换，不能直接发布未转换的action。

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

归档删除用正式`raw-clean`完成来源哈希、逐值和全量视频核对后再执行。若Isaac退出后因“状态不明”拒绝清理，先核实进程、session状态和真实socket连接；只有确认无服务且连接返回ECONNREFUSED的失效socket才可清理，然后重新运行正式校验。不要修改空闲判定或绕过来源校验；本机证据见仓库`docs/W2_ISAAC_STARTUP_RECOVERY_20261207.md`。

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

EE action不包含头/腰目标时，检查采集与推理是否使用相同的头部注视控制、腰/底盘约束、初始姿态及控制阶段。W2当前采集使用HEAD_GAZE和BODY_LOCK；本机推理core启动只显式设置BASE_LOCK等，不能假设会执行项目task_queue或继承BODY_LOCK。HEAD_GAZE在OCS2内根据双手中点和相机FK求解，有死区，不能保证相同EE目标唯一对应相同头姿。state含头关节只能提供条件信息，不能自动消除视角分布偏移。先核对模式读回，并在授权后用正确EE轨迹回放量化头姿/相机与末端差异，再区分控制问题和策略误差；不要只在推理端关闭GAZE、默默改训练集，或把全程MOVEJ+OCS2数据视为已经验证过的单一OCS2执行轨迹。具体证据和建议见仓库`docs/W2_HEAD_CAMERA_EE_AUDIT_20261207.md`。

## 短训练的离线验收

先用 handbook 第 11 节的 20 步配置验证加载、反向传播、保存及重载；用户要求检查收敛迹象时，再做有界短训练和固定样本比较，不自动扩到 80k。W2 的 20／500 步证据见仓库 `docs/W2_ACT_SMOKE_20261206.md`。

- ACT 总 loss 含 KL，不能独自证明动作学会。用 `eval()` 的零隐变量推理、checkpoint 自带预处理和反归一化，仅输入部署可得观测；排除未来 action，遮掉 action padding，分别比较首动作和 chunk 的 EE／夹爪误差，并保留未训练及常量均值基线。
- 离线留出按完整 episode 划分。LeRobot 0.5.1 的 `dataset.episodes` 过滤不重算元数据统计；完整集统计包含留出回合时，明确只是诊断划分，不能宣称严格独立验证。严格验证需训练回合独立统计。
- 本机 ACT 的自动配置可列出 `observation.ee` 和物体字段，实际机器人状态输入仍是 `observation.state`；通过只供 state＋图像的 checkpoint 预测确认，不按配置字段列表推断模型消费了所有真值。
- 清理 `PYTHONPATH` 后，已安装 ROS 插件可能在自动发现阶段报缺少 `rclpy`；本机 0.5.1 捕获后仍可离线训练。结合退出码、实际训练日志和 checkpoint 判断，不为消除这项日志混用编排／ROS 环境，也不忽略新的异常。

## 授权后的正式长训练

用户明确要求正式训练后，冻结数据版本和 episode 范围、初始化／续训方式、参数及独立输出目录。短训练使用留出划分不代表正式全量训练也有留出集；全量训练后的离线误差只能称拟合诊断。W2 全 80 回合的 80k 启动与验收记录见仓库 `docs/W2_ACT_80K_20261206.md`，以报告实际状态为准，不把启动记录当完成记录。

用户要求“启动后不用持续盯跑”时，使用与会话解耦的后台进程，保存实际命令、数据版本、日志、PID和退出码；确认初始训练步数推进且指标有限后交还对话，按用户提醒查询，不自行创建周期任务。启动通过与80k完成分别记录，不能预写完成。W2修正110轮的本机记录见仓库`docs/W2_ACT_110EP_80K_20261207.md`。

持续监测或后续查询时，检查日志步数推进、有限 loss／梯度、进程退出和 checkpoint 保存；异常停止后报告，不默认改代码重启。完成必须核对实际最终 step、退出码、last 指向、训练状态和完整预／后处理产物，再离线重载检查。只授权训练时，不顺带启动 Isaac 或在线策略。用户明确要求续训时使用官方 resume，不能靠复用已有输出路径模拟续训。

本机 W2 80k 于 2026-12-07 训练及离线重载通过，尚未在线闭环。检查原始预测四元数范数和 episode 内目标符号连续性：q／-q 等价不代表适合直接做分量回归；不能用归一化角误差掩盖完整 chunk 的低范数输出。W2 发现少量左手未来动作低范数与目标符号跳变邻近，修正方案须另建数据版本并验证，不原地改已训练数据、不自动重训。具体证据及待办见上述 80k 报告。

## 输出隔离与附加排障

通用四元数修复已提供 opt-in `export.quaternions: {mode: continuous, initial: largest_component_positive}`，仅用于绝对 EE action；省略保持旧行为。历史快照仍不允许冲突覆盖；原始帧已清理时，用正式 `sdg.sh derive-lerobot` 派生新 v3.0 版本，配置只含 schema_version/quaternions，禁止重复应用坐标变换或夹爪标注。该工具保留视频和时间轴，并以 float64 重算全局／逐回合动作统计，不继承旧 QA 标记。具体命令和限制见 `docs/SDG_EXPORT_CONTRACT.md`；W2 部分回合短训练结果见 `docs/W2_QUATERNION_FIX_TEST_20261207.md`。不改 G1/G1D 任务默认配置。

W2 四元数后续诊断见仓库 `docs/W2_QUATERNION_AUDIT_20261207.md`：当前 wxyz→xyzw 顺序正确，FK 矩阵转四元数逐帧分支切换产生 21 处左手翻号，G1D 基准未触发。低范数预测即使归一化仍可能方向错误；不能用部署归一化替代标签连续化与重训验证。修正时另建数据版本并重算统计，保留旧模型和契约；不要逐帧强制 w≥0，需按回合做时序符号连续化并核对跨回合起始符号。

正式入口始终是扩展的 `scripts/sdg.sh`。auto 用运行时批次／run 分配规则决定会话输出；任务 output.dir 不是 live 全局覆盖。先选批次并 dry-run 核对实际路径，不通过改 task_key 隔离数据。首轮保留原始帧（--no-export）。

历史误判、工具检查、本机包装脚本说明按需读 [调试补充](troubleshooting.md)，不将其中路径和实验命令放进主线步骤。
