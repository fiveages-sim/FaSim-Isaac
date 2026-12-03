# G1D 本地复测：推理与独立数据小循环

## 已确认的启动故障与修复（2026-12-02）

G1D 的 `mobile_base_tcp.info` 在 Unitree 提交 `c5aff805` 中把自碰撞对改成 torso–shoulder_yaw，并移除了 `activationDistance=0.03`。正常 HOME 姿态下，当前规划 URDF 的肩部碰撞几何距躯干只有约 6.05 mm，零位约 4.80 mm，低于 `minimumDistance=0.01 m`。因此运控收到命令、进入 OCS2 后又触发保护退回 HOLD，客户端每 100 ms 轮询会漏看短暂的 OCS2。

实际连续订阅记录：修复前两次单发命令都在进入 OCS2 后约 40 ms 回到 HOLD。修复将 mobile-base 的碰撞对与现有 main／fixed-base 配置对齐为 torso–elbow/wrist_pitch，保留 `activate=true` 和 10 mm 阈值，恢复 30 mm 激励距离。离线核验 HOME 附近的新碰撞对最小距离约 38.9 mm（零位约 37.3 mm）。本修改只针对 G1D，不改 G1 的碰撞配置。

本机 install 为 symlink-install，已确认 info 指向源码；通过 deactivate → unload → load active 重新加载 WBC。修复后同一测试两次单发 OCS2 均保持 4 秒，直到主动发送 HOLD 才退出，切换回执约 20 ms。普通使用者修改配置后应重启 Isaac；动态库有变化时尤其不能只重新 source。

排查时持续订阅，而非只读一次最终状态：

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
timeout 15 ros2 topic echo /fsm_state --qos-durability transient_local
```

在另一终端启动推理或编排。如果出现 `2 → 3 → 2`，查保护条件、实际加载 info 的碰撞对和其他命令源，不用持续重发 3 强行维持。推理入口现已取消诊断期间添加的每秒重发；运行中离开 OCS2 会停止策略输出并报错。

早先另有独立的构建问题：WBC `c91239e` 与公共运控 `90c1c56` 接口不配套。公共运控快进到同分支 `b57d167` 后，36 个相关包全部构建成功，日志 `/tmp/sdg-g1-rebuild-matched.log`。这解决的是编译问题，不能用来解释上述碰撞退出。旧 Isaac 遗留的 target-manager 进程也已单独停止；未证明它是本次 HOLD 故障根因。

本轮一键编排完成 14 个任务块并正常退出，用户现场确认编排成功。原 v2/80k 的完整推理任务另行验收，不将约 20 Hz 策略循环当成抓管／插管成功。

日常运行只需以下命令。import、topic hz 是首次验收或排障步骤，不要求每次重复：

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/lerobot_ros2/.venv-train/bin/activate
cd ~/lerobot_ros2/examples/IsaacSim
LEROBOT_ROS2_DISABLE_CV_BRIDGE=1 PYTHONUNBUFFERED=1 python inference.py \
  --robot unitree_g1d --task pick_tube_full \
  --dataset "$HOME/lerobot_datasets/g1d_tube_v2" \
  --train-config "$HOME/act_runs/g1d_tube_v2_80k/checkpoints/last/pretrained_model" \
  --n-action-steps 100 --hz 20 --clock wall
```

本次同时修正推理入口：HOLD／OCS2 切换失败立即返回失败，主入口断开接口并报错，不再反复重试后仍打印成功、进入策略循环。失败分支已用 mock 状态测试；在线单发 FSM 验收见上文。

只有看到 `FSM=OCS2` 确认、终检通过并开始策略循环，才算启动通过。持续 HOLD 时查看运控日志和 `/fsm_command` 的订阅者／发布者，不能靠改策略参数、相机分辨率或反复发命令掩盖。当前 1280×720 配置自动适配实际 640×480 的警告出现在连接成功之前，并不是这份日志中的阻塞点。

## 独立数据目录的小循环

所有测试保留既有 `~/fasim_data`、`g1d_tube_v2` 和 `g1d_tube_v2_80k`。选一个从未使用的新根，例如 `~/fasim_data_handover/g1d_20261202_01`。

**必须同时设置两处**：任务 YAML 的 `output.dir` 与 Isaac／CLI 的 `FASIM_SDG_DATA`。当前 auto 从任务配置取输出目录，单改环境变量不够。不要改 `task_key`，否则还需要处理编排映射。

1. 备份 `exts/fasim.replicator.sdg/configs/unitree_g1d/tasks/sinopec_test_tube.yaml`；只将其中 `output.dir` 改为新根的实际绝对路径（例如 `/home/fiveages/fasim_data_handover/g1d_20261202_01`），不要填字面 `$HOME` 或 `~`。其余相机／随机化／成功参数先不改。
2. Isaac 终端启动前：

```bash
export FASIM_SDG_DATA="$HOME/fasim_data_handover/g1d_20261202_01"
cd ~/FaSim-Isaac
./run.sh
```

3. 打开 G1D 初始场景，ROS=fiveages，Play；确认控制正常。停止推理和 Viser 连续目标。SDG 终端使用相同根：

```bash
export FASIM_SDG_DATA="$HOME/fasim_data_handover/g1d_20261202_01"
export LEROBOT_ROS2_DIR="$HOME/lerobot_ros2"
cd ~/FaSim-Isaac/exts/fasim.replicator.sdg
./scripts/sdg.sh doctor
./scripts/sdg.sh motion --robot unitree_g1d --task sinopec_test_tube --check
./scripts/sdg.sh randomize --robot unitree_g1d --task sinopec_test_tube --snapshot
./scripts/sdg.sh randomize --robot unitree_g1d --task sinopec_test_tube --verify-snapshot
./scripts/sdg.sh auto --robot unitree_g1d --task sinopec_test_tube \
  --rounds 2 --every 10 --camera all --no-export --dry-run
```

确认 dry-run 打印的数据目录在新根下，再执行：

```bash
./scripts/sdg.sh auto --robot unitree_g1d --task sinopec_test_tube \
  --rounds 2 --every 10 --camera all --no-export
./scripts/sdg.sh list --robot unitree_g1d --task sinopec_test_tube
```

4. 检查新根下 `unitree_g1d/sinopec_test_tube/run_*`：成功标记、三相机、夹爪开合、完整任务与收尾。`--no-export` 保留原始帧。失败轮不要混进训练，先保留日志和原始数据排查。
5. 用手册的 `info / diag / shots / live` 检查实际输出目录，再导出新数据集：

```bash
env -u PYTHONPATH ./scripts/sdg.sh export \
  "$FASIM_SDG_DATA/unitree_g1d/sinopec_test_tube" \
  --out "$HOME/lerobot_datasets/g1d_handover_20261202_01" \
  --repo-id g1d_handover_20261202_01 --action-space ee_absolute_gripper \
  --lerobot-python "$HOME/lerobot_ros2/.venv-train/bin/python" -y
env -u PYTHONPATH ./scripts/sdg.sh export-check \
  "$HOME/lerobot_datasets/g1d_handover_20261202_01" --video-backend pyav \
  --lerobot-python "$HOME/lerobot_ros2/.venv-train/bin/python"
```

6. 两条样本只做数据与训练链路 smoke，不代表能训练出任务策略。正式推理先用旧 v2／80k 验证，训练 smoke 输出另用新目录，不能覆盖旧 checkpoint。
7. 测试结束后若恢复默认目录，先退出 Isaac，再恢复 YAML 的 `output.dir`，两个终端同步恢复／unset `FASIM_SDG_DATA` 后重启。保留本次新目录及日志，不删除旧数据。

## 本机测试入口

本机已配置测试根 `/home/fiveages/fasim_data_handover/g1d_retest_20261202_01`，仅 G1D YAML 的 output.dir 改到此处。启动配置也设置该数据根。为兼容正在运行的 Isaac，socket 仍固定在 `/home/fiveages/fasim_data/.runtime`（控制通信目录，不是本次数据输出）。使用本机包装入口避免每次手工 export：

```bash
cd ~/FaSim-Isaac
./tools/sdg-local-test.sh doctor
# 必须先恢复可信的初始场景/物体摆放，再保存新测试目录下的快照。
./tools/sdg-local-test.sh randomize --robot unitree_g1d --task sinopec_test_tube --snapshot
./tools/sdg-local-test.sh auto --robot unitree_g1d --task sinopec_test_tube --rounds 2 --every 10 --camera all --no-export
```

本轮只执行了 doctor 和 dry-run，没有启动采集。包装脚本是本机测试配置，跨机器交接需调整路径。旧 YAML 备份在 `/tmp/g1d-task-before-test-dir.yaml`。

推理仍有12个未由当前 ROS 关节状态提供的观测维度填0（轮子、脚轮和夹爪从动关节）。这是部署观测与训练数据的差异，后续提高成功率时应核对，不将填零视为真实反馈。退出路径已修复部分断连时的清理及 SIGINT 重复 disconnect。

## 修复后验收结果

- 编排：14 个任务块执行完毕、正常断开；用户现场确认成功。日志 `/tmp/g1d-current-motion.log`。
- 推理：恢复原始场景后，原 v2/80k、n_action_steps=100、20Hz 单发启动成功。连续状态记录未再出现 OCS2→HOLD；用户确认动作幅度正常，抓取和双手交接完成，左手插管失败。因此记录为功能恢复，不宣称单次任务成功或成功率达标。用户不要求继续调到100%。日志 `/tmp/g1d-fixed-infer.log`。
- 目标观测：右臂目标 XYZ 范围约202/140/283mm，左臂约134/98/194mm。此处是指令幅度，额外监测器因实测话题类型不匹配没有收到实测位姿，不能将这组数当成跟踪误差。
- 限时测试正常退出，没有 core dump 或重复 disconnect 报错；末段有三路图像同时断帧，尚未确认是否人为暂停，不把它记为已修复的相机故障。
- SDG：doctor 和两轮 auto dry-run 通过，目录为 `fasim_data_handover/g1d_retest_20261202_01/unitree_g1d/sinopec_test_tube`；未实际采集新数据。本次编排已改变物体位置，正式小循环前恢复初态并重新保存该测试目录的快照。
- 检查：相关 Python 文件编译检查、skill validator、三处仓库 diff whitespace 检查通过。未提交、未推送；G1未做本轮运行回归。

后续两轮实采已完成。首次采集完成检测器初始化缺陷、数据质量和工具验收见 [两轮数据检查](G1D_SDG_DATA_QA_20261202.md)。该记录更新了前述“尚未实际采集”的阶段状态。
