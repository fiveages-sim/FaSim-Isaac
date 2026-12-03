# G1 站立与一键采集复测（2026-12-02）

这是 handbook 第 13 节的本机验证记录，不是新的部署步骤。验收目标是站立策略、动作编排和数据采集能够执行；本轮不要求插管成功，也没有验证 G1 ACT 推理。

## 运行条件和命令

用户重启 Isaac 并打开 G1 场景，保持 Stop。站立仓库 `robot-policy-deployment` 的 HEAD 为 `8c0578137073`，另有既存未提交修改；交接时需要一起核对。服务端监听 `127.0.0.1:18791`。使用 Unitree 腿部策略，腰保持，双臂用 `split_body` / `isaac_waist`；OCS2、关节状态广播器和左右夹爪控制器 active。

```bash
cd ~/robot-policy-deployment
env -u PYTHONPATH uv run --locked python -m g1_policy_deployment.policies.unitree.policy_runner
```

runner 连接后自动 Play，站立循环持续推进。另一个终端使用正式 SDG 入口：

```bash
cd ~/FaSim-Isaac
export FASIM_SDG_DATA="$HOME/fasim_data_handover/g1_retest_20261202_01"
export FASIM_SDG_RUNTIME="$HOME/fasim_data/.runtime"
export LEROBOT_ROS2_DIR="$HOME/lerobot_ros2"
./exts/fasim.replicator.sdg/scripts/sdg.sh randomize \
  --robot unitree_g1 --task sinopec_test_tube --snapshot
./exts/fasim.replicator.sdg/scripts/sdg.sh auto \
  --robot unitree_g1 --task sinopec_test_tube \
  --rounds 1 --every 10 --camera all --no-export
```

本机 G1 任务 YAML 的 `output.dir` 同步为上述独立数据根，原文件备份在 `/tmp/g1-task-before-retest.yaml`。runtime 使用当前 Isaac 已有的 socket 目录；新电脑按实际启动配置设置，不能照搬本机路径。没有使用 `tools/sdg-local-test.sh`。

## 验证结果

- 9 个编排 block 均执行到结束，插管步骤完成 coarse 后重新规划；之后 HOME → HOLD 正常归位。没有出现之前 G1D 的启动卡死。
- 自动采集 1/1 轮完成，任务几何判定 0/1 成功。`stop_reason=manual` 表示编排结束后停止采集，不表示用户手动中断，也不表示任务成功。
- `done_checker.enabled=true`，不是首轮漏启。末态试管与目标 XY 偏差 247.6 mm、倾角 89.51°，未满足原成功阈值。保留失败标签，不导出为成功训练样本。
- 595 帧、33 关节，仿真采样间隔 50 ms，`capture_errors=0`；打包数值字段无 NaN/Inf。三路 RGB 和深度逐帧可读，分辨率 640×480，深度全部有限；各路 RGB 均有 595 个不同帧。
- 自动裁剪保留 543 帧，`joint_pos_cmd` 保留为 543×33。自动 pack、trim 完成；没有在 G1 上额外验证训练导出或回放。
- 左右末端最大位移分别约 216 / 265 mm，基座 XYZ 极差约 16.91 / 6.67 / 0.31 mm。逐帧基座 FK 的指令与实测末端平均差约 3.2 / 3.3 mm，不能据此推断插管一定成功。
- 结束时 Ctrl+C runner，Isaac 日志确认 `Session drive parameters restored; simulation remains paused`。

编排仍报告 `tube_bottom` 抓取偏移接近零；本轮不据此改几何或放宽成功阈值。该警告与机体摆动应在后续提高插管成功率时分别核查。本次未增加运控或站立策略代码修复，也没有在运行中重新编译控制器。

## 证据位置

数据：`~/fasim_data_handover/g1_retest_20261202_01/unitree_g1/sinopec_test_tube/run_001`。

编排/采集日志：`/tmp/g1-sdg-auto-20261202.log`。Isaac 日志：`~/.nvidia-omniverse/logs/Kit/Isaac-Sim Full (Newton)/6.2/kit_20261202_194401.log`。临时日志需随交接归档；原 G1D 数据未覆盖。
