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

## 输出隔离与附加排障

正式入口始终是扩展的 `scripts/sdg.sh`。auto 用运行时批次／run 分配规则决定会话输出；任务 output.dir 不是 live 全局覆盖。先选批次并 dry-run 核对实际路径，不通过改 task_key 隔离数据。首轮保留原始帧（--no-export）。

历史误判、工具检查、本机包装脚本说明按需读 [调试补充](troubleshooting.md)，不将其中路径和实验命令放进主线步骤。
