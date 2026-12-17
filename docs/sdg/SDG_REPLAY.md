# SDG 录制轨迹回放

使用已采样本检查关节和末端执行，回放不会重新执行编排。当前有 G1、G1D 与 W2 配置。G1 有在线验收记录，G1D 早期记录仅覆盖离线检查。W2 在独立准备阶段完成模式与初姿设置，EE 接管后只发送末端和夹爪命令，执行过程不切换 FSM。历史测试完成了操作段，动态跟踪仍有滞后。参见 [W2 回放验收](../archive/w2/inference/W2_EE_REPLAY_AND_INFERENCE_FOUNDATION_20261207.md)。

## 数据含义与配置

当前 EE 指令来自 `joint_pos_cmd → planning URDF FK`，不是编排器原始 EE 消息；这是既有数据链路的限制，本次保持不变。回放将 episode 的 `frame_id` 位姿通过实时 TF 转到控制器坐标系，用连续 `Pose` 接口发布，避免每帧 `PoseStamped` 触发新的单段插补。接口、坐标系和模式对齐有助于检查轨迹，但不能保证恢复原始编排的全部指令或接触结果。

配置读取当前 `configs/<robot>/robot.yaml` 的 `replay`，再递归合并 `configs/<robot>/tasks/<task>.yaml` 的 `replay`；任务覆盖同名字段，列表整体替换。显式 CLI 参数优先。批次的采集 preset 不决定控制话题。episode 元数据用于识别机器人与任务；缺少身份时显式指定 `--robot/--task`，身份冲突则拒绝回放。此次不改旧数据或采集元数据，运行报告记录本次最终配置。

| 配置 | 用途 |
| --- | --- |
| `joints.include/exclude/source` | 允许写入的关节和指令来源；默认 `cmd`，缺失时不自动改用实测 |
| `controllers.joint_pause/ee_required` | 关节回放需让出的控制器、EE 回放必须 active 的控制器 |
| `ee.topics/target_frame/tcp_frames` | 连续目标话题、控制器坐标系、归位使用的 TCP TF |
| `ee.fsm/mode_topic/mode_commands` | 运控状态与任务模式；等待反馈，不阻塞 Isaac 更新线程 |
| `ee.feedback_topics/joint_state_topic` | 控制器反馈及关节活动诊断；有反馈不等于轨迹精度验收通过 |
| `namespace` | 相对 ROS 名称的前缀；绝对话题保持原样，TF frame 名需独立配置 |
| `grippers` | 关节指令到控制器开合比例的固定行程映射，不使用单轮数据极值 |
| `reset_objects/homing_seconds` | 先接近所选首帧，再复位任务物体及速度；两种回放均生效 |

G1 关节回放只写双臂和两个主动夹爪关节，不写腿、腰或 mimic；G1D 额外允许腰与升降关节，不写轮子及脚轮。关节回放保留场景增益，不启动或终止独立站立策略。其他机型需自行配置并验收；当前 EE 数据结构仅支持 left/right 通道及连续 Pose 接口。

## 测试步骤

修改进程内回放代码后，按自己的方式重启 Isaac 并重新打开对应场景，保证加载新版。正常准备运控，G1 保持独立站立策略开启；停止会向同一上身发送目标的编排和推理。不要同时采集和回放。

从仓库根运行；把 `EPISODE` 换成目标批次内的完整 `episode.npz`（原始路径或归档链接均可）：

```bash
EPISODE=/absolute/path/to/batch/npz/run_001/episode.npz
./exts/fasim.replicator.sdg/scripts/sdg.sh live "$EPISODE" --drive ee --check
./exts/fasim.replicator.sdg/scripts/sdg.sh live "$EPISODE" --drive joints --check

# 在线：先测 EE，保持对应运控 active。
./exts/fasim.replicator.sdg/scripts/sdg.sh live "$EPISODE" --drive ee --wait
# 再测关节：只暂停配置列出的上身控制器。
./exts/fasim.replicator.sdg/scripts/sdg.sh live "$EPISODE" --drive joints --wait
```

`--check` 只检查配置、字段和时间轴，不连接仿真，不验证在线 TF/控制器。菜单仍提供两种回放；菜单没有列出其他数据根时可直接用上述绝对路径，不需要搬数据或改菜单路径逻辑。

关节回放结束默认保留被暂停的上身控制器为 inactive，避免自动交接至旧目标；下一次 EE、采集或推理前，按既有方式恢复运控/重开场景。`--restore-cm` 可显式请求结束后仅恢复本次暂停的控制器，但自动交接仍需在线验收。回放不会重置全身、修改 drive gains 或结束腿部策略。

`live-pause/live-resume/live-stop/live-status` 分别暂停、继续、停止和查询辅助回放；停止回放不停止仿真。数据按照录制时间间隔和 `--speed` 发送，暂停后重定位播放时钟；每次 Kit 更新最多发送一个数据帧，仿真更新不足时会变慢，不保证实时速率。控制器/TF 准备超时、仿真停止或时间回退均明确报告失败，`--wait` 返回非零。

## 验收与报告

两种回放都会在 episode 旁保存 `*.replay_*.json`，记录配置、帧数、错误和控制器状态。关节模式另存仅包含所驱动 DOF 的目标/实测 NPZ；它不是完整机器人状态，不能直接当作全身 FK 输入。EE 报告列出消息数、反馈数和关节变化量，不把“发布完毕”写成“轨迹正常”或“任务成功”。

在线请观察双臂、夹爪、交接与 HOME，确认 G1 腿部策略保持运行；在 G1D 检查腰/升降控制范围。当前已用两机型现有完整样本分别检查两种模式的离线计划，并覆盖控制权、时间轴、物体复位和错误返回测试。

2026-12-04 首次新版 G1 在线测试暴露并修正两项问题：G1 双臂控制器不订阅 G1D WBC 的 `mode_command`，已移除 G1 的该项要求；Kit 更新中限量处理 ROS 回调会使进程内 TF 落后，已改为回放节点独立 executor 持续接收，回调不访问 Isaac 场景，结束时清理线程与节点。保留原 TF 时效阈值。重启后用 `~/fasim_data/unitree_g1/sinopec_test_tube/g1_v3_test/npz/run_002/episode.npz` 完整回放 770 帧、耗时 97.55 秒、无错误；左右目标反馈各 1785 条，用户确认 EE 回放成功。报告为同目录 `episode.replay_20261204_135852_977523.json`。用户另已自行验证该样本的 joint 回放，无需重复测试。

开始时试管架约 2–3cm 的位置跳变是 `reset_objects: true` 将物体恢复到录制首帧，并非新一次随机化；新版 EE 与关节模式均执行这一机制，用户确认保留。只观察空走轨迹时可显式 `--no-reset-objects`。此旧样本为三路 640×480 且 RAW 已清理，只用于回放验收；正式 G1 训练必须新建使用混合分辨率的批次。
