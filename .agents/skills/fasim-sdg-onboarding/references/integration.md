# 从运控接到编排与 SDG

从零建立项目包先读 [新项目配置工作流](new-project.md)，以下说明字段与验收。

## 资产和 description：验收 A

复用同事已完成的 description/controller，不另造一套接口。测试 env 应包含机器人、任务物体和相机；核对引用资产均可加载、相机 prim 完整、关节映射与 description 一致。

- 根据资产实际能力设置 `Robot`、`Physics`、`ROS`、`EE`、`Camera`、`Sensor` 等 variant。变体名以当前资产为准，Stop 时修改。
- `ROS=fiveages` 内的 `ROS2ControlLaunch` 必须指向实际 articulation；xacro 支持 `isaac_sim`；控制器 YAML 与 info 的关节、TCP、模型维数一致。
- 内部节点默认全身模式不代表每种机器人都应强行用 WBC。读取资产 mode 与 description；手臂分体控制、底盘控制和双足站立策略可各自拥有不同接口。
- 用同事现有调试工具或 fa-py-libraries 的 Viser 逐项验证：HOLD、HOME 完成、关节运动、左右末端、夹爪、支持的底盘解锁功能。Viser 也需 source 同一运控 workspace。
- HOME 通常是异步插值，不能刚进入 HOME 就切 HOLD。等实际到位，再进入下一阶段。

G1D 参考：`/World/G1D`，WBC `mobile_base_tcp`，底盘可参与规划；试管任务会主动锁底盘。G1 参考：`/World/G1/G1_Lower/pelvis`，手臂控制 `isaac_waist`，腿腰不由该 OCS2 手臂控制器驱动；另需站立脚本和策略 runner。当前 G1 场景采用到同级 robot-policy-deployment 的相对脚本绑定，先检查目录布局与模型文件；只有布局不同才调整路径。不要向 G1 照抄 G1D 的 BASE_LOCK/WBC 命令。

## SDG 配置

配置根：`exts/fasim.replicator.sdg/configs`。从最接近的现有配置复制，然后逐项修改。

| 文件/字段 | 核验内容 |
|---|---|
| `<robot>/robot.yaml` | `robot_key`、articulation/base prim、实际 DOF 数、夹爪关节 |
| `ee_links` | 动态父刚体和 TCP 固定平移；当前 offset 不表达任意固定旋转 |
| `planning` | 本次运控使用的 URDF、TCP frame；多个缓存并存时显式指定 |
| `tasks/<task>.yaml` | 场景、变体、相机 prim、动态物体、随机化、采集 preset |
| `done_when` | 插入判据的 object/rack/孔偏移、xy/z/倾角/连续帧；新任务先确认是否适用 |

`expected_dof_count` 是仿真 articulation 的 DOF 数，不是 `/joint_states` 的子集大小。相机/物体标识影响打包和训练字段，不能中途随意改名。

当前 live 数据根来自 `FASIM_SDG_DATA`（默认 `~/fasim_data`），控制 socket 位于其 `.runtime` 下；若设 `FASIM_SDG_RUNTIME`，两边也要一致。Isaac 与 CLI 使用相同设置。交付示例的任务 `output.dir` 留空；它影响离线 recorder 和初态快照。live 会话按所选批次／显式 --out 或默认 run 分配规则输出，不能用 YAML 的 output.dir 统一覆盖所有入口。跨机器核对实际会话路径和快照路径。

`done_when` 的插管模式按世界 xy/z 和物体 +Z 倾角判定，不适用于任意倾斜插孔或其他任务。自动采集在完整编排结束后检查末尾连续帧，要求判据使用的位置与姿态字段完整有限，不锁存中途成功。直接采集的旧锁存模式仍可用，不能混淆。以成功、悬空对齐、错孔/旁落、倾倒样本分别验证，不能只用成功样本标定阈值。

有序抓放选 `placement_sequence`。先验证交接点放置与释放，再验证下一只手抓取和最终释放。W2 中间判据同时要求接收手远离方块，防止左手纠偏造成误判。参考[判据字段](../../../../docs/sdg/SDG_PLACEMENT_COMPLETION.md)。

## 编排配置

共享 profile 在 lerobot_ros2 的 `examples/IsaacSim/robots/`；Sinopec 工作区在 fa-project-usd 的 `Sinopec/2026-10 Test Tube Picking/motion/G1` 和 `motion/G1D`，任务在其中 `task_configs/`。保留隐藏 `.meta` 和指向原场景的相对 `env` 链接。项目 robot.yaml 用 extends 和 `${LEROBOT_ROOT}` 引用共享接口。

- `robot.yaml`：唯一 `key`、动态 `base_link_entity_path`、ROS 接口、目标/指令 TCP frame；内部运控路径将外部 `ros2_stack.motion.required` 设为 false。
- `.meta/objects/*.yaml`：动态物体 `object_prim_path` 和局部 grasp frame。物体实时位姿经 `/get_entity_state`，静态抓取偏移经 `/get_prim_attribute`。
- 任务 YAML：`task_key`、`default_scene`、`scene_presets`、`runtime_defaults`、`task_queue`。先 HOME/单步，再组成完整动作及收尾。
- 技能用 composer 当前 registry 中的名字。新增一个 YAML 名称不会自动生成 skill。配置接入中若缺少现有技能，先报告缺口；实现/注册属于另行授权的开发。
- SDG 任务 YAML 的 `motion: {workspace, robot, task}` 指定项目（workspace 相对 FaSim 根）；新任务优先改配置。自动采集不再调用失败 HOME 或根据任务判定停止批次；HOME 应写进任务编排，旧 motion.failure_recovery 不再生效。旧配置才回退 DEFAULT_MAP。

显式 `--workspace` 指向项目的 `motion/G1` 或 `motion/G1D`；不能再用旧 examples 工作区寻找已迁走的试管任务。不要照搬旧文档的 `--scene lift`；当前试管示例是 `default`，新任务看自己的 scene_presets。

## 联合测试：验收 B

在 SDG 扩展根目录，替换下面的 `ROBOT`/`TASK` 后操作；不把尖括号占位符原样传入 shell。

```bash
ROBOT=unitree_g1d
TASK=sinopec_test_tube
export LEROBOT_ROS2_DIR="$HOME/lerobot_ros2"
./scripts/sdg.sh doctor
./scripts/sdg.sh motion --robot "$ROBOT" --task "$TASK" --check
```

这是参考例子。预检只确认仓库、workspace、环境位置和映射，不证明 ROS 服务或技能执行成功。当前实现甚至可能在 activate 路径为空时预检成功，必须另外核实解释器和 `motion-generation` 能用。

确认仿真/控制器已运行，停掉 Viser 连续目标，再用 `motion --robot ... --task ... --scene default` 执行一轮。手工隔离 SDG 启动问题时，使用：

```bash
motion-generation --workspace "$HOME/FaSim-Isaac/environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/motion/G1D" \
  --robot unitree_g1d --task-key pick_tube_full --scene default \
  --no-reset --no-ensure-ros2-stack
```

故障按顺序排查：

1. Isaac 扩展与资产：`fasim.ros2.nodes`、`isaacsim.ros2.control`、bridge、sim_control、Replicator、SDG 是否启用；Play/variant/prim 是否正确。
2. SDG 通信与启动：doctor、socket、数据根、`motion --check`、旧编排进程。
3. 编排与 ROS：第一条异常、controller 状态、服务、TF、物体/抓取点查询及技能参数。有服务不代表 prim 存在。

## 采集质检：验收 C

环境已配置时优先交付 [菜单流程](interactive.md)，以下 CLI 顺序用于脚本化或隔离故障。命令选项先核对当前 `sdg.sh <command> --help`：

1. 场景处于干净初始状态，保存并验证随机化快照；小范围随机化后确认物体落稳、无穿透、可达。
2. `capture --preset smoke` → `status` → `stop`。先确认头相机和关节数据。smoke 不包含完整末端/物体，不能拿它验收任务成功。
3. 恢复初态 → `capture --preset act_train` → `motion` → 等待收尾 → `stop`，保留真实 session 目录。
4. `info <session>`、`pack <session> --robot ...`、`diag <session>/episode.npz`、`shots <session> --segment`。看图像是否更新、DOF/数据维度、NaN、TCP/物体位姿、时间戳、成功标记。
5. 经菜单做关节/末端回放；确认驱动归属，不与编排同时写目标。回放显示轨迹不等于重新抓取必然成功。
6. `auto --robot ... --task ... --rounds 2 --no-export --dry-run` 后再运行去掉 dry-run 的命令。检查初态恢复、随机化、失败识别、归位和每轮样本完整性。

频率按场景物理步频与 every 换算，另外检查相机有效更新；不能用墙钟性能代替数据时间轴。最终交付一条成功样本、必要故障日志和当前配置版本，并列出未完成的测试。

迁移后的版本、全部合并冲突及逐步重测命令见 [项目迁移记录](../../../../docs/archive/migration/SINOPEC_PROJECT_MIGRATION_20261203.md)。不要把旧审查记录中“尚未迁移”的判断当作当前状态。
