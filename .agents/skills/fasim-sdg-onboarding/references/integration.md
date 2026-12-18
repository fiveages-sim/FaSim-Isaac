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

翻转或偏置放置可配置物体 `up_axis` 和参考物局部 `target_xy_m`。按[叶片任务](../../../../exts/fasim.replicator.sdg/configs/fiveages_w2/tasks/siemens_transfer_blade.yaml)核对方向、单位和容差。手动 `smoke` 缺少物体等必要项时只验收数据通路，随后用完整预设验证成功和失败样本。

自包含单队列已有命名 Judge 规则时，可在 SDG 任务开启 `motion.require_judge: true`。保持项目自动报告和默认输出配置。每轮用新目录，自动采集核验 `judge/*/report.json` 和 SDG 采集判据。缺报告、漏阶段、场景不符或检查未通过时保留原始数据排查。独立编排和手动导出仍须人工核验。

含底盘导航的任务先检查 Nav2、场景初态和实际规划 URDF。W2 叶片使用 `env/Anigon/sdg.usda` 对齐 ±68 mm 双臂安装座，检查固定关节锚点及 `diag` 的双侧 FK 一致性。每次重新启动编排前恢复机器人、物体和导航初态。16 维 EE 加夹爪动作没有导航指令，需单独说明移动段执行方式。

### 从旧工作区迁移

1. 使用自包含 `env/<机型>/robot.yaml`，核对旧配置继承后实际生效的夹爪、坐标和控制栈。`default.usda` 可叠加原场景，显式保留单位、上轴和时间元数据。SDG、编排与 Isaac 使用同一入口。比对 `task_queue` 参数和物体抓取点，新加 Judge 的 block ID 单独检查。
2. 在交接动作中，先在接管手闭合后记录 `grasp`，再在原手撤离后检查 `held`。只设置 `max_in_hand_slip_m` 而无对应手的持物参考时，检查可能被跳过。查看 `checks[].metrics.in_hand_slip_pos_m`，缺项不能算作滑移验证。
3. 比对 USD、URDF、实测关节范围和 Judge 的归一化端点。G1D 的 Dex1 行程为 −20 到 24.5 mm，composer `ac02817` 的自动配置按 0 到 38.4 mm 换算并截断。不能从读数 0 推断夹空。结合真实物体抬升、交接持稳和入孔结果，具体配置见项目 `SDG_ONBOARDING.md`。升级 composer 后重新核对。
4. `motion-preflight` 缺 ROS 依赖时检查首个导入错误，按实际运控缓存显式传 `--urdf` 和 `--ocs2-info`。记录识别到的活动物体数量和夹具参考。`ac02817` 离线点云会漏掉原生 Cube，Dex1 的实时 eef 到 tcp 路径也没有离线 `ee_tip` 模型。保留离线异常和在线结果，不要更改在线位姿或阈值来消除离线告警。
5. 在新数据目录恢复初态并建立快照，再让 `auto --rounds 3 --no-export` 在同一进程连续随机化。逐轮核对首帧、帧间隔、三路图像、FK、阶段报告、末帧判定和墙钟耗时。分别汇报采集完成数与任务成功数。

## 联合测试：验收 B

1. 先完成 A。检查动态物体 `/get_entity_state` 和静态抓取点 `/get_prim_attribute`。停止竞争的目标发送器，确认内部运控运行，双足保留独立站立策略。
2. 新建项目按[项目编排 Skill](../../fasim-project-motion-generation/SKILL.md)验证动作。核对[手册第 7 节](../../../../docs/SDG_HANDBOOK.md#7-motion-generation-接入接口物体和流程)的布局和 Judge 报告，区分编排独立执行与 SDG 发起编排。
3. 按[手册第 8 节](../../../../docs/SDG_HANDBOOK.md#8-联合测试二sdg-一键启动编排)运行 `doctor`、`motion --check` 和单轮测试。预检会导入 ROS 编排接口。对自包含项目，预检还通过 composer 注册表核对所选机器人文件、任务文件与场景。若报错，先检查实际编排版本以及 `default_scene` 是否存在于 `scene_presets`。服务在线、物体可达和实际动作需另外验证。由 HOME、开合爪和小移动开始，逐步覆盖完整任务。保留首条异常与控制器状态。

故障按顺序排查：

1. Isaac 扩展与资产：`fasim.ros2.nodes`、`isaacsim.ros2.control`、bridge、sim_control、Replicator、SDG 是否启用；Play/variant/prim 是否正确。
2. SDG 通信与启动：doctor、socket、数据根、`motion --check`、旧编排进程。
3. 编排与 ROS：第一条异常、controller 状态、服务、TF、物体/抓取点查询及技能参数。有服务不代表 prim 存在。

## 采集质检：验收 C

环境已配置时优先交付 [菜单流程](interactive.md)，以下 CLI 顺序用于脚本化或隔离故障。命令选项先核对当前 `sdg.sh <command> --help`：

1. 场景处于干净初始状态，保存并验证随机化快照；小范围随机化后确认物体落稳、无穿透、可达。
2. `capture --preset smoke` → `status` → `stop`。先确认头相机和关节数据。smoke 不包含完整末端/物体，不能拿它验收任务成功。
3. 对通过启动预检的任务，恢复初态 → `capture --preset act_train` → `motion` → 等待收尾 → `stop`，保留真实 session 目录。核对单轮和批量入口选择的机器人、任务与场景预设。
4. `info <session>`、`pack <session> --robot ...`、`diag <session>/episode.npz`、`shots <session> --segment`。看图像是否更新、DOF/数据维度、NaN、TCP/物体位姿、时间戳、成功标记。
5. 经菜单做关节/末端回放；确认驱动归属，不与编排同时写目标。回放显示轨迹不等于重新抓取必然成功。
6. `auto --robot ... --task ... --rounds 2 --no-export --dry-run` 后再运行去掉 dry-run 的命令。检查初态恢复、随机化、失败识别、归位和每轮样本完整性。

频率按场景物理步频与 every 换算，另外检查相机有效更新；不能用墙钟性能代替数据时间轴。最终交付一条成功样本、必要故障日志和当前配置版本，并列出未完成的测试。

迁移后的版本、全部合并冲突及逐步重测命令见 [项目迁移记录](../../../../docs/archive/migration/SINOPEC_PROJECT_MIGRATION_20261203.md)。不要把旧审查记录中“尚未迁移”的判断当作当前状态。
