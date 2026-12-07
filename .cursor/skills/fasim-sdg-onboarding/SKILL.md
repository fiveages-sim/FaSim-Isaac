---
name: fasim-sdg-onboarding
description: 对 FaSim SDG、Isaac 内置运控、motion-generation 和 LeRobot 采训推做环境问诊、接入配置及验收；适用于同组交接、已有部分环境、从已有仿真场景以配置接入新机器人任务（含项目级编排）和数据闭环排查。
---

# SDG 接入与交接

本技能处于持续验证阶段，非最终交接版本。按实际证据分别报告采集、训练、执行链路和策略闭环状态；W2采集/训练通过不等于在线推理通过。

从开发者现有环境继续工作，先诊断，再按目标补齐。G1D 是轮式双臂任务的参考，G1 是另含站立策略的双足案例，都不是所有机器人的硬编码模板。

## 先问诊，不直接改文件

1. 读取已有说明、仓库状态和本地配置。缺路径先查当前及相邻工作空间。不要因文档里写了安装步骤就直接执行。
2. 输出简短状态表：平台／机器人、父仓与子模块分支和 SHA、未提交改动、Isaac 版本与启动 profile、实际 ROS workspace、编排／训练 Python、场景、SDG／编排包、已验证到哪一步。
3. 对仍未知的目标集中询问：本次是只检查环境、补齐数采、接新机器人、批量采集，还是训练后仿真闭环？机器人是轮式／固定基座／双足，是否涉及实机？已经明确的答案不再重复询问。
4. 目标未明确时只做只读检查。明确后给出缺口、拟改文件和验收点，在用户授权范围内继续，不为每项常规配置修改重复请示。

```bash
python3 .cursor/skills/fasim-sdg-onboarding/scripts/inspect_env.py \
  --fasim /path/to/FaSim-Isaac --lerobot /path/to/lerobot_ros2 \
  --ros-ws /path/to/ros2_ws --isaacsim /path/to/isaacsim
```

脚本不安装、不切分支、不 source 配置、不启动 ROS。`submodule status` 的 `+` 只是 gitlink 差异，另查子模块源码状态。目录存在不代表包可导入或服务可用。

新机器人／新项目接入时，必须继续读取 [配置接入工作流](references/new-project.md)。先补齐任务意图、当前手型、控制模式、是否允许底盘参与、目标物体/抓放点及成功条件；不能仅因已有 USD 就假定动作语义。默认只修改本任务 YAML、项目资产配置和本机路径配置；缺能力时报告缺口，不自动改公共源码。

## 按缺口读资料

| 当前缺口 | 只读相关材料 |
|---|---|
| 分支／依赖／启动配置不清楚 | [环境检查](references/environment.md) |
| 已建新场景，需要生成项目内编排包并接 SDG（例如 W2） | [配置接入工作流](references/new-project.md)，再按缺口读 integration |
| 同事运控已完成，尚未接内部节点、SDG 或编排 | [接入与验收 A—C](references/integration.md) |
| 环境已配好，需要日常菜单操作／批次管理 | [交互操作交接](references/interactive.md) |
| 批量采集、数据转换、ACT 或在线推理 | [采训推与快速验证](references/training-inference.md) |
| 主线之外的误判、历史故障、数据工具或本机包装脚本 | [调试补充](references/troubleshooting.md) |
| 双足腿部策略、控制权、站立与编排干扰 | [双足人形](references/humanoid.md) |

完整可执行教程在 [handbook](../../../docs/SDG_HANDBOOK.md)。只读当前阶段需要的章节，不让开发者重新走所有步骤。

正式示例使用扩展的 `scripts/sdg.sh`；`tools/sdg-local-test.sh` 只在本机调试补充中出现，不是安装或运行依赖。编译按环境参考的 `--packages-up-to` 依赖闭包命令，避免默认全量构建。

## 修改顺序与接口约定

1. **优先配置**：本机覆盖 → 新机器人 SDG 包 → 新机器人编排 YAML／资产 variant → description 和 info。复用已有 controller/interface；不为换路径、帧名或机型增加源码分支。
2. 当前 schema／接口不能表达需求时，先说明缺口与回归范围；配置接入任务不自动转为源码开发，只有用户另行授权才改源码。例如超出已有 insertion / placement_sequence 的任务判据、含固定旋转的 TCP offset 目前尚未完全配置化，不虚构不存在的配置键。
3. 当前主线：`run.sh` 的 `newton-physx` 启动后，先在 Isaac 内切到实际 PhysX 并确认，再打开 env USDA、Play、采集；每次重启重复，预设名不等于求解器。启动细节见环境参考。`ROS=fiveages` 内部 `ROS2ControlLaunch`，xacro `isaac_sim` → `IsaacSimSystem`。不再对同一机器人启动外部 controller manager。资产根和 articulation 根可能不同。
4. SDG 用 Replicator／仿真状态采集；CLI → Isaac 为 Unix socket，编排／推理 → 运控和仿真查询为 ROS。分别排查，不把话题录制教程当作 SDG 实现。
5. SDG 与编排是两套配置；核对 robot/task key、物体 prim、坐标系和 skill 注册。SDG 启动编排保留 `--no-reset --no-ensure-ros2-stack`。
6. `joint_pos` 是观测，`joint_pos_cmd` 是目标。实测末端用动态刚体＋TCP，指令末端由匹配的 planning URDF 做 FK。基座运动、四元数顺序和夹爪语义必须与部署一致。新夹爪/运控原点用可选任务 `export` 显式配置并冻结；历史数据用 `export --export-config`，见仓库 `docs/SDG_EXPORT_CONTRACT.md`。不得按首帧猜端点或在推理中重复转换已转换的动作。
7. `done_when` 默认保留插管几何判据；有序抓放可选 `type: placement_sequence`，按仓库 `docs/SDG_PLACEMENT_COMPLETION.md` 配置阶段、释放及静态目标采集；自动采集在完整编排结束后检查末尾连续帧，不锁存中途成功。任务失败只影响标签和训练导出，不改变动作或结束批次。编排退出 0 不能当成功标签。G1 已启用可选 `feedback_step`/`feedback_gain` 插入反馈；旧 `align_segments`／无反馈超时实验仍已回退，两者不要混淆。
8. 编排 `.venv` 与 LeRobot `.venv-train` 分离；新电脑不依赖残留的 LeRobot editable 子模块。训练／离线导出清理进程 `PYTHONPATH`，在线推理 source ROS 并检查实际 NumPy 路径、禁用 cv_bridge。

保留已有改动；不自动 reset、stash、更新全部子模块或把开发分支改成 main。子模块按团队指定分支记录 SHA；更新到同一分支最新和向 main 合并是不同动作。父仓不能 fast-forward 时不强推或重置，用有针对性的兼容修改与回归报告说明 merge 潜力。

## 按验收点推进

- **A 资产与运控**：变体、内部控制器、状态／TF、双臂／夹爪和支持的底盘；双足另验站立及控制权。
- **B 编排**：配置预检 → 单步 → 完整任务；服务、物体查询、坐标转换和归位正常。 桌面双臂另检查闲置臂随腰运动、HOME 路径及连续放置目标的上下文残留，见 [新项目工作流](references/new-project.md#桌面双臂任务回位模式及多目标复用)。
- **C 采集**：随机化 → 短样本 → 完整样本 → 质检／回放 → 小批量。优先用菜单“一键数采”（保留原始帧）；CLI 首次用 `auto --no-export`。
- 新任务通用随机化可先试 opt-in v2，参考仓库 `docs/SDG_RANDOMIZATION_V2.md`；保留 v1 试管语义，独立快照目录，先 preview/布局读回再验动作范围。v2 不保证 IK、碰撞和布局自动回放；无验收不启用正式采集随机化。
- 可移动视觉目标区另核对非刚体位姿录制与回放；回合内固定的 Xform 用 `static_prims`；随机化/录制可用不代表回放支持该类型，见 [新项目工作流](references/new-project.md#可移动视觉目标区)。
- **D 策略**：数据加载与动作语义 → 独立训练环境 → checkpoint → 原基准仿真推理 → 新数据／新模型。G1D 基准不证明 G1 或任意机器人已闭环。

已有同机、同配置的有效验收可复用；目标只到 B 就不擅自开始批量采集、训练或实机控制。没有启动 Isaac 就标“静态／离线验证，运行验收待做”。

交付时给出修改文件、实际检查及结果、未完成运行验收、下一条可复制命令。新项目另在项目内记录 `SDG_ONBOARDING.md`，包含目标、配置映射、控制/坐标约定、验证证据及下一步，供新对话直接接手。只做诊断时给下一步建议，不修改源码。默认不提交、不推送；远端文档写入另以用户授权为准。

### 本机路径与迁移后复检

正式入口 `exts/fasim.replicator.sdg/scripts/sdg.sh configure --show` 可问诊已保存路径；使用 `configure --data-root DIR --runtime-dir DIR --lerobot-repo DIR` 保存到忽略提交的 `config/sdg.local.json`，由 `run.sh` 和 SDG CLI 共同读取。先核对当前环境变量和 `config/fa_sim.local.conf` 的旧覆盖，再修改；保存不移动数据，Isaac 需重启。无需依赖本机调试工具 `tools/sdg-local-test.sh`。

迁移后的具体数据验收和机器人能力对照见仓库 `docs/SDG_POST_MIGRATION_CHECK_20261203.md`，属于附加检查记录，不代替部署主线。原始相机/关节/物体/末端字段与 FK 指令应分别验收；不能把 task_completed 或有限数值等同于任务成功、视觉质量或策略成功率。

### 交互批次

用户希望手动操作时，优先引导正式 sdg.sh 的“机器人 → 任务 → 批次”，不要要求重复导出环境变量。任务注册仍为 configs/<robot>/tasks/<task>.yaml，motion 字段绑定项目，capture_presets 提供统一参数。批次内部按 raw/npz/lerobot 分流；批次配置是默认值，实际采集参数检查 session.json。平台不自动迁移历史散落 run；本机经过明确筛选的 G1D v2 数据已单独归档，不是新机器必需步骤。操作与离线验收边界见仓库 docs/SDG_INTERACTIVE_BATCHES.md。全部命令菜单从 argparse 定义生成，诊断、回放控制等不必另记命令；不能把入口存在写成在线测试通过。归档 NPZ 使用相对链接兼容旧会话，搬运时保留整个批次结构。

批次维护用数据工具的批量子菜单，可整批/多选处理或明确确认删除。删除不自动更新 LeRobot，原始帧已裁剪的历史数据不得重新批量 pack/trim。编号水位用于避免删除后复用。参考 docs/SDG_BATCH_MAINTENANCE.md；EE 与双足后续方案见 [后续开发](../../../docs/SDG_NEXT_DEVELOPMENT.md)，不能当作已落地修复。
