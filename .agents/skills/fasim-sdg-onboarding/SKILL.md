---
name: fasim-sdg-onboarding
description: 在 FaSim-Isaac 中部署 SDG、把已有仿真项目绑定到采集任务、验收内置运控与编排启动、配置随机化和成功判据、质检与导出 LeRobot 数据或排查采训推。新建 motion-generation 项目和 Judge 验证由 fasim-project-motion-generation 负责。
---

# SDG 接入与交接

先确认用户要部署插件、接入项目、验证编排、采集、训练还是评测策略。按已有环境和本次目标选读[现行手册](../../../docs/SDG_HANDBOOK.md)与下列参考页。已有结论可复用，缺少任务语义时再询问机型、目标、底盘参与方式和成功条件。

## 先分清接入范围

- 需要新建项目、编写动作或验证抓放时，先用[项目编排 Skill](../fasim-project-motion-generation/SKILL.md)。交接项目根、机器人键、任务键、场景、物体和各阶段报告。内部节点未就绪时查[运控启动 Skill](../fasim-ros2-control-launch/SKILL.md)。
- 需要 SDG 时，按[手册第 7 节](../../../docs/SDG_HANDBOOK.md#7-motion-generation-接入接口物体和流程)区分项目布局。新项目的 `motion.workspace` 直接指向项目根。按 `env/<Brand>/robot.yaml` 的 `key` 选择机器人，再核对 `task_configs/<robot_key>/` 下的任务或任务链。确认编排虚拟环境实际加载了支持自包含项目的 composer。
- W2 接力、G1D 试管使用项目根和 `env/<机型>/default.usda`。`motion/W2`、`motion/G1D` 只用于对照历史动作。G1 保留 `motion/G1` 与 `env/G1/room.usda`。先读项目 `SDG_ONBOARDING.md` 和 SDG 的 `scene_usda`，避免从旧快照或上次打开的场景推断入口。

## 盘点与安装

从 FaSim 根目录执行，按实际位置替换路径。盘点脚本只读文件和 Git 状态，不加载 ROS 或启动仿真。

```bash
python3 .agents/skills/fasim-sdg-onboarding/scripts/inspect_env.py \
  --fasim "$PWD" --lerobot "$HOME/lerobot_ros2" \
  --ros-ws "$HOME/ros2_ws" --isaacsim "${ISAACSIM_DIR:-$HOME/isaacsim}"
./init.sh --check-sdg
```

- 新机按本分支及编排侧 `feature/judge` 部署，先核对[子模块与命令版本](../../../docs/SDG_HANDBOOK.md#23-lerobot_ros2-编排环境)。按[手册第 1 节](../../../docs/SDG_HANDBOOK.md#1-拉取仓库并核对分支)检出锁定的资产提交，W2 另查 robots 内的 Gen2。跳过 FaSim 菜单 1、2 和 `--update`。
- 已有工作区先查实际分支、SHA、未提交内容及本机覆盖。保留开发分支和本地改动，按需补齐依赖。
- 需要补装插件时使用 `./init.sh --install-sdg`，然后重启 Isaac。该命令同时安装舵轮、内置 ROS2 Control 和 SDG 扩展。菜单 5 还更改启动环境与脚本授权，按实际需要选用。
- 正式入口为 `exts/fasim.replicator.sdg/scripts/sdg.sh`。先查 `configure --show`，核对同一数据根、runtime 目录和编排仓库。静态检查不能证明扩展在线，启动后用 `doctor` 核对 socket。

## 按缺口读资料

| 当前缺口 | 只读相关材料 |
|---|---|
| 分支／依赖／启动配置不清楚 | [环境检查](references/environment.md) |
| 新项目已确定场景和动作，需要注册采集与验收 | [配置接入工作流](references/new-project.md)，再按缺口读 integration |
| 同事运控已完成，尚未接内部节点、SDG 或编排 | [接入与验收 A—C](references/integration.md) |
| 环境已配好，需要日常菜单操作／批次管理 | [交互操作交接](references/interactive.md) |
| 批量采集、数据转换、ACT 或在线推理 | [采训推与快速验证](references/training-inference.md) |
| 主线之外的误判、历史故障、数据工具或本机包装脚本 | [调试补充](references/troubleshooting.md) |
| 双足腿部策略、控制权、站立与编排干扰 | [双足人形](references/humanoid.md) |

## 按目标验收

1. **资产与控制权**。用 `run.sh` 选择 Newton 入口与 `newton-physx`，确认切到 PhysX 后再加载场景。G1 先接站立策略，G1D 和 W2 直接 Play。`ROS=fiveages` 对应内部控制器，避免重复启动外部 controller manager。核对控制器、TF、相机、TCP 和夹爪。描述包更新后核对 USD 与 planning URDF 的安装点。
2. **编排与绑定**。按布局核对 SDG 任务的 `motion` 映射。运行 `motion --check --robot <robot> --task <task>`，检查最终场景预设和工作区后再测动作。保留 `--no-reset --no-ensure-ros2-stack`。新项目分别记录 P0/P1、P2 和 Judge 各阶段结果，检查报告是否缺项。不可用的工具或未覆盖的步骤记为未验证。自包含项目可参考[Siemens 叶片单轮接入](../../../docs/SDG_HANDBOOK.md#73-绑定到-sdg)。启用 `motion.require_judge` 后，对照当轮报告、`done_when` 和自动采集的 `task_success`。
3. **采集**。使用独立批次，先核对布局与物体初态，再测试完整采集。新任务按需要使用[随机化 v2](../../../docs/sdg/SDG_RANDOMIZATION_V2.md)。活动物体使用 `tracked_prims`，回合内固定的白框用 `static_prims`。区分退出码、[任务成功](../../../docs/sdg/SDG_PLACEMENT_COMPLETION.md)和数据质量。检查三路或实际配置的相机、关节、时间戳、末端和物体。复测失败布局时保持原阈值和采样目标。
4. **导出与策略**。先区分实测关节、驱动目标 FK 和控制器上游 EE 参考，再核对[导出契约](../../../docs/sdg/SDG_EXPORT_CONTRACT.md)的夹爪端点、坐标变换和四元数。编排用 `.venv`，训练和导出用 `.venv-train`。分开报告离线验证、在线通信与实际任务成功。W2 有旧装配的 110 回合训练记录，完整策略仍未通过验收。

## 交付

新场景优先复用已有动作和项目配置。当前接口无法表达需求时，说明缺口和影响范围。按授权范围操作，用户只要预检时不要启动运动或采集。记录已查版本、改动、实际验证、未验证项和下一条可执行命令。新项目在资产目录维护 `SDG_ONBOARDING.md`，历史案例查[归档索引](../../../docs/archive/README.md)。
