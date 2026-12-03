# 从现有场景接入新机器人任务（配置工作流）

适用于“我已经建好 W2／其他机器人的仿真任务环境，请接入编排和 SDG”。默认只做接入配置，不开发平台功能。本文与当前仓库文件共同构成任务依据，不依赖旧对话。W2 只是示例，下面的键、prim 和运控模式必须从目标资产确认。

## 1. 问诊：先读取，再补问缺项

先运行入口的只读盘点脚本，查 Git 状态、启动配置、项目 USD 引用及现有 YAML，输出下表。文件可以回答的问题不再问用户；缺少任务意图时集中询问。

| 项目 | 要确认的事实 | 未知时如何处理 |
|---|---|---|
| 目标范围 | 仿真还是实机；只编排、接 SDG、小批量或采训推 | 本流程默认仿真接入；没有授权不启动实机 |
| 场景与机器人 | project、入口 USD、机器人 key、当前 Stop/Play、根 prim、实际夹爪/手型 | 不从目录名推断资产；USD 是二进制时用该机可用的 USD 工具或 Isaac 检查 |
| 已有能力 | 是否能正常 Play、HOME、双臂/夹爪/底盘运动 | 有同配置验收则复用；未通过先做 A，不直接跑完整任务 |
| 控制链 | workspace/install、description、info、内部节点模式、命名空间、独立腿部策略 | 列明每组 command 归属，避免重复 controller manager |
| 任务意图 | 哪只手操作什么、抓取点/放置点、动作顺序、是否交接、是否允许底盘移动 | 这是需要用户说明的语义，不能靠画面编造 |
| 坐标与接口 | 动态 base、world/任务 frame、TCP/指尖、夹爪指令意义、相机/物体 prim | 实际 TF、URDF、刚体与辅助 frame 交叉检查，不复制 G1 偏移 |
| 采集目标 | 相机、分辨率、仿真采样频率、随机化、成功条件、保存根/批次 | 给出候选默认值并标明来源；成功判据不适用就先人工验收 |
| 修改范围 | 新建/修改哪几个配置与项目文件；已有他人改动 | 保留既有工作，默认不改 Python/C++、公共技能、controller 或模型 |

已有共享 profile 时扩展项目 overlay；没有 profile 时可新增共享 `robot.yaml` 配置及任务目录。缺少接口能力、固定 TCP 旋转的 SDG 表达或通用任务成功检测时，交付缺口及已完成配置，等待单独开发授权。不要伪造字段让 YAML“看起来配好了”。

## 2. 查找可复用的编排能力

这里有两种“技能”：本接入 skill 指导智能体工作；`single_arm.pick` 等是 motion-generation 执行的注册动作。不要混为一谈。

1. 在目标 lerobot 仓库及 composer 的 `.cursor/skills`、`.agents/skills` 中查是否有适用的编排编写 skill；存在则读取其 SKILL.md，服从本次配置范围。没有则直接使用下一项，不声称已调用不存在的 skill。本次归档检出中没有通用 motion-generation 智能体 skill。
2. 以 `<lerobot>/submodules/robot_action_composer/docs/ROBOT_CONFIG.md`、`TASK_CONFIG_YAML.md`、`SKILLS_REFERENCE.md` 为配置依据；内部运控与启动覆盖另读 `ROS2_STACK.md`。若文档与注册函数不一致，只读检查实现，报告差异。
3. 检查共享 `<lerobot>/examples/IsaacSim/robots/.../robot.yaml`。W2 已有 `FiveAges_W2` / `key: fiveages_w2`，但其中可能包含别的手型、外部启动和本机绝对路径，不能整份照搬或全局修改。
4. 按任务选现有动作，例如 HOME、小位移、开合夹爪、pick、place/insert、撤手。先串行分解可观测动作，确认各步后再考虑并行。WBC 的解耦/耦合、腰头和底盘锁定须核对当前 interface 的实际能力及参数；不要照抄 G1 分体模式，也不要只发未确认的 FSM 数值。

## 3. 创建项目任务包

单机器人项目可直接让 project 根成为 workspace（已有 `env/`）。多机器人共享环境时采用 Sinopec 的独立工作区：

```text
<project>/
  env/<model>/room.usda
  motion/<model>/
    robot.yaml
    env -> ../../env/<model>
    task_configs/
      home_only.yaml
      <task>.yaml
      .meta/
        ros2_stack.yaml
        objects/<object>.yaml
```

两种布局都是现有 loader 支持的结构，不额外嵌套同名 task_configs。隐藏 `.meta` 必须随项目交付；任务 YAML 只放叶子目录，`task_key` 在该机器人工作区内唯一。

项目 `robot.yaml` 使用 `extends: <实际共享robot_key>` 和 `robots_root: ${LEROBOT_ROOT}/examples/IsaacSim/robots`；extends 不允许顺便改 key。填真实 `default_env_scene`、动态 `base_link_entity_path`、目标/命令 frame 或 `ee_tip`，不要把 articulation 根当成动态基座。

内部控制器已由资产启动时，项目 `ros2_stack.motion.required: false`；无导航需求时 navigation 也为 false，同时检查任务叶子的 `.meta/ros2_stack.yaml`，防止它重新启用外部栈。场景路径用相对引用，本机 workspace/venv 路径保存在本机覆盖，不写死开发者 home。相对链接需在同事电脑保留。

任务包需要明确：

- `task_key/default_scene/scene_presets/runtime_defaults/task_queue`，按 schema 写；scene 名称取自新任务，不能固定为历史 lift/default。
- `.meta/objects`（或单任务内联 objects）：动态物体 prim、grasp frame、局部偏移、目标孔/放置点。`/get_entity_state` 读动态姿态，`/get_prim_attribute` 读局部属性，两者不可混用。
- 每段的 motion frame 与 TCP 语义。编排四元数按文档通常为 xyzw；SDG NPZ 为 wxyz，不直接搬数组。
- `home_only` 是 SDG 默认失败归位任务名。若归位会撞到夹持物，任务应选 `failure_recovery: stop`；即使有 home_only，也不意味着失败时可以无条件执行。
- 夹爪、双臂独立/耦合、底盘及身体状态的前置条件和收尾。用现有技能表达，不新增注册代码。

## 4. 静态检查，然后运行 A/B

使用已配置的编排 Python，在 source 正确 ROS workspace 后只加载配置：

```bash
# 将路径改为新建的 workspace；此检查不连接或控制机器人。
export TASK_WORKSPACE="/path/to/project/motion/model"
python - <<'PY'
import os
from pathlib import Path
from robot_action_composer.discovery.registry_loader import load_motion_entries
entries = load_motion_entries(Path(os.environ['TASK_WORKSPACE']))
assert entries, '未发现机器人任务包'
print('配置加载成功:', list(entries))
PY
```

加载成功不检查所有运行期技能参数。还需按任务实际使用的名称调用 registry.get_skill（handbook 第 7 节），核对有效 scene、所有 prim、共享 profile、隐藏覆盖与符号链接；不运行没有证实存在的 `motion-generation --dry-run` 等选项。

A：按 [integration.md](integration.md) 验收资产/运控。B：在恢复初态的场景里，先 HOME/夹爪/小移动，接着单步抓取，再跑完整任务。仿真有其他目标发送器时先停止竞争源；双足按专章由 runner 启动。保留首条异常和状态，不以调大超时/放宽精度绕过错误。

## 5. 注册 SDG，再做 C

创建 `exts/fasim.replicator.sdg/configs/<robot>/robot.yaml` 和 `tasks/<task>.yaml`；若机器人包已存在，只新增任务，避免覆盖其余项目共享参数。逐字段核对 articulation/base、DOF、夹爪、动态末端和偏移、planning URDF/TCP、相机、物体、随机化、capture_presets；细节见 [integration.md](integration.md)。

任务绑定示例（这里的路径/key 是占位说明，填写本次发现的值）：

```yaml
motion:
  workspace: environment/fa-project-usd/<series>/<project>/motion/<model>
  robot: <shared_robot_key>
  task: <motion_task_key>
  failure_recovery: stop
```

该字段是通用配置，`stop` 适合尚在调试的任务；省略时为 `home`。恢复机制并非物理成功判据。SDG task_key 和编排 task_key 可以不同，但必须显式绑定。

**成功检测边界**：当前 done_when 是竖直插管几何判据，不是任意抓放/开门/W2任务的表达式引擎。非适用任务先不配置该判据，用“采集 + 编排 + 正常停止 + 人工验收”验证数据链，并将自动成功标签列为未完成。不要配置一个假的 rack、把进程退出 0 标成任务成功，或为了满足自动流程而修改公共检测代码。若用户要求全自动成功筛选，先说明此能力缺口。

调用 `sdg.sh motion --robot ... --task ... --check` 验证绑定，再通过菜单选择机器人→任务→新建批次，检查显示的 workspace 和输出位置。按 smoke、完整采集项、一轮任务、两轮一键采集（成功检测适用时）、pack/diag 顺序验收。数据位置为 `<data-root>/<robot>/<task>/<batch>/{raw,npz,lerobot}`。FK 使用会话内模型快照；世界系基座反解是标签构造，不是 world 保持控制。

## 6. 为新对话留下交付状态

在本项目内写一份简短的 `SDG_ONBOARDING.md`（交接状态文件，不是新的平台配置），记录：

- 目标/机器人/手型、场景入口、repo 分支与 SHA、实际使用的 profile/description/info。
- 新增文件、SDG robot/task 与 workspace/motion task 的映射；场景重载或编译要求。
- frame/TCP/夹爪/底盘控制约定；相机与采集 preset；成功检测适用性。
- A/B/C 哪些实测通过、哪些只是静态检查；样本批次及每轮结果；尚未解决的缺口。
- 下一条可执行命令或菜单路径、需要的初态。没有继续做的训练/推理不写成已通过。

最后检查项目引用和 YAML 中是否混入开发者绝对路径、别的机器人 prim、旧的 task_key、缓存 URDF 路径或另起 controller 的配置。配置差异应足够让下一位智能体继续工作，不依赖本机 /tmp 文件或旧聊天记录。默认不提交/推送；有明确提交授权再按子仓→父仓记录指针。
