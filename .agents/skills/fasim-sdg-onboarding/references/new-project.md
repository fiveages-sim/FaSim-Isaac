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

1. 先读本仓库 `.agents/skills/fasim-project-motion-generation/SKILL.md`（项目级 `motion-generation` 编排、P0/P1/P2 `motion-preflight` / `motion-verify` 闭环验证与多机型避坑指南），同时检查目标 lerobot 仓库及 composer 的 `.agents/skills` 中是否有补充 skill；存在则读取其 SKILL.md，服从本次配置范围。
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
- 归位必须由编排文件定义；SDG 不因任务判定插入 home_only。预期的任务失败要在编排内完成剩余动作与收尾，连接或 TF 故障另行报告。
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

使用 grasp 子 frame 或 ee_tip 前，按[手册第 3 节](../../../../docs/SDG_HANDBOOK.md)逐项确认四个 Prim 服务只有一个提供者，并试读实际属性。`fasim.ros2.nodes` 0.1.3 默认提供进程级服务。新场景复用它，旧场景先核对 payload 和项目层。W2 已移除额外节点，Sinopec 单机 G1/G1D 在项目层断开继承节点的 `inputs:execIn`。G1D 仅设 `active = false` 曾在 Play 后仍暴露重复服务，须用实际 ROS 图验收。

关节根和末端关节可能分属不同子树。若主动夹爪被识别为空，按[手册第 13.2 节](../../../../docs/SDG_HANDBOOK.md#132-资产与控制权)核对变体宿主、末端扫描范围、生成的硬件接口和关节反馈。扫描不得跨越其他机器人，保持 articulation 根与控制器的目标路径一致。

WBC current_state/fsm_state 为 transient-local 保留消息，状态检查需匹配 QoS；节点存在不证明底盘已锁，读取 BASE_LOCKED 枚举并由 YAML 确认模式命令。

W2 当前 WBC 退出 OCS2 会恢复默认全身模式。任务在进入 OCS2 后显式设置并确认身体、底盘、双臂模式；退出回 HOLD 后的默认身体状态不能用于反推任务中模式未生效。只需初始化验收时，可复用项目 control_check YAML，经 SDG 启动器运行 HOME/模式切换并返回 HOLD，不把它的成功当作完整抓放通过。用户暂停随机化时，正式任务 randomize 留空，历史采样片段不自动合并。

Approach 残差大时，先对齐编排日志、`/fsm_state` 和控制器安全日志的时间线，检查是否先自碰撞保护退出 OCS2、后报到达超时。对于使用 `last_sent_joint_positions_` 的碰撞检查，需用冻结的 planning URDF 同时复算原始 `joint_pos_cmd` 与 `joint_pos`，仅看实测关节可能漏掉触发点。固定布局重跑可达不代表过渡路径稳定；保持保护和成功阈值，优先以项目 YAML 的安全准备姿态/过渡点分离大转腕和跨身平移，再测采集负载。W2 实例与证据见仓库 `docs/archive/w2/collection/W2_RUN051_DIAGNOSIS_20261206.md`；其关节值不是其他机型的通用参数。

固定失败布局复现可先手动 `randomize --seed ... --episode ... --data-dir ...`，再 `auto --skip-randomize`；这种方式不会自动把外部layout写入每轮会话。单独保存实际应用的manifest及来源/会话映射，并核对首帧物体和静态目标；不能事后把重采样结果冒充当时的布局记录。


双臂出现方向相反的固定偏差时，比较同一帧左右 TCP 间距与 FK，区分装配问题与世界原点平移。W2 的 M6 安装点随描述更新到 ±68 mm。核对初始变换和固定关节锚点是否同步，详见[回归记录](../../../../docs/archive/SDG_REGRESSION_20261217.md)。

### 场景摆位与控制器世界原点

移动/旋转机器人资产后，必须同时比较 USD 刚体实测世界位姿、控制器 current_pose 及 TF world/odom；同叫 world 不代表同一个原点。W2 前移50 mm后发现固定50 mm差，项目通过无物理属性的 `motion_world_origin` 表达控制器 odom 原点，编排 runtime 的 base_link_entity_path 指向这个固定参考、frame_id=odom，再由 motion_frame_id=world 走已有 TF。真实机器人 base_prim/articulation 仍指向物理 base_link。参考应从实测/控制器初始化语义推导，不可把动态底座的某次采样随意当固定原点。世界偏移不要写成 object_position_offset（该字段是物体局部系，会随物体转动）。细节及适用边界见仓库 `docs/sdg/SDG_RANDOMIZATION_V2.md` 的前移修正记录。

### 桌面双臂任务：回位、模式及多目标复用

- WBC 的 `ARM_DISABLE` 锁的是关节，不是世界系末端；腰运动会带着闲置手臂走。启用还要等待新策略连续性门控，不用关闭 `require_confirmed` 来绕过。固定桌面可验证 `BODY_LOCK` + 双臂独立且保持启用；同时验证接近、落桌、撤离各高度的可达性，不能只测接触点。`BODY_RELATIVE` 不锁 yaw。
- `HOME_JOINT_OFF` 可通过现有 mode skill 关闭向 HOME 的软回拉；它与 FSM HOME 是两件事。模式在进入 OCS2 后确认。HOME 状态确认不代表插值完成；预设 HOME 未必避开本项目的桌面和道具。当前 WBC 每次进入 HOME 先选 home_1，预设只在初始化读取；先核对现有预设的 FK 和过渡路径。可在项目用 `joint.movej_to_config` 分段设置工作腰姿和高位待机，不修改共享 HOME。已有低位接触/失败状态先安全撤离或恢复场景，不能盲目运行初始化路径。
- 当前 composer 在 `single_arm.place` 后会把解析出的 `object_prim_path` 留在上下文。连续放到不同 `object_key` 时，每个放置块显式写 `object_prim_path: ""`（并可写 `place_position: null`），或明确给本段目标 prim，防止旧路径优先于新 key。检查两条 `[Place] target ...` 日志是否分别命中正确对象，再查最终物体，而不是只验 YAML/退出码。此为现有版本的配置规避，不是公共代码已修复。
- 回位检查覆盖完整夹爪/pad包络，不能只看TCP或上臂规划碰撞模型。W2同时回位曾出现pad交叉，项目用右臂先回、左臂后回避开；只有确认路径间距才并行动作。
- 按手型覆盖共享 profile 的 `gripper_action_wait`，结合真实夹持验证。`pose_tol_ori` 在当前 executor 是 `1-|quat dot|`，不是弧度（0.05 约 36.4°）；缩短等待前核对收敛误差、接触和最终落点。阶段超时可能只告警后继续，首次联调应分段或由独立监测中止，不能把超时后的松爪视作成功。
- Isaac 6.2 的 GetEntityState 会构造 experimental RigidPrim，并为缺失的刚体补写 PhysxRigidBodyAPI。W2 实测在 Play 中首次查询 base_link 后出现 shape resync / tensor view invalidated。监测优先订阅现有 joint/EE/odom 话题；需要查询的刚体可在项目层 **Play 前**预写 schema（W2 的 base、双 RG75/gripper_base 和 parcel）。若 clock/FSM 正常但实际关节不动，先查 Kit 日志，不继续调轨迹。离线 USD 的插件未注册时 GetAppliedSchemas 可能不显示 PhysX schema，另查原始 apiSchemas metadata，并以 Kit 实测为准。

## 5. 注册 SDG，再做 C

创建 `exts/fasim.replicator.sdg/configs/<robot>/robot.yaml` 和 `tasks/<task>.yaml`；若机器人包已存在，只新增任务，避免覆盖其余项目共享参数。逐字段核对 articulation/base、DOF、夹爪、动态末端和偏移、planning URDF/TCP、相机、物体、随机化、capture_presets；细节见 [integration.md](integration.md)。

任务绑定示例（这里的路径/key 是占位说明，填写本次发现的值）：

```yaml
motion:
  workspace: environment/fa-project-usd/<series>/<project>/motion/<model>
  robot: <shared_robot_key>
  task: <motion_task_key>
```

这些字段是通用任务绑定配置。SDG task_key 和编排 task_key 可以不同，但必须显式绑定；HOME 与任务失败后的动作由编排定义，不再使用旧的 failure_recovery 配置。

**成功检测边界**：默认 done_when 保留原竖直插管几何判据；有序提起/放置/释放可选 `type: placement_sequence`，先读仓库 `docs/sdg/SDG_PLACEMENT_COMPLETION.md`。逐任务定义参考、容差、连续帧与实际夹爪/工具字段，录制随机化后的静态目标。中间阶段按顺序锁存，最终只看末尾连续帧；用“缺中间阶段、夹持悬空、最终掉落、缺字段”等负例验证。它不是任意抓放/开门的表达式引擎；超出能力时先报告缺口，不配置假 rack 或把进程退出0当成功。

### 可移动视觉目标区

2026-12-04 新增 opt-in 随机化 v2（开发验证版）：新任务需要同时移动自由刚体与普通 Xform 时，先读仓库 `docs/sdg/SDG_RANDOMIZATION_V2.md`，用项目独立 YAML + 独立 data-dir 做 snapshot → preview → apply → restore-baseline；严格区分已实现字段与原设计提案。支持受限 selector、矩形区域、显式 footprint 和确定性 seed/episode；无 IK/碰撞约束。G1/G1D 不自动迁移；用户未要求启用或随机布局动作尚未通过时，正式 task.randomize 保持原值。不得把纯视觉标记交给 RigidPrim 试读或运行时补 physics schema。

布局测试与动作测试分开：每轮先确认底座世界姿态、夹爪已释放且远离待移动物体。编排超时或底盘偏转后先重载/确认恢复，恢复检查失败就停止该轮，不因包装脚本退出而继续。W2 曾发现远端超时及偏转，前移并修正坐标原点后两个失败样本已通过，仍需明确记录成功和失败 seed；布局读回成功不等于动作可达。可依用户要求先通过项目机器人摆位调整工作空间，再按相同 seed 复测，不默默放宽容差。位移/偏航与倾倒均需监测。


桌面白框等标记可做成共享资产的独立 Xform，内部带放置参考 frame；项目只引用并摆放，避免把线烘焙进桌面纹理。当前 `randomize.objects[].axes` 是相对初始快照的对称平移半范围，单位米；每轮恢复后再偏移。目标框与物体各配一项即可独立随机化，不需要碰撞或刚体属性。编排放置目标要动态查询对应对象及子 frame，不能仍使用固定世界坐标。先检查桌面边界、物体半尺寸和区域间隔，再在线检查可达性。

随机化、编排查询与数采回放是不同通路：`randomize.py` 有非刚体 Xform 回退，但当前 `scripts/live_capture.py` 对 `tracked_prims` 创建 `RigidPrim`。纯视觉标记不能仅靠列进 `tracked_prims` 就宣称姿态录制及回放已支持；它在 RGB 中可见也不证明离线重新渲染时能还原位置。v2 的 layout manifest 已可记录静态框；回合内不动的普通 Xform 另用 `static_prims` 在 arm 时快照并写入每帧 object 字段及 session。它不追踪回合内移动参考，回放/重渲染消费仍待开发；将此项列为待验证/待开发，不能为绕过接口默认给标记添加会受重力影响的刚体。离线 USD 验证不替代 PhysX、ROS 和相机实测。

W2 桌面接力案例及当前边界见 [W2 接入记录](../../../../docs/archive/w2/collection/W2_SDG_ONBOARDING_20261204.md)。注意 USD 的 Chassis/Pad 选择与 description xacro 默认值分别核对；`Pad=type1` 不自动证明运控 TCP 或碰撞包络匹配。项目 HOME 冒烟任务不能冒充完整任务注册到 SDG。

调用 `sdg.sh motion --robot ... --task ... --check` 验证绑定，再通过菜单选择机器人→任务→新建批次，检查显示的 workspace 和输出位置。按 smoke、完整采集项、一轮任务、两轮一键采集（成功检测适用时）、pack/diag 顺序验收。数据位置为 `<data-root>/<robot>/<task>/<batch>/{raw,npz,lerobot}`。FK 使用会话内模型快照；世界系基座反解是标签构造，不是 world 保持控制。

## 6. 为新对话留下交付状态

在本项目内写一份简短的 `SDG_ONBOARDING.md`（交接状态文件，不是新的平台配置），记录：

- 目标/机器人/手型、场景入口、repo 分支与 SHA、实际使用的 profile/description/info。
- 新增文件、SDG robot/task 与 workspace/motion task 的映射；场景重载或编译要求。
- frame/TCP/夹爪/底盘控制约定；相机与采集 preset；成功检测适用性。
- A/B/C 哪些实测通过、哪些只是静态检查；样本批次及每轮结果；尚未解决的缺口。
- 下一条可执行命令或菜单路径、需要的初态。没有继续做的训练/推理不写成已通过。

最后检查项目引用和 YAML 中是否混入开发者绝对路径、别的机器人 prim、旧的 task_key、缓存 URDF 路径或另起 controller 的配置。配置差异应足够让下一位智能体继续工作，不依赖本机 /tmp 文件或旧聊天记录。默认不提交/推送；有明确提交授权再按子仓→父仓记录指针。
