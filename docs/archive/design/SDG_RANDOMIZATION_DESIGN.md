# SDG 通用随机化设计提案

2026-12-04，基于 W2 桌面接力需求与 randomize/live_capture 实现检查。**本文保留完整设计方向，以下 entities/rules 示例不是可执行配置。** 基线提交后已开发 opt-in v2 的部分能力，准确 schema、命令、测试及未完成项见 [v2 实现说明](../../sdg/SDG_RANDOMIZATION_V2.md)。W2 实验配置为项目内 `sdg/randomization_v2.yaml`，正式任务 randomize 仍关闭；G1/G1D 继续 v1。

## 核心划分：对象、区域、采样、执行、记录

不要继续为“试管、方块、交接框”增加机型/任务分支。任务 YAML 声明对象和关系，通用采样器产生一份完整布局；运行适配器应用布局，记录器保存实际结果，编排只读最终对象/frame。

1. **对象注册**：稳定 ID、prim、物理类型、参考 frame、形状/接触面/抓取参考点。动态刚体、kinematic、普通 Xform、articulation 分开适配，不能只用 RigidPrim。物体外形可由资产元数据或包围盒提供，允许显式覆盖碰撞外形。
2. **区域定义**：区域几何和参考坐标系，初版 rectangle/box，后续 circle/polygon/mesh surface。区域与视觉标记解耦，标记只是显示方式；50 mm 目标框可以在 60 mm 宽的中心采样窗口内移动。
3. **采样器**：初版 fixed、uniform translation、uniform yaw、choice；后续截断正态、分层/网格采样。平移、角度单位明确，配置区分绝对值与相对基准增量。不允许执行任意 Python 表达式。
4. **关系与约束**：on_surface、inside_region、relative_to、min_distance、no_overlap。先采参考区域，再放置依赖对象，按 DAG 排序并检查循环。抓放可达性是可插拔验证器，不能靠桌面边界检查假装已验证 IK。
5. **后端执行与记录**：独立负责读取可信状态、批量设置、清零速度、步进 settle、读回验证和布局 manifest。采样算法不直接调用 ROS/PhysX/USD。

## W2 如何表达

推荐声明意图如下；这是语义示例，不是当前能加载的 YAML：

```yaml
schema_version: 2
randomization:
  seed: 20261204
  entities:
    parcel: {prim: /World/room/scene/parcel, kind: rigid_body}
    middle: {prim: /World/room/scene/handover_zone, kind: xform}
    left: {prim: /World/room/scene/destination_zone, kind: xform}
  regions:
    source:
      frame: /World/room/scene/source_zone/placement_center
      shape: rectangle
      size: [0.22, 0.22]
  rules:
    - id: middle_position
      entity: middle
      distribution: {type: uniform_offset, frame: initial, xy_half_range: [0.03, 0.03]}
    - id: left_position
      entity: left
      distribution: {type: uniform_offset, frame: initial, xy_half_range: [0.03, 0.03]}
    - id: parcel_position
      entity: parcel
      distribution: {type: uniform_in_region, region: source, fit: whole_footprint}
      support: {surface: table_top, align_frame: bottom_center}
  execution:
    max_attempts: 64
    on_exhausted: reject_episode
```

关键区别：右侧 220 mm 框是**物体完整投影允许出现的区域**。50 mm、无旋转方块的中心范围由此计算为 ±85 mm，不能把中心也采到 ±110 mm。若增加 yaw，须按旋转后的投影收缩可用域，不能继续只减 25 mm。中间/左侧框内部 50 mm 是**放置目标尺寸**，各自 ±30 mm 才是其**位置随机化范围**；两种尺寸独立。

首版只随机 XY、固定 yaw。允许绕 Z 随机时，目标姿态、抓取朝向和成功检测需一起更新，不能只移动资产。

## 一轮随机化必须是可回滚的事务

流程：`preflight → restore baseline → sample full layout → validate → apply → settle → readback → commit manifest → capture`。

- baseline 绑定场景/资产版本与启动初态。不能在上一轮任务末尾、物体仍在夹爪里时重新建立基准；任务结束后的随机化只从原始基准恢复。
- 应先完成本轮全部采样和约束求解，再统一写入；不能出现一半对象已挪动、一半对象失败仍继续采集。
- 对动态刚体优先使用当前物理后端的可信状态 API；普通 Xform 使用 USD 世界/局部变换。不同后端必须有显式能力清单，不把 stale authored USD 当实时刚体位置。
- 明确 parent-local/world 变换与四元数约定；支持对象组共同平移/旋转，保留局部关系。`on_surface` 按 bottom_frame 几何落位，不沿用试管历史快照偏移的隐含语义。
- 更新前进入已有的回合边界/暂停机制，避免运控正在接触物体时瞬移；运行在 Kit 安全线程/调度点。应用后清速度、推进固定仿真步数，检查穿透、越界、过大漂移和稳定性，再允许采集。这里的暂停是设计中的接口，不是本次已实现功能。
- 单个写入或读回失败均要返回 per-entity 错误；恢复到本轮前状态并拒收该回合。最多尝试 N 次，不能无限循环、悄悄缩小范围或把失败 seed 改掉重跑后不记原因。
- 超时、无法查询、约束无解、物理不稳定要区分错误类型。用户可选择“跳过回合”或“停止批次”，不与任务执行成功判据混在一起。

## 可复现与回放

`seed + episode_index + stable_rule_id` 派生独立 RNG 流，不使用 Python 的进程随机 hash。新增一条灯光规则，不应改变已有方块的位置样本。

每个回合保存 `layout.json`：schema/采样器版本、seed/子流、场景与配置哈希、对象及 frame ID、基准位姿、采样目标、settle 后实测位姿、约束检查、重试次数/拒绝原因、物理引擎、时间与步骤参数。**seed 不能代替最终布局**，不同引擎/版本的物理 settle 未必逐位可复现。

- 回合中不动的目标白框：每回合保存一次最终 Xform 并在回放/重新渲染开始前恢复，无需每帧用 RigidPrim 轮询。
- 任务中运动的方块：继续记录逐帧动态刚体轨迹。
- 若后续引入移动传送带标记等时变非刚体，新增 Xform 轨迹通道；与回合静态布局区分。
- RGB 原始帧、离线重渲染、ROS 推理 reset 必须消费同一份已提交布局，不能各自重新抽随机数。
- episode ID/布局哈希贯穿 raw、NPZ、LeRobot 元数据；训练验证按 seed/空间位置划分，留出未见区域组合，避免只随机切分相邻布局夸大泛化。

## 与编排、成功判据分离

编排从当前对象和目标 frame 获取位置。随机化模块负责“初始布局合法”，不负责“机器人做成了任务”。接力完成判据应由独立任务评估器检查右手取起、中央落桌释放、左手重新取起、左框落桌释放，以及末尾稳定状态。只看终点位置不能证明双臂都参与。

5 cm 框与方块等大时，严格几何完全包含等价于几乎零位置/角度误差；视觉框保持 5 cm，评估另定义可测的中心误差、偏航误差（立方体绕 Z 按 90° 对称）、支撑高度、速度、释放状态和连续稳定时间。例如先讨论中心 3 mm / yaw 3°，再按实际控制精度和任务要求确认，不能偷偷放大目标框当作成功。

现有编排的阶段到位超时可能只报警后继续；YAML 的 3 mm 到位容差不是自动成功标签，也不是超时即停止的保证。该执行行为和任务评估必须分别呈现。

## 分阶段落地建议

1. **先打通最小通用闭环**：rigid/Xform 两种适配器、rectangle + uniform XY、whole_footprint、表面落位、确定性子流、事务及 layout manifest、静态标记回放。以 W2 和 Sinopec 同时回归。
2. **再扩展关系与分布**：yaw、组变换、relative_to、距离/碰撞约束、有界拒绝采样、可选可达性验证。
3. **再做域随机化**：材质、灯光、相机、物理参数独立插件及能力声明；保持布局采样器稳定，不在首版引入任意关节随机化。

兼容现有 `randomize.axes/follow/place_on`：先保留旧执行路径并显式标 schema v1；提供转换/预览工具并验证相同 seed 的旧语义。尤其现有 place_on 有“初始快照相对偏移”行为，不能静默改成几何对齐。新 schema 经双任务回归后再考虑迁移。

验收重点：旋转父级下的坐标正确性；大物体/带 yaw 不越界；依赖顺序与无解上限；故障后回滚；重复 seed 布局一致；新增规则不扰动已有 RNG；Xform 目标区在保存/回放后位置相同；动态物体 settle 读回有效；旧 Sinopec 行为保持。离线采样验证与在线 PhysX/ROS/渲染验收分别记录。
