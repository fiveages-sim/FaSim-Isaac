---
name: fasim-rg75-pad-convert
description: >-
  Convert or mount Jodell RG75 finger pads onto robots/grippers/Jodell/RG75 Pad
  variants (grouped under support=None|normal|extended). Tracks: A
  Asset-Transformer bake; B thin tip-USDC mount (rotation OK); C simplified
  Cube/convex-Mesh colliders (C1 human dual-USDC; C2 USDA analytic def Cube /
  inline convex Mesh with visual-only mirror & latch/groove preservation). Use
  for heavy_carry, heavy_type2..9, hook_type, flat_type1..2, type1..2,
  load_type1..5, detector_type1, scanner sensors. ALWAYS run the interactive
  intake dialogue before editing; stay inside RG75 Pad/Sensor payloads unless
  user says otherwise.
---

# FaSim RG75 Pad Convert

把夹指 tip（及可选底座 Sensor）按所属**夹指支架（`support`）分组**接到
`robots/grippers/Jodell/RG75/` 的 **`support` / `Pad` / `Sensors` variant**。

**验收：PhysX（主路径）。** 不负责 Newton/MJWarp tip 调参。

---

## 0. 交互式问诊（先问再改）

采用**「预检预填 → 分 2 轮渐进点选 → 确认门禁」**机制，不要把 9 项静态大表一次性甩给用户：

- **预检预填**：先从用户首句提取已知信息（Pad 名称、源文件路径、是否重做已有 Pad / 带 Sensor）；若用户给了源路径，先**只读**探查资产形态（整爪 USDA 还是单/双 `.usdc`、是否含 `/root/collision/Cube*`）。已确定的项直接跳过，不重复问。
- **优先点选组件**：使用内置交互问答工具（Antigravity `ask_question` / Cursor `AskQuestion`），推荐项置顶并标 `(Recommended)`，自定义项交给工具自带 `Other` 输入。若当前环境无交互问答工具，退化为同结构的 2 轮精简文本追问。
- **快车道**：若用户首句已给齐全部核心决策，直接跳过多余轮次进入**确认门禁**。

### Round 1：夹指支架、输入形态与修改边界（跳过已知项）

| 决策项 | 交互类型 | 选项（首项按预检结果标 `(Recommended)`） |
|---|---|---|
| **夹指支架（`support`）** | 单选 | `normal：原厂标准短支架（登记到 _RG75Pads_normal；例 heavy_type2..8 / load_type2..5 / flat_type1..2）` · `extended：加长三孔支架（登记到 _RG75Pads_extended，Pad 内联 elongated 支架；例 heavy_type9 / hook_type）` · `None：无支架 / 隐藏原厂支架或整爪自含（登记到 _RG75Pads_None；例 heavy_carry / load_type1 / type1）` · `新增全新支架规格（需授权改 payloads/Support/ 并新增 _RG75Pads_<name> 分组）` |
| **输入形态 / Track** | 单选 | `C2：单/双 tip 资产 + USDA 解析 def Cube / 内联凸包 Mesh 简化碰撞（保留卡扣/凹槽，忽略细波纹）` · `A：Asset Transformer 整爪 USDA（左/右或单侧 bake）` · `B：现成 tip .usdc（靠旋转对齐左右指）` · `C1：已含 /root/collision/Cube* 的两份镜像 tip .usdc` |
| **运动学与左右臂差异** | 单选 | `type1-like 双指随动，左右机器人臂 CAD 相同（不改 Side）` · `heavy-like 一 tip 固定 gripper_base + 一 tip 在 finger，左右臂 CAD 相同（不改 Side）` · `左右机器人臂 tip CAD 不同（需要 nested arm，同步授权改 Side sticky）` |
| **底座 Sensor 与授权范围** | 单选 | `无 Sensor；仅动 Pad/ + RG75.usda 对应 _RG75Pads_* 分组追加（不动 Side / Physics / Support / 父机）` · `有配套 gripper_base Sensor；动 Pad/ 与 Sensor/ + 入口追加` · `授权额外修改（Side / Physics/mujoco / payloads/Support/ / 专用闭合限位 closure）` |

### Round 2：按 Round 1 动态裁剪补问（仅问未定项）

| 决策项 | 触发条件 | 交互类型与选项 |
|---|---|---|
| **Pad 用途名** | 首句未指定 | 单选给出 2–3 个基于源文件名推导的 `snake_case` 候选（文件夹 = 入口 `.usda` = `Pad=` 同名，如 `heavy_type9` / `load_type5`），自定义填 `Other` |
| **碰撞策略** | **仅 Track A/B 或需覆盖时问**（选 C2 自动锁定 `USDA 解析 def Cube / 内联凸包 Mesh`；选 C1 自动锁定 `源 usdc 人工 Cube`） | 单选：`tip mesh convexDecomposition（或源 usdc 已带）` · `升级为 C2 解析 def Cube / 内联凸包 Mesh（严格正缩放，保留卡扣凹槽）` · `人工 Cube（GUI boundingCube / convexHull）` · `暂无 / 后补` |
| **Mount TF 来源** | 首句未指定 | 单选：`对齐某现有 PhysX 版` · `按所选支架螺孔定位（如 extended 三孔 / 第一孔）` · `已有参考路径或数值` · `一起估` |
| **验收目标** | 未明确时 | 多选：`PhysX 开合` · `support × Pad 组合自检` · `左右臂外观` · `scanner↔pad 相对位姿`（有 Sensor 时推荐） · `ROS2 运控` |
| **条件补充** | 仅在触发对应分支时追问 | 补齐：`Sensors 名` 与 `TF 来源`、参考版本/数值、左右臂不同时的运动学类型（`type1-like` / `heavy-like`）、新增支架 `.usdc` 路径，或明确授权修改的文件清单（`Side/*.usda` / `Physics/mujoco.usda` / `Support/` / `closure.usda` 闭合限位） |

### 确认门禁（写文件前必经）

汇总复述：**`support = ?`（登记至 `_RG75Pads_?`）；`Track = ?`；Pad/Sensor 名称；将新建/修改的具体路径；`RG75.usda` 仅追加哪些条目；确认不动 Side / Physics / Support / 父机（或列出已获授权的例外）**。通过交互单选（`(Recommended) 确认，开始执行` / `调整部分选项`）或用户明确确认后，再修改任何文件。

---

## 1. Tracks（三选一）

| Track | 输入 | Golden | Side / Physics |
|-------|------|--------|----------------|
| **A — bake** | Transformer 整爪 | `load_type1/` | **默认不改**；heavy 式要 Side 时须用户明确授权 |
| **B — USDC 薄挂载** | tip usdc + 旋转可对齐 | `type1/`、`detector_type1/` | 不改 |
| **C1 — GUI 简化碰撞 USDC** | 双 Cube tip usdc | `load_type2/` | 不改 |
| **C2 — USDA 解析 `def Cube` / 内联凸包 `def Mesh`** | 单/双 tip + `collision_boxes` | `load_type4..5/`、`flat_type1..2/`、`heavy_carry/`、`heavy_type2..9/`、`hook_type/` | 改已有重做时须清 `mujoco.usda` 旧 mesh overs |

细则：[track-a-bake.md](track-a-bake.md) · [track-b-usdc-mount.md](track-b-usdc-mount.md) · [track-c-simplified-collision.md](track-c-simplified-collision.md)

**选轨**

```
Transformer 整爪且保留 mesh 碰撞？ ──是──► A
tip usdc 已有人工 Cube 碰撞？ ──是──► C1
单 usdc 需镜像，或重做高质量解析 Cube 碰撞？ ──是──► C2（视觉子节点 scale=-1 + 碰撞 OFF + 正缩放 def Cube）
tip usdc 且旋转可对齐？ ──是──► B
```

**禁止：** 含碰撞体的 mount / 碰撞容器 `scale=-1`（纯视觉无碰撞子节点镜像用于 C2）；AI `pad_mirror` 主路径；未授权改 Side 却按 side 互换 tip。

---

## 2. 修改边界（极重要）

操作范围：**仅** `robots/grippers/Jodell/RG75/`。  
本 skill **与 M6 / W2 本体无关**——不要去改机械臂/人形机仓库或 EE 挂载来「顺便修 Pad」。

### 默认允许（除非用户另行指定）

| 允许 | 说明 |
|------|------|
| **新建** `payloads/Pad/<purpose>/` | tip 装载 payload（usda/usdc/geometries…） |
| **新建** `payloads/Sensor/<name>/` | 仅当问诊确认有配套 sensor |
| **`RG75.usda` 仅追加**对应 `_RG75Pads_<support>` 的 `Pad=` / `Sensors=` 项 | 单次分组登记；见下「支架分组与默认状态」 |

### 默认禁止（须用户明确点名才可动）

| 禁止 | |
|------|--|
| `payloads/Side/*.usda` | 含 sticky |
| `payloads/Physics/**` | 含 mujoco overs |
| `payloads/Support/**` | 支架基线层（仅新增全新支架规格且获授权时可动） |
| `payloads/Flange/**`、关节/执行器层、已有 Pad/Sensor 目录的**改写** | |
| `RG75/` **以外**任何路径 | 含 W2、M6、fa-project-usd 场景（除非用户指定只当 TF 参考只读） |
| 改已有其他 Pad 的文件或行为 | 新 Pad 不得影响已有 Pad 或 `_RG75HookClosure` 限位 |

### 入口文件支架分组与默认状态（硬约束）

- `RG75.usda` 的 `variantSets` 顺序为  
  `prepend variantSets = ["Physics", "flange", "side", "support", "Pad", "Sensors"]`（加 `append variantSets = "Robot"`），不得重排。
- **按支架单次登记**：根 `RG75` 的 `variantSet "Pad"` **只保留 `"none" {}`**；每个新 Pad 只追加一次到所属分组 class（Property 命令按 class 名读分组）：
  - `class "_RG75Pads_None"`：`support=None`（无支架 / 整爪自含）
  - `class "_RG75Pads_normal"`：`support=normal`（原厂标准短支架 `mesh_2`）
  - `class "_RG75Pads_extended"`：`support=extended`（加长三孔支架 `payloads/Support/finger_support.usdc`）
- **`extended` 支架自包含规则**：`Support/extended.usda` 仅在 `support=extended` 且 `Pad=none` 时生效；归属 `_RG75Pads_extended` 的 Pad **必须在自身 `<purpose>.usda` 内同步写入 `elongated` 支架覆写**（隐藏并关碰 `mesh_2`，挂 `def "elongated"` 指向 `@../../Support/finger_support.usdc@` 及 `Post`/`Foot` `collision_boxes`），确保 `support=extended` 与 `support=all` 表现一致。
- **禁止**把 `Pad=<新名>` / `Sensors=<新名>` 写成默认选中；保持 `Pad=none`、`Sensors=none`、`Physics=physx`、`side=default`、`flange=none`（`support` 沿用继承默认 `"all"`）。
- 校验只用 **session layer**，勿把选择存进金色 `RG75.usda`。

### 其它硬禁

- 改 RG75↔TCP / 根朝向「救」某一 Pad  
- 含碰撞体的 mount / `collision_boxes` 负 `scale`（允许纯视觉无碰撞子节点用 `scale=(-1,1,1)` 镜像）  
- 视觉 mesh 与 Cube 双开碰撞  
- 本流程 chase Newton tip  

---

## 3. 命名

| 规则 | 例 |
|------|-----|
| 用途名 snake_case | `load_type2` |
| `Pad/<name>/` + `<name>.usda` + `Pad=<name>` 同名 | |
| 旧工程名只写 doc | `ptc` → `load_type1` |
| 已上线名不改 | `type1`、`heavy_carry` |

---

## 4. 标准工作流

```
1. 交互式问诊（§0）→ 预检预填 + 2 轮点选定 support 支架 / Track / Sensor / 授权范围 + 确认门禁
2. 只读 Golden + RG75.usda 分组登记写法（重做已有 Pad 碰撞时先导出改前视觉顶点与 `pad_tcp` 基线 `.npz`）
3. 新建或更新 payloads/Pad/<purpose>/（+ 可选 Sensor/；仅保留 1 个入口 `.usda` + tip `.usdc`，不放预览/脚本）
4. 写支架覆写 + mount / `collision_boxes`：按所选 `support` 处理 `finger_support`（`normal` 设 `inherited`；`None` 隐藏关碰；`extended` 内联 `elongated` 支架与 `Post`/`Foot` 碰撞）；simulationOwner 清空；碰撞体局部 `scale` 严格为正；保留卡扣与凹槽
5. RG75.usda 仅向对应 `_RG75Pads_<support>` class 追加 `Pad=`（+ 可选 `Sensors=`）；不改根 `variantSet "Pad"` 与默认选中
6. 若用户授权且需要 → 再改 Side / `instances.usda` / `Physics/mujoco.usda` / `Support/` / 专用闭合限位 `closure.usda`（否则跳过）
7. `pxr` 全组合基线核验（含 `support={对应组, all} × side × Physics`）+ 真实 2D 截平面 1 mm 局部放大图复核 + PhysX 验收；确认其它 Pad 未被动
8. 删临时整爪目录与本地检查/预览脚本（若在 RG75 树内临时建过）
```

`finger_support` 按 `support` 分组统一处理：`normal` 设 `inherited`；`None` 设 `invisible` 并关 `mesh_2` 碰撞；`extended` 设 `instanceable = false`、隐藏关碰 `mesh_2` 并挂 `def "elongated"`（`payload = @../../Support/finger_support.usdc@`）。

---

## 5. Golden 索引

| 资产 | 路径 | 备注 |
|------|------|------|
| 入口 | `RG75.usda` | `support` 分组登记（`_RG75Pads_None\|normal\|extended`）；只追加 |
| Support 支架 | `Support/{None,normal,extended}.usda` + `finger_support.usdc` | `support` 支架基线层（**默认只读**）；`extended` 含 `Post`/`Foot` 凸包碰撞 |
| type1 / detector | `Pad/type1/` `Pad/detector_type1/` | B（`None` / `normal`） |
| heavy_carry | `Pad/heavy_carry/` | A + C2（`None`）；`pad_right` 非对称 L/R；`instances.usda` + `mujoco.usda` 已去 mesh 碰撞 |
| heavy_type2..8 | `Pad/heavy_type2..8/` | C2（`normal`）解析 Cube，保留末端卡扣凹槽；`type3` 容器正缩放重构；`type7` 含 `pad_tcp` |
| heavy_type9 | `Pad/heavy_type9/` | C2（`extended`）加长三孔支架自包含 + 内联凸包 `def Mesh` + `pad_tcp`（Z180+5°） |
| hook_type | `Pad/hook_type/` | C2（`extended`）加长支架第一孔对齐 + `closure.usda`（经 `_RG75HookClosure` 隔离闭合限位） |
| load_type1 | `Pad/load_type1/` | A（`None`），无 Side |
| load_type2 | `Pad/load_type2/` | C1 双 usdc（`normal`），`contactOffset=0.002` + `purpose="guide"` + 校准 `pad_tcp`，无 Side |
| load_type4..5 / flat_type1..2 | `Pad/load_type4..5/` `Pad/flat_type1..2/` | C2（`normal`）单 usdc 视觉镜像 + 解析 Cube，无 Side |
| scanner | `Sensor/scanner_type1/` | Sensors |
| Side | `Side/left\|right.usda` | **默认只读** |

---

## 6. Agent 规范

1. 先完成 §0 交互式问诊与确认门禁，再改文件。  
2. Diff 自检：是否越出 `Pad/` `Sensor/` + 入口追加？是否动到其它 Pad / Side / 父机？  
3. 文件名不可信（`pad_right.usdc` 可能挂左指）。  
4. [reference.md](reference.md) · [examples.md](examples.md)  
5. MuJoCo/执行器细节见 `fasim-robot-mujoco-physics`（不替代本边界）。

## Additional resources

- [track-a-bake.md](track-a-bake.md)
- [track-b-usdc-mount.md](track-b-usdc-mount.md)
- [track-c-simplified-collision.md](track-c-simplified-collision.md)
- [reference.md](reference.md)
- [examples.md](examples.md)
