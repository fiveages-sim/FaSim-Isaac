---
name: fasim-dexhand-camera-mount
description: >-
  Adapt wrist camera brackets and RGB-D cameras (RealSense D405 / d405 / d405_v2)
  onto FaSim-Isaac dexterous hands (Xhand1, LinkerHand L6, o6, o7, etc.) and
  robot arm EE mounts (Tianji M6_CCS). Covers CAD mounting-plate & M4 hole pose
  fitting, L/R mirror without negative camera scale (chirality-safe SO(3)), black
  plastic material overrides, optical_frame Camera deactivation + left/right_hand_camera
  & ROS=enable wiring, robot-side ISO-50 M6 bolt-hole angular offset diagnosis, and
  M6_CCS EE variantSet "Sensor" LIVERPS lockstep for xformOp:orient and
  AssemblerFixedJoint.localRot0. Always run the interactive intake dialogue
  before editing.
---

# FaSim Dexterous Hand Camera Bracket Mount

把腕部相机支架（`.usd` / `.usdc`）与手腕相机（如 `robots/sensors/realsense/d405.usd`）精确装配到 FaSim-Isaac 灵巧手 `Sensor` variant（默认视觉层），并在机械臂端（如 `M6_CCS`）存在法兰螺孔角度偏差时，用 `variantSet "Sensor"` 联动旋转整手及固定关节，而不影响默认无相机配置。

## Golden References

| 参考文件 | 用途 |
|---|---|
| `robots/dexhands/LinkerHands/L6/payloads/Sensor/d405.usda` | 复用 `brace.usd`、黑色塑料材质覆写（`Looks/silver/silver`） |
| `robots/dexhands/RobotEra/Xhand1/payloads/Sensor/d405.usda` | 腕部支架在 `M6_CCS/link7/tcp` 对齐 L6、`d405_kit` `mount="left\|right"`、`optical_frame` 命名相机 |
| `robots/dexhands/RobotEra/Xhand1/payloads/Sensor/d405_v2.usda` | 新 CAD 支架 `d405pad.usdc`：20 mm M4 安装孔精确拟合、USB-C 朝向手腕穿线孔、`d405pad_wrap` 镜像 |
| `robots/manipulators/Tianji/M6_CCS/payloads/EE/Xhand1.usda` 及 `payloads/Side/payloads/EE/xhand1_{left,right}.usda` | 机械臂 EE 通过 `prepend variantSets = "Sensor"` 同步切换 `xformOp:orient` 与 `AssemblerFixedJoint.physics:localRot0` |

详细坐标、特征拟合代码、材质覆写片段、LIVERPS 模板及完整验收脚本见 [reference.md](reference.md)。

---

## 0. 交互式问诊（先问再改）

采用**「预检预填 → 分 2 轮渐进点选 → 确认门禁」**机制，不要把静态表单一次性甩给用户：

- **预检预填**：先从用户首句提取目标灵巧手、Sensor 变体名、支架或草稿路径；若已提供路径，先**只读**查看目标手现有 `Sensor` 变体与支架自带材质，已明确的项直接跳过。
- **优先点选组件**：使用内置交互问答工具（Antigravity `ask_question` / Cursor `AskQuestion`），推荐项置顶并标 `(Recommended)`，自定义项交给工具自带 `Other` 输入。无交互工具时退化为同结构的 2 轮精简文本追问。
- **快车道**：若用户首句已给齐全部核心决策，直接进入**确认门禁**。

### Round 1：目标、支架来源与机械臂挂载边界（跳过已知项）

| 决策项 | 交互类型 | 选项（首项按预检结果标 `(Recommended)`） |
|---|---|---|
| **目标手与 Sensor 变体名** | 单选（首句未给时问） | 列出常见目标组合候选（如 `RobotEra/Xhand1 · d405_v2` / `LinkerHands/L6 · d405`）+ `Other` 自填 |
| **支架来源** | 单选 | `新 CAD 资产（.usdc/.usd，含可选 Isaac GUI 初对齐草稿 .usda）` · `复用已有支架（如 L6/payloads/Sensor/d405/brace.usd）` |
| **相对位姿约束** | 单选 | `法兰 print 与支架相对 hand_base 不变（保持 CAD / 草稿基准）` · `对齐某参考手在臂端的空间位姿（例：Xhand1 d405 对齐 L6）` |
| **机器人侧法兰螺孔角度偏差** | 单选 | `无偏差，不改臂端 EE（保持 Rz=+180°）` · `有或待检测偏差 → 授权在臂端 EE 的 variantSet "Sensor" 内同步旋转整手及 AssemblerFixedJoint（Step 1 算完两候选角后再二选一拍板）` |

### Round 2：光学手性、材质与路径补全（按 Round 1 动态裁剪）

| 决策项 | 触发条件 | 交互类型与选项 |
|---|---|---|
| **相机型号与绕光轴 180° 朝向** | 首句未明确（默认 `sensors/realsense/d405.usd`） | 单选（**必须显式提示手性权衡**：D405 实体不随支架负尺度镜像 `det=+1`，两手无法同时满足图像均正立且 USB-C 均朝内）：`图像正向（+Y_cam 朝向手指 +Z_hb），USB-C 朝外（左右手图像均正立）` · `USB-C 朝内侧手腕穿线孔 Ø5.3mm（左右镜像时一侧图像倒置 180°）` |
| **支架材质** | 首句未明确 | 单选：`保持资产自带材质（如 d405pad.usdc 的 plastic_black）` · `覆写为黑色塑料（base=(0.01,0.01,0.01), metallic=0.05, roughness=1）` |
| **路径补全** | 仅当 Round 1 选了新 CAD / GUI 草稿 / 参考手对齐且首句未给路径时 | 用简短问答补齐 `.usdc`/`.usd`、草稿 `.usda` 或参考手路径 |

### 确认门禁（写文件前必经）

复述确认：**目标 hand/Sensor 变体、支架路径与位姿基准、USB-C/图像朝向与左右手性取舍、是否授权修改臂端 EE `Sensor` 变体**。通过交互单选（`(Recommended) 确认，开始执行` / `调整部分选项`）或用户明确确认后再写文件。（若 Step 1 检出法兰螺孔角度偏差，再单独弹一次交互单选对两个精确匹配候选角拍板。）

---

## 1. 修改边界与硬约束

### 允许修改
- 新建 / 整理 `<Hand>/payloads/Sensor/<variant_name>.usda`。
- 在 `<Hand>/<Hand>.usda` 的 `variantSet "Sensor"` **追加**条目（`def` 默认 `string Sensor = "none"` **严禁改动**）。
- 仅当存在机器人侧法兰螺孔角度偏差且用户授权时，修改对应机械臂 EE 挂载文件（例如 `M6_CCS/payloads/EE/Xhand1.usda` 与 `M6_CCS/payloads/Side/payloads/EE/xhand1_{left,right}.usda`），且**必须隔离在 `variantSet "Sensor"` 内**，确保 `none` / `sensors` / 旧版 `d405` 行为零变化。

### 硬性禁止
1. **禁止保留 GUI 残留**：交付的 `Sensor/*.usda` 中绝不允许出现 `subLayers`、`customLayerData`、`/Render`、`/OmniverseKit_*`，以及根节点 `def "<Hand>"` 上的 `xformOp:*`（否则独立切换变体会带偏整手）。
2. **禁止相机负尺度镜像**：`d405_mount` / `d405`（及任何相机/光学坐标系/碰撞体）必须保持严格正行列式 `SO(3)`（`scale = (1, 1, 1)`、`det = +1`）。左右手切换时，**只允许**对纯视觉支架套一层 `def Xform "<pad>_wrap" { float3 xformOp:scale = (1, -1, 1) }`，相机作为其兄弟节点并单独算正定旋转矩阵。
3. **禁止在手 `Sensor` payload 改写臂挂角**：USD LIVERPS 中臂端 EE 文件里的 local opinion 会盖掉手 payload，且不修改 `AssemblerFixedJoint.physics:localRot0` 会导致 Isaac Play 时整手瞬间弹回旧角或撕裂。
4. **禁止越界修改**：默认不动 `Flange/default.usda`（`print`）、手 `Side/*.usda`、物理参数及关节驱动（除非问诊明确授权）。

---

## 2. 标准工作流（5 步）

> 环境硬规则：所有 `pxr`/几何分析与验收脚本**必须**用 `/home/fiveages/micromamba/envs/ecm2027-sim/bin/python` 运行，禁止使用 `/home/fiveages/isaacsim/python.sh`（默认无 `pxr`）。

### Step 1：几何基线分析与偏差诊断
1. 用 `pxr` + `numpy` 读取新支架 `.usdc` 与参考阶段（`<Hand>.usda`、`M6_CCS.usda`），在 `hand_base` 和 `M6_CCS/link7/tcp` 两个坐标系检查：
   - 支架凸台（lugs）与手端 `print`（`Flange/flange.usd`）是否对齐或交叉（注意确认是否保持用户草稿相对关系）。
   - 相机板光轴（`-n_plate`）是否指向手掌/手指前方抓取空间。
   - 机器人侧法兰面的 ISO-50 M6 沉头孔（`R = 25 mm`, `r ≈ 3.19 mm`）与 `M6_CCS/link7` 端面 M6 螺纹孔（`-135°, -45°, +45°, +135°`，定位销在 `+90°`）的角度差。若存在角度偏差，算出**两个精确匹配候选角**（如 `ΔRz = -40°` 与 `+50°`）及左右手镜像对称值，通过多选题请用户拍板。

### Step 2：拟合支架相机板并求解 D405 精确 6-DOF
1. **拟合相机安装正面**：筛选相机板附近正面三角形，用面积加权求外法向 `n_look`（从安装板指向手抓空间），通过最大面积簇求平面偏置 `d_front`。
2. **提取 M4 螺孔中心**：在同一圆柱区域提取通孔（`r ≈ 2.2 mm`）并做 Kasa 圆拟合。**必须验证两点欧氏距离等于 D405 标准孔距 `20.000 mm`**，排除支架颈部 Ø5.3 mm 穿线孔或减重孔。
3. **求解正尺度 `d405_mount` 位姿**（见 [reference.md §2](reference.md)）：
   - 原点：`p_origin = p_mid + 0.023 * n_look`（使 `d405` 背面 `X = -23 mm` 零间隙贴合 `d_front`）。
   - 正交基：`X_d = n_look`，`Z_d = s * e_holes`（`s = ±1` 由 USB-C 朝向决定；选 `-e_holes` 可使 USB-C 指向内侧手腕穿线孔），`Y_d = Z_d × X_d`。
   - **手性提示**：D405 硬件实体本身不随支架一起做镜像（`det = +1`），因此将支架从左手对 `Y` 轴做 `-1` 镜像后，若两手都强制 USB-C 朝内侧手腕，左手与右手的图像 `+Y_cam`（垂直上下方向）会相差 180°；反之若都要求图像正立，两手 USB-C 会一个朝内一个朝外。问诊阶段须显式提醒用户取舍。
4. **干涉检查**：投影支架全部顶点到 `(e_holes, e_perp, n_look)` 局部系，确认 `|u|<22 mm, |v|<22 mm, w>0.1 mm` 内顶点数 `= 0`。

### Step 3：编写干净的 `Sensor/<name>.usda` 并注册入口
1. 按 [d405_v2.usda](../../robots/dexhands/RobotEra/Xhand1/payloads/Sensor/d405_v2.usda) 结构编写：
   - 保持 `upAxis = "Z"`、`metersPerUnit = 1`、`defaultPrim = "<Hand>"`、`doc` 说明约束与偏角。
   - `over "ag2f90" (active = false)` 隐藏金属法兰，保留 `print`。
   - `def Xform "d405_kit"` 内设 `variantSet "mount"`（`"left"` / `"right"`，由手 `Side` payloads 联动选择）；`d405_kit` 上放基础 `translate`（Xhand1 为 `(0, 0, -0.024144)`）。
   - `"left"` 直接挂载支架；`"right"` 外包 `def Xform "<pad>_wrap" { float3 xformOp:scale = (1, -1, 1) }`，而 `d405_mount` 作为同级兄弟节点保持 `scale = (1, 1, 1)`。
   - `def "d405"` 内保留 `xformOp:rotateX:unitsResolve = 90`（把 Y-up 转 Z-up），在 `over "optical_frame"` 内置 `over "Camera" (active = false)`，并新建 `def Camera "left_hand_camera"` / `"right_hand_camera"`（D405 焦距与孔径参数见 [reference.md §3](reference.md)）。
   - 若材质是银色反光金属（如 `brace.usd`），覆写 `over "Looks" / over "silver" / over "silver"` 为黑色塑料。
2. 在 `<Hand>/<Hand>.usda` 的 `variantSet "Sensor"` 追加 `"<variant_name>"`。

### Step 4：机械臂端 `variantSet "Sensor"` 同步旋转（若需改挂角）
1. 先 `grep -rn` 确认机械臂实际被引用的 EE 文件（如 `M6_CCS` 只用 `payloads/EE/Xhand1.usda` 及 `payloads/Side/payloads/EE/xhand1_{left,right}.usda`，未被引用的旧 `xhand1.usda` 勿乱动）。
2. 在每个被引用文件的 `def "<Hand>"` 上：
   - 元数据加上 `prepend variantSets = "Sensor"`（**不要**在 `variants = { ... }` 里写入 `Sensor` 选择，保持透传手默认 `"none"`）。
   - **从 `def "<Hand>"` 本身及 `def PhysicsFixedJoint "AssemblerFixedJoint"` 本身删掉本地 `xformOp:orient` 与 `physics:localRot0`**（关键！LIVERPS 规则下本地属性永远覆盖 variant，不删会导致切换变体完全不旋转）。
   - 新增 `variantSet "Sensor"`，把所有变体（`"none"`、`"sensors"`、`"d405"` 及新变体）的 `xformOp:orient`（`quatd`）与 `over "hand_base" / over "AssemblerFixedJoint" { quatf physics:localRot0 }` 成对写入，左手 `Rz = 180° + ΔRz`、右手 `Rz = 180° - ΔRz` 严格镜像。

### Step 5：双阶段验收（`pxr` 数值 + 渲染图肉眼复核）
运行 [reference.md §4](reference.md) 验收模板并生成三联诊断图，**必须用 `read_file` 打开图片肉眼核对无穿模、孔位同心、USB-C 与光轴朝向正确**。

---

## 3. 验收门槛与高频坑点速查

### 硬性验收门槛
| 检查项 | 要求 |
|---|---|
| 默认变体 | `Flange="none"`, `Sensor="none"`, `Side="default"`, `ROS="none"` 不变 |
| D405 贴合与孔距 | 背面间隙 `< 0.05 mm`；两 M4 孔误差 `< 0.05 mm`；相机包络侵占顶点数 `= 0` |
| 相机尺度 | `det(M_d405_mount) = +1.00`（严禁负尺度） |
| ROS2 相机发布 | `optical_frame/Camera` 为 `active = false`；`ROS=enable` 下 `ROS_XhandCamera/RenderProduct.inputs:cameraPrim` 正确解析到 `left_hand_camera` / `right_hand_camera` |
| 臂端旋转一致性 | `none/sensors/d405` 仍为 `(0,0,0,1)`；新变体下 `xformOp:orient` 与 `AssemblerFixedJoint.physics:localRot0` 夹角 `< 1e-4°` |
| 臂端法兰螺栓对齐 | 支架机器人侧 M6 孔与 `M6_CCS/link7` 孔在 `tcp` XY 平面最大偏心 `< 0.1 mm` |

### 高频坑点
1. **`Gf.Quatd` 与 `Gf.Matrix4d` 乘法顺序相反**：`pxr` 中四元数乘法 `q1 * q2` 按列向量右乘组合（先转 `q2` 再转 `q1`），而 `Gf.Matrix4d` 是行向量左乘（`M1 * M2` 先做 `M1` 再做 `M2`）。构造姿态一律用行向量 `Gf.Matrix3d` + `ExtractRotationQuat()`，并用 `UsdGeom.XformCache()` 做正算回测。
2. **USD LIVERPS 本地盖过 Variant**：在 `M6_CCS` EE 文件里如果不把局部的 `xformOp:orient` 和 `physics:localRot0` 删干净再放进 `variantSet "Sensor"`，新变体不会生效且极难察觉。
3. **遗漏 `prepend variantSets = "Sensor"`**：只在 `def "Xhand1"` 内部写 `variantSet "Sensor" = {...}` 而不在 prim 括号声明 `prepend variantSets = "Sensor"` 时，USD 不会把它与 payload 内的 `Sensor` 合并切换。
4. **`ROS_XhandCamera` 节点层级**：Xhand1 `ROS=enable` 的目标关系属性 `inputs:cameraPrim` 定义在 `/Xhand1/Graph/ROS_XhandCamera/RenderProduct` 上，而非直接挂在 `ROS_XhandCamera` 上。
5. **误识别穿线孔为 M4 孔**：部分支架（如 `d405pad.usdc`）在相机板同侧还有 Ø5.3 mm 穿线孔（`r ≈ 2.65 mm`），聚类过滤时须同时校核孔半径（`r ≈ 2.2 mm`）与双孔精确间距（`20.000 mm`）。
