# Track C — 简化碰撞（Cube）：GUI 双 USDC（C1）与 USDA 解析 Cube（C2）

Track C 用多块 **`Cube`** 替代精细网格碰撞，兼顾 PhysX 稳定性与几何包络精度。支持两种子模式：

- **C1 — GUI 双 `.usdc`（人工预制）**：人在 Isaac 手工做两份含 `/root/collision/Cube*` 的 `.usdc`，Agent 挂载到 `Pad=<purpose>`。Golden：`payloads/Pad/load_type2/`。
- **C2 — USDA 解析 `def Cube`（推荐用于单 `.usdc` 镜像或批量重做简化碰撞）**：原始 `.usdc` 保持只读不动，视觉镜像仅留在关闭碰撞的视觉子节点，直接在 `<name>.usda` 内 authoring `def Xform "collision_boxes"` 与**严格正缩放**原生 `def Cube`。Golden：`load_type4/`、`heavy_carry/`、`heavy_type2..8/`。

**硬原则：** 禁止 **含碰撞体的** mount / 碰撞容器 `scale=-1`；禁止 AI `pad_mirror`。

---

## 何时用

| 信号 | 子模式 |
|------|--------|
| tip `.usdc` 内已有人工做的 `/root/collision/Cube*`（两份镜像 `.usdc`） | ✅ **C1** |
| 单 `.usdc` 需镜像、或已有 Pad 需重做/细化解析 `Cube` 简化碰撞 | ✅ **C2** |
| Transformer bake / 单 `.usdc` + 旋转即可 | ❌ → A / B |

---

## C1 — GUI 双 `.usdc` 前置与挂载

### 人工 GUI 前置（人做，Agent 不替代）

1. 单独打开 tip usdc（defaultPrim `/root`），勿开整爪以免脏写。
2. `/root` 下建 `collision`（Xform），`visibility=invisible`。
3. 内建多个 Cube，贴合视觉 mesh。
4. 每 Cube：Collision ON；Approximation = **`boundingCube`**（或 convexHull）。
5. **视觉 Mesh 不要开 Collision**。
6. Save 第一份；**Save As** 第二份，手调 mesh+cubes 到另一指。
7. 交给 Agent：两文件 + purpose 名 + 已知 rotate（若有）。

### 为何 Stage 左右同时出现 collision

两指若都 `payload=@./同一.usdc@`，改一份两边变。C1 **必须两个路径**（单 `.usdc` 镜像请走 **C2**）。

### C1 挂载语义（勿只看文件名）

以旧 PhysX / 点云为准：

| 几何 | load_type2 文件名 | 挂哪指 |
|------|-------------------|--------|
| canonical（旧无 scale=-1 侧） | `pad.usdc` | **右指** |
| X-mirror（旧 `scale=(-1,1,1)` 侧） | `pad_right.usdc` | **左指** |

`pad_right` = Save As 名，**≠** 一定挂 `right_finger`。

load_type2 mount：

- 左：`pad_right.usdc` + `rotateZYX=(-90,0,0)` + `scale=(1,1,1)`
- 右：`pad.usdc` + `rotateZYX=(-90,180,0)` + `scale=(1,1,1)`

---

## C2 — USDA 解析 `def Cube`（不改 `.usdc`）

### 1. 架构要点（零负缩放碰撞体）

- **原始 `.usdc` 只读不改**：若 `.usdc` 自带旧碰撞子树，在挂载点下用 `over "collision" (active = false) {}`（或关视觉 mesh `physics:collisionEnabled = 0`）彻底关闭，确保活跃 `Mesh` 碰撞体数为 **`0`**。
- **视觉镜像严格局限在纯视觉子节点**：容器 `pad_left` / `pad_right` 保持正缩放（如 `scale = (1, 1, 1)`），`scale = (-1, 1, 1)` 只能写在视觉子节点（如 `visual` / `jbaa0200000` / `left`）上且关闭其碰撞；同级建 `def Xform "collision_boxes" { token visibility = "invisible" }` 放原生 `def Cube`（局部 `scale` 全正、世界矩阵 `det > 0`）。
- **Track A `instanceable = true` 与 `mujoco.usda` 联动清理**：
  - 对 instanceable 资产（如 `heavy_carry`），`over` 无法穿透 instance prototype，必须在 `{left,right}/instances.usda` 的原型 mesh 上移除 `PhysicsCollisionAPI` / `PhysicsMeshCollisionAPI` / `convexDecomposition`（保留 `MaterialBindingAPI`）。
  - 同步检查 `Physics/mujoco.usda` 是否残留该 Pad 的旧 `mesh` 碰撞 `over`：`RG75.usda` 中 `variantSets` 为 `["Physics","flange","side","support","Pad","Sensors"]`，**`Physics` 强于 `Pad`**，残留 `over` 会在 `Physics=mujoco` 下重新开启视觉 mesh 碰撞，必须一并删除。

### 2. 原生 `def Cube` 必填属性

每个 `collision_boxes/Cube_*` 须具备（完整模板见 [reference.md](reference.md)）：

- `prepend apiSchemas = ["PhysicsCollisionAPI", "PhysxCollisionAPI"]`
- `double size = 1` 与 `float3[] extent = [(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)]`
- `bool physics:collisionEnabled = 1`、空 `rel physics:simulationOwner`、`prepend rel material:binding:physics = </RG75/Looks/PadMaterials>`
- `xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]`，`scale` 三分量**严格 `> 0`**（无 `Rotate` 节点；用 `orient` 四元数表达朝向）。

### 3. 左右对称检验与 `SO(3)` 精确镜像（`flipX`）

- **先量化验证，勿假设对称**：在父坐标系（`left_finger_pad` / `right_finger_pad` / `gripper_base` / `right_finger`）用 KDTree 比对左/右（或 `arm=left` / `arm=right`）点云经 X 翻转后的距离。例如 `heavy_type2..8` 与 `heavy_carry/pad_left` 为精确 `flipX`（误差 `<= 0.03 mm`），而 **`heavy_carry/pad_right` 左右臂不对称（右侧支杆短 29.5 mm）**，必须分别独立拟合。
- **对称侧零负缩放镜像公式**：在父坐标系设计一套 `(c, R, s)` 后，按 `Sx = diag(-1, 1, 1)` 计算：
  - `c_R = (-cx, cy, cz)`
  - `R_R = Sx @ R @ Sx`（`det(R_R) = +1`，正缩放 `s` 不变）
  - 左/右乘以挂点逆矩阵转回 `pad_left` / `pad_right` 局部系：`M_cube_local = M_cube_par * M_pad_to_par.GetInverse()`。

### 4. 几何简化精细度红线（必须遵守）

- **可忽略**：细小波浪状/锯齿状防滑纹（按波峰切面简化为平整长方体面）、小螺孔、沉孔、小倒角/圆角。
- **绝不可省略或桥接封死**：
  - **突出的卡扣 / 勾唇结构及其相邻限位凹槽**：如 `heavy_type3/4/5/7/8` 末端 2–11 mm 卡扣勾唇、`heavy_carry` 的 4.0 mm 侧壁卡扣与 1.65 mm 前唇。严禁用单个大包络盒同时罩住主夹持面与末端凸出卡扣（会把中间的凹槽桥接封死，或切掉卡扣）；必须拆为“平直主夹持面 Cube + 独立末端卡扣 Cube”，让凹槽完全敞开。
  - **功能性夹持槽与穿透窗**：如 `load_type4` 的 U 形槽 / 斜凹槽、`heavy_carry` 的中空窗孔，须分块围出开口。

### 5. 斜面与薄壁建模技巧

- **YZ 倾斜平行四边形面**（如 `heavy_carry` 20°、`heavy_type5/6` 25°）：切分为 2–3 条绕 X 旋转 `rot_x(-θ)` 的倾斜条带，并按 `w = (z + v·sin|θ|) / cos|θ|` 精确裁齐上下界 `Z ∈ [z0, z1]`，避免倾斜盒两端 Z 方向严重超伸。
- **XZ 倾斜薄前壁**（如 `heavy_type7/8` 5°）：**必须绕盒子自身中心旋转**（`box_center(..., ry=-5°)`），绝不可绕坐标系原点 `(0,0,0)` 旋转（在 `X ≈ 100 mm` 处会产生 `X·sin5° ≈ 9 mm` 的垂直 Z 漂移）。

---

## Side：默认不改

指间 L/R 固定在夹爪坐标系 → **与 load_type1 一样不改 Side**。  
`scanner` 在 `gripper_base`：若按 side **互换** tip，会出现「scanner 跑到对面」（其实是 pad 挂反）。  
仅当另有**左臂/右臂专用 tip CAD**（heavy 式）才用 nested `arm` + Side sticky。

---

## Agent 清单

```
- [ ] 视觉 Mesh 碰撞已关（含 instanceable instances.usda 与 Physics/mujoco.usda 残留 overs）；活跃视觉 Mesh 碰撞数为 0
- [ ] 容器及所有碰撞体（`def Cube` / 内联凸包 `def Mesh`）局部 scale > 0、世界矩阵 det > 0；视觉镜像仅在无碰撞视觉子节点
- [ ] Sym/Asym 已用点云量化验证；对称侧用 Sx @ R @ Sx 生成镜像碰撞体
- [ ] 细波纹可平面化，但突出卡扣/勾唇与限位凹槽、U 形槽/穿透窗均已分块保留
- [ ] 按 `support` 分组处理 `finger_support`（`extended` 须在 Pad 层自包含 `elongated` 支架），并仅单次登记到 `_RG75Pads_<support>`
- [ ] 清 simulationOwner；碰撞体绑 </RG75/Looks/PadMaterials>；不改动 pad_tcp 与视觉点云（< 1e-3 mm）
- [ ] 不改 Side / Support（除非获授权）；默认选中保持不变
- [ ] 用 pxr 全组合自检（含 `support={所属组,all} × side × Physics`）+ 真实 2D 截平面 1 mm 局部放大图目视核验；PhysX 验开合
```

---

## 碰撞冲突与排错

| 错误 | 修复 |
|------|------|
| mesh + cube 双碰撞 | 关视觉 mesh 碰撞（或删 `instances.usda` + `Physics/mujoco.usda` 残留 mesh overs） |
| 单个大盒桥接封死末端卡扣凹槽 | 拆分为“主夹持面 Cube + 独立末端卡扣 Cube”，切 2D 截面 1 mm 放大图复核 |
| 容器含负 `scale` 导致子 `Cube` 世界 `det=-1` | 把负 `scale` 下移到纯视觉无碰撞子节点，重算容器 `M = S * R * T` 保持视觉零漂移 |
| 按文件名把镜像挂错指 | 对齐旧 `scale=-1` 侧或做父系点云 `flipX` 验证 |
| 含碰撞体的 mount 用 `scale=-1` | C1 用第二份 `.usdc`；C2 把 `scale=-1` 隔离到纯视觉子节点并写正缩放 `def Cube` |
