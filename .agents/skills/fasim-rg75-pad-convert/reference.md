---
name: fasim-rg75-pad-convert-reference
---

# RG75 Pad Convert — Reference

## 术语

| 术语 | 含义 |
|------|------|
| **support** | 夹指支架 variant（`None` / `normal` / `extended` / `all`），决定 Pad 归属的 `_RG75Pads_*` 分组与支架几何 |
| **Pad** | 根 variant：换 tip；选项名=用途，通过 `_RG75Pads_<support>` class 单次登记 |
| **side** | 关节 `left_`/`right_` 前缀；可 sticky 相机/`arm` |
| **arm**（nested） | **臂间** tip CAD；仅 heavy 式；Side sticky |
| **指间 L/R** | 同一夹爪左右指 tip；Track C 两 usdc；**不**靠 Side 互换 |
| **gripper_base** | 新底座（旧 flange） |

旧名 `left_left` = 臂×指；进 `left/`/`right/` 目录，勿进 Pad 下拉。

## 目录模板

### Track A type1-like

```
Pad/<name>/
  <name>.usda
  geometries.usd | instances.usda | materials.usda | Textures/
  # 或 pad_left.usda + pad_right.usda
```

### Track A heavy-like

```
Pad/<name>/
  <name>.usda          # nested arm
  left/ … pad_left.usda pad_right.usda
  right/ …
```

### Track B / C

```
Pad/<name>/
  <name>.usda          # 或 payload.usda
  pad.usdc             # Track C 另加 pad_right.usdc（镜像）
```

## 支架分组与 `RG75.usda` 登记机制（`support` variant）

`RG75.usda` 根 prim 的 `variantSets` 顺序为 `["Physics", "flange", "side", "support", "Pad", "Sensors"]`（加 `append variantSets = "Robot"`）。根 `RG75` 的 `variantSet "Pad"` **仅保留 `"none" {}`**，每个 Pad 按所属支架**只登记一次**到对应 class（Property 命令按 class 名读取分组）：

| `support` | 登记 class | 支架基线层（`Pad=none` 时生效） | Pad 层支架要求 | 代表 Pad |
|---|---|---|---|---|
| `None` | `_RG75Pads_None` | `Support/None.usda`（隐藏并关碰 `mesh_2`） | 按需隐藏 `finger_support` 或自含整爪 | `heavy_carry`、`load_type1`、`type1` |
| `normal` | `_RG75Pads_normal` | `Support/normal.usda`（原厂 `mesh_2`） | `finger_support` 设 `visibility = "inherited"` | `detector_type1`、`flat_type1..2`、`heavy_type2..8`、`load_type2..5`、`type2` |
| `extended` | `_RG75Pads_extended` | `Support/extended.usda` + `Support/finger_support.usdc` | **必须在 Pad `.usda` 内自包含 `elongated` 支架覆写**（设 `finger_support` `instanceable = false`、隐藏并关碰 `mesh_2`、挂 `def "elongated" (prepend payload = @../../Support/finger_support.usdc@)` 及 `Post`/`Foot` `collision_boxes`），保证 `support=extended` 与 `support=all` 行为一致 | `heavy_type9`、`hook_type` |
| `all`（默认继承） | 引用上述三组 class | — | 兼容旧场景直接选任意 `Pad` | 全部 Pad |

- **特殊闭合限位隔离**（如 `hook_type`）：若 Pad 因钩爪防干涉需要收紧闭合限位（`lowerLimit` / `targetPosition` / `state:position`），不要直接改全局 `Physics/`；按 `hook_type/closure.usda` + `class "_RG75HookClosure"` / `"_RG75HookLimits"` 通过 `inherits` 仅在对应 `support` + `Pad` 组合下生效。
- **内联碰撞体约定**：除 `def Cube` 外，也允许在 `collision_boxes` 内直接内联解析凸包 `def Mesh`（`physics:approximation = "convexHull"`、`purpose = "guide"`、`visibility = "invisible"`、`physxCollision:contactOffset = 0.0005`、`restOffset = 0`），不额外拆分 `colliders.usda`，确保每个 Pad 目录干净（1 个入口 `.usda` + tip `.usdc`）。

## Side sticky（默认只读；须用户授权才追加）

```usda
# Side/left.usda — prim 路径必须与该 Pad mount 一致（heavy: pad_left/pad_right）
over "gripper_base" {
  over "pad_left" ( variants = { string arm = "left" } ) { }
}
over "right_finger" {
  over "pad_right" ( variants = { string arm = "left" } ) { }
}
```

right Side → `arm = "right"`。  
**load_type1 / load_type2 / type1 / detector：不要加 Pad tip sticky。**

## USDA 解析 `def Cube` 模板（Track C2）

视觉 `.usdc` 原封不动；容器保持正缩放，视觉镜像只挂在无碰撞的视觉子节点上，同级放置 `collision_boxes`：

```usda
def Xform "collision_boxes" {
  token visibility = "invisible"
  def Cube "Cube_00" (
    prepend apiSchemas = ["PhysicsCollisionAPI", "PhysxCollisionAPI"]
  ) {
    float3[] extent = [(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)]
    prepend rel material:binding:physics = </RG75/Looks/PadMaterials>
    bool physics:collisionEnabled = 1
    rel physics:simulationOwner
    double size = 1
    quatd xformOp:orient = (1, 0, 0, 0)
    double3 xformOp:scale = (0.02, 0.015, 0.01)   # 严格 > 0
    double3 xformOp:translate = (0, 0, 0.03)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]
  }
}
```

对称 `flipX` `SO(3)` 镜像公式（全正缩放、世界 `det = +1`）：

- 在父系设计一侧 `(c, R, s)`，取 `Sx = diag(-1, 1, 1)`，镜像侧 `c_R = (-cx, cy, cz)`、`R_R = Sx @ R @ Sx`、`s_R = s`。
- 转回挂点局部系：`M_cube_local = M_cube_par * M_pad_to_par.GetInverse()`。

## mujoco collision overs（可选）

路径必须属于该 Pad；`delete` Physx* collision API，保留通用 Physics*。

- **LIVERPS 优先级陷阱**：`RG75.usda` 中 `variantSets` 顺序为 `["Physics","flange","side","support","Pad","Sensors"]`，**`Physics` 强于 `Pad`**。
- 当已有 Pad（如 `heavy_carry`）从 mesh 碰撞升级为 Track C2 解析 `def Cube` 时，**必须删除** `Physics/mujoco.usda` 中对应的旧 `mesh` 碰撞 `over`，否则 `Physics=mujoco` 下会重新激活视觉 mesh 碰撞。

```usda
rel physics:simulationOwner   # 空
prepend rel material:binding:physics = </RG75/Looks/PadMaterials>
```

## 踩坑（实战）

1. 勿默认 type1 mimic——先看 tip 挂 base 还是 finger。  
2. Transformer 常把固定 tip 挂错在 flange。  
3. 占位 finger 要 invisible。  
4. 优先 geometries bake；旧 component usdc 易错位。  
5. 保留 mesh 内 0.001 scale。  
6. **禁止含碰撞体的 mount / 容器 `scale=-1`**：不规则两指走 GUI Track C1（两份 `.usdc`）或 Track C2（视觉子节点 `scale=-1` 关碰撞 + 解析正缩放 `def Cube`）。禁止 AI `pad_mirror` 主路径。  
7. 先比 L/R mesh hash，再决定要不要 `left/`/`right/` + Side。  
8. PhysX 验收；不 chase Newton tip。  
9. 用途名；`ptc`→`load_type1`。  
10. 禁止改 RG75↔TCP 救单 Pad。  
11. `variantSets`：`side` 在 `Pad` 前。  
12. Pad 下拉一个名字；臂差用 nested `arm`。  
13. W2/M6 只动 payload/variant。  
14. 清 `simulationOwner`。  
15. 指间包 **不要** 按 side 互换 tip（scanner 在 base 会「对翻」）。  
16. 视觉 mesh 与 Cube 勿双碰撞。  
17. 文件名 `pad_right` ≠ 挂右指；看旧 scale=-1 侧。  
18. 校验用 session layer；默认 `Pad=none`。  
19. instanceable tip 用 prototype 查 mesh；转为 C2 Cube 碰撞时必须进 `{left,right}/instances.usda` 移除原型 mesh 的 `Physics*CollisionAPI`（保留 `MaterialBindingAPI`）。  
20. 验收后删临时整爪目录；robots 子模块单独 commit。  
21. **USD 行向量变换顺序陷阱（重构容器负 `scale` 时）**：`xformOpOrder = ["translate", "rotateZYX", "scale"]` 按 USD 行向量约定计算 `M = S * R * T`（**先应用 `scale`**）。把容器负 `scale`（如 `heavy_type3`）下移到视觉子节点时，勿按 `R * S` 手算，须用矩阵求逆并在改后验证视觉顶点与基线误差 `< 1e-3 mm`。  
22. **Local 强于 Variant（LIVERPS）**：若 `variantSet "arm"` 在 `left`/`right` 变体内写了不同的 `xformOp:*`，外层 `def "pad_left"`/`"pad_right"` 切勿再写同名 `xformOp:*`，否则会直接覆盖变体。  
23. **勿把 3D 线框投影当 2D 切片校验**：对倾斜 Cube 直接把 8 个顶点投影到 2D 图会产生视觉误导（顶角落在中层截面内）；必须用**同一 2D 截平面**同时切分视觉三角面和 Cube 12 个三角面，并用 1 mm 网格局部放大图目视核验末端卡扣与凹槽。  
24. **勿假设左右臂镜像对称**：必须先用 KDTree 量化验证 L/R `flipX` 误差（如 `heavy_carry/pad_right` 左右臂支杆相差 29.5 mm，不可镜像复用）。  
25. **薄斜壁勿绕原点旋转**：5° 等小倾角薄壁（如 `heavy_type7/8`）必须绕盒子自身中心旋转（`box_center`），绕 `(0,0,0)` 在 `X ≈ 100 mm` 处会产生 `X·sin5° ≈ 9 mm` 的垂直 Z 漂移。  
26. **保护 `pad_tcp` 与视觉零漂移**：重做已有 Pad 前先导出改前视觉顶点与 `pad_tcp`（如 `heavy_type7` 含 `pad_tcp`）到临时 `.npz` 基线，改后断言视觉 diff `< 1e-3 mm`、`pad_tcp` 误差 `< 1e-6`。  
27. **离线 `pxr` 校验与 `PhysxCollisionAPI` 读取**：离线 `pxr` 脚本可用 `/home/fiveages/micromamba/envs/ecm2027-sim/bin/python` 跑（无需启动完整 Isaac）；查 `PhysxCollisionAPI` 用 `prim.GetMetadata("apiSchemas").GetAddedOrExplicitItems()`。

## 校验（推荐 C2 全组合自检）

- 遍历 `support={所属分组, all} × side={left,right} × Physics={physx,mujoco}` 及 `support={None,normal,extended,all} × Pad=none`（通过 session layer，**不污染** `RG75.usda` 默认选中：`Pad=none`、`Physics=physx`、`side=default`、`Sensors=none`、`flange=none`，`support` 沿用继承默认 `all`）：
  - 活跃 `Mesh` 视觉碰撞体数 `== 0`；全部活跃碰撞体均为 `invisible` `collision_boxes` 下的原生 `def Cube` 或解析凸包 `def Mesh`（`purpose="guide"`），具备 `PhysicsCollisionAPI` + `PhysxCollisionAPI`、`</RG75/Looks/PadMaterials>`、空 `simulationOwner`、局部 `scale > 0`、世界 `det > 0`。
  - 若归属 `support=extended`，确认 `support=extended` 与 `support=all` 两种组合下 `elongated` 支架几何与 `Post`/`Foot` 碰撞集完全一致。
  - 对比改前基线：视觉顶点最大误差 `< 1e-3 mm`、`pad_tcp`（若有）误差 `< 1e-6`；对称侧 L/R `flipX` 误差 `< 0.05 mm`。
  - 生成真实 2D 截平面图（含 1 mm 网格局部放大）目视复核卡扣与限位凹槽；最后在 Isaac 中看开合与碰撞轮廓。
