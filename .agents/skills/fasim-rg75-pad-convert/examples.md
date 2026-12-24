---
name: fasim-rg75-pad-convert-examples
---

# RG75 Pad Convert — Examples

新任务先走 SKILL **§0 问诊**，再对号入座。此处只记结论与禁区。

---

## heavy_carry — Track A + Side + Track C2（解析 Cube 升级）

**输入：** Transformer `RG75_Heavy_Left/Right`。  
**输出：** `Pad/heavy_carry/` + Side sticky `arm` + `collision_boxes` 解析 `def Cube`。

| 项 | 结论 |
|----|------|
| 运动学 | 固定 tip@base；运动 tip@right_finger；left_finger 占位 invisible |
| 臂 CAD | 不同 → `left/`/`right/` + nested `arm` |
| Side | **要改** sticky |
| 碰撞（C2） | `pad_left`（12 Cubes）精确 `flipX`；**`pad_right`（8 Cubes）左右臂非对称（右短 29.5 mm）单独拟合**；保留 1.65 mm 前唇与 4.0 mm 侧壁卡扣；`{left,right}/instances.usda` 已去 mesh 碰撞且 `Physics/mujoco.usda` 已删旧 mesh overs |
| 失败过 | 旧 usdc 对齐；`Pad=*_left/right`；改 TCP；W2 非 payload |

---

## load_type1 — Track A，无 Side

**输入：** PTC Left/Right；mesh+pad 块相同。  
**输出：** 单侧 bake + `pad_left`/`pad_right` tip 包；**不改 Side**。

---

## detector_type1 / type1 — Track B

单 `pad.usdc`；左右靠旋转；**不改 Side**。  
`finger_support`：detector=`inherited`；type1 可 invisible。

---

## load_type2 — Track C1，无 Side

**输入：** 人做好的 `pad.usdc` + `pad_right.usdc`（Cube 碰撞）。  
**挂载：** 左=`pad_right.usdc`（镜像）；右=`pad.usdc`；无负 scale；mesh 无碰撞。  
**Sensor：** `scanner_type1`@base；与 tip 相对位姿不随 side 变。  
**禁止：** AI pad_mirror；按 side 互换 tip；无必要改 Side。

---

## load_type4 — Track C2（单 USDC 视觉镜像 + 解析 Cube），无 Side

**输入：** 搬运 + 细长取货组合夹爪，无 Sensor，type1-like 双指随动，单份 `.usdc`。  
**做法：** 右指仅纯视觉子节点 `scale=(-1,1,1)` 镜像且关闭碰撞；左右指各自挂 `collision_boxes` 全正缩放原生 `def Cube`，完整保留 U 形槽与斜凹槽。

---

## heavy_type2..8 — Track C2（批量重做解析 Cube + 卡扣保真）

**对称性：** 7 款均为精确 L/R `flipX`（`<= 0.03 mm`），在父系单侧设计并用 `Sx @ R @ Sx` 生成镜像正缩放 `def Cube`。  
**代表要点：**
- `heavy_type3`：把历史容器负 `scale` 下移至纯视觉子节点（按 `M = S * R * T` 校准，视觉 diff `0.000 mm`），保留 2.7 mm / 4.0 mm 卡扣凹槽。
- `heavy_type4`：防滑细波纹按波峰平面化，拆分主夹持面与末端凸出卡扣（保留 2.73 mm / 4.0 mm 沟槽）。
- `heavy_type5/6`：25° YZ 倾斜平行四边形条带精确裁齐 Z 上下界；`type5` 保留 4.2 mm / 2.1 mm 末端卡扣。
- `heavy_type7/8`：5° XZ 前壁绕自身中心旋转，保留 4.0–11 mm 末端勾唇；`heavy_type7` 完整保留 `pad_tcp`。

---

## heavy_type9 — Track C2 + `support=extended`（加长三孔支架 + 内联凸包 Mesh + `pad_tcp`）

**支架分组：** `_RG75Pads_extended`（自包含 `elongated` 支架覆写 + `Post`/`Foot` 凸包碰撞，确保 `support=extended` 与 `support=all` 一致）。  
**要点：** `lower.usdc` / `upper.usdc` 对齐加长支架三孔；碰撞体直接内联在 `heavy_type9.usda` 的 `collision_boxes` 中（凸包 `def Mesh` 保留 5° 勾唇与开口槽）；`pad_tcp` 朝向对齐 `heavy_type7`（Z180 + 5°）供 `ee_tip` 控制帧使用。

---

## hook_type — Track C2 + `support=extended` + 闭合限位隔离

**支架分组：** `_RG75Pads_extended`（对齐加长支架第一孔，自包含 `elongated` 支架）。  
**要点：** 因钩爪完全闭合易自干涉，另建 `closure.usda` 并经 `RG75.usda` 内的 `_RG75HookClosure` / `_RG75HookLimits` 仅在 `support={extended,all} + Pad=hook_type` 时抬高关节闭合下限（`0.00288708`），不污染其它 Pad。

---

## 下一款怎么开

1. 完成 SKILL §0 交互式问诊与确认门禁 → 宣布 `support` 分组与 Track。  
2. 打开对应 `track-*.md` + 本文件最近似例。  
3. Diff 检查 `_RG75Pads_*` 分组登记、Side / Support / RG75 根 / 父机边界。
