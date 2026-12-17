# FaSim DexHand Camera Mount Reference

## 1. 关键资产坐标系与基准尺寸

### `robots/sensors/realsense/d405.usd`
- **原生资产**：`upAxis = "Y"`，`metersPerUnit = 1`，`defaultPrim = /World`。
- **在 Z-up 舞台挂载**：`d405` prim 上添加 `double xformOp:rotateX:unitsResolve = 90` 后，在父节点 `d405_mount` 局部系下：
  - 外轮廓（mm）：`X ∈ [-23.00, 0.00]`、`Y ∈ [-21.00, +21.00]`、`Z ∈ [-21.09, +21.00]`。
  - **背面安装基准面**：`X = -23.00 mm`，两个 M4 安装螺孔在 `(X = -23.00, Y = 0, Z = ±10.00) mm`（孔距精确 **20.000 mm**）。
  - **前镜头端面**：`X ≈ -0.1 mm`，镜头朝 **`+X`**。
  - **侧壁接口特征**：
    - **`+Z` 侧壁**（在 `Z = +21 mm` 处凹陷，带双导向特征）：**USB-C 接口**。
    - **`+Y` 侧壁**（`Y = +21 mm` 中央圆孔特征）：1/4"-20 三脚架螺孔。
  - **光学坐标系 `/World/optical_frame`**（施加 `rotateX:unitsResolve = 90` 后在 `d405_mount` 内）：
    - 光轴前向 **`-Z_cam`** = `+X_d405`
    - 图像右向 **`+X_cam`** = `-Z_d405`
    - 图像上向 **`+Y_cam`** = `-Y_d405`
- **ROS2 专用光学相机参数**（同 `Xhand1/payloads/ROS/ros2.usda` 约定渲染尺寸 `1280×748`）：
  - `clippingRange = (0.01, 10000000)`
  - `focalLength = 18.147562`
  - `focusDistance = 400`
  - `horizontalAperture = 34.44279`
  - `verticalAperture = 20.11872`
  - `projection = "perspective"`

### `M6_CCS/link7/tcp` 与 `RobotEra/Xhand1`
- **`M6_CCS/link7` 端面（在 `tcp` 系）**：ISO-50 法兰分度圆 `R = 25.0 mm`，4×M6 螺纹孔位于 **`-135°, -45°, +45°, +135°`**，Ø6 定位销孔位于 **`+90°`**。
- **`Xhand1/hand_base` 坐标系**（`Side=default|left`）：
  - 掌心朝向 **`+X_hb`**，手指伸展方向 **`+Z_hb`**，左手拇指侧为 **`-Y_hb`**（小指侧 **`+Y_hb`**）。
  - `Side=right` 为相对 `hand_base` 的 `Y` 轴镜像（拇指侧变为 **`+Y_hb`**）。
  - `Flange=default` 下 `ag2f90` 与 `print` 在 `hand_base` 中沿 `Z = -0.024144 m` 偏移，mounted 上 `M6_CCS/link7/tcp` 时 `Xhand1` 位于 `translate = (0, 0, 0.028644)`，默认 `orient = (0, 0, 0, 1)`（即 `Rz = +180°`），故 `print`/`d405_kit` 原点落在 `Z_tcp = +0.0045 m`。

---

## 2. CAD 特征拟合与正尺度 Pose 计算模板

使用 `/home/fiveages/micromamba/envs/ecm2027-sim/bin/python` 运行：

```python
import numpy as np
from pxr import Usd, UsdGeom, Gf

def fit_plate_and_m4_holes(mesh_prim, plate_filter_fn, n_approx):
    """从支架网格拟合相机背面贴合平面 (n_look, d_front) 与两枚 20.000mm M4 孔位。"""
    mesh = UsdGeom.Mesh(mesh_prim)
    pts = np.array(mesh.GetPointsAttr().Get(), dtype=np.float64) * 1000.0  # mm
    fc = mesh.GetFaceVertexCountsAttr().Get()
    fi = mesh.GetFaceVertexIndicesAttr().Get()
    tris, idx = [], 0
    for c in fc:
        for k in range(1, c - 1):
            tris.append((fi[idx], fi[idx + k], fi[idx + k + 1]))
        idx += c
    tris = np.array(tris)
    v0, v1, v2 = pts[tris[:, 0]], pts[tris[:, 1]], pts[tris[:, 2]]
    centers = (v0 + v1 + v2) / 3.0
    normals = np.cross(v1 - v0, v2 - v0)
    areas = 0.5 * np.linalg.norm(normals, axis=1)
    normals = normals / (np.linalg.norm(normals, axis=1, keepdims=True) + 1e-12)

    n_approx = n_approx / np.linalg.norm(n_approx)
    mask_plate = plate_filter_fn(centers)
    front_faces = mask_plate & ((normals @ (-n_approx)) > 0.999)
    n_look = np.average(normals[front_faces], axis=0, weights=areas[front_faces])
    n_look /= np.linalg.norm(n_look)

    d_vals = centers[front_faces] @ (-n_look)
    hist, edges = np.histogram(d_vals, bins=100, weights=areas[front_faces])
    b = np.argmax(hist)
    d_mid = 0.5 * (edges[b] + edges[b + 1])
    dom = front_faces & (np.abs((centers @ (-n_look)) - d_mid) < 0.2)
    d_front = np.average(centers[dom] @ (-n_look), weights=areas[dom])

    # 在前板面法向深度 [d_front - 0.5, d_front + 7.0] mm 内聚类孔壁（|normals . n_look| < 0.1）
    # Kasa 圆拟合得到 radius ≈ 2.2mm 孔心并投影至平面后，筛选唯一距离为 20.000mm 的 M4 孔对 (p0, p2)
    return n_look, d_front, pts

def make_mount_pose(n_dir, e_holes_dir, s_z=-1):
    """构造严格正交右手的 d405_mount 四元数（Gf.Matrix3d 行向量约定）。
    s_z=-1 使 D405 USB-C (+Z_d405) 朝向 -e_holes；s_z=+1 则反向 180°。
    """
    X_d = n_dir / np.linalg.norm(n_dir)
    Z_d = s_z * (e_holes_dir / np.linalg.norm(e_holes_dir))
    Z_d = Z_d - np.dot(Z_d, X_d) * X_d
    Z_d /= np.linalg.norm(Z_d)
    Y_d = np.cross(Z_d, X_d)
    Y_d /= np.linalg.norm(Y_d)

    R = Gf.Matrix3d(
        X_d[0], X_d[1], X_d[2],
        Y_d[0], Y_d[1], Y_d[2],
        Z_d[0], Z_d[1], Z_d[2],
    )
    assert abs(R.GetDeterminant() - 1.0) < 1e-12
    M = Gf.Matrix4d(1.0)
    M.SetRotateOnly(R)
    return M.ExtractRotationQuat()
```

### 左手到右手 Y-镜像换算与手性注意
当支架从左手（在 `d405_kit` 坐标系原点 `p_L`、基向量 `n_L, eh_L`）通过 `d405pad_wrap { scale = (1, -1, 1) }` 镜像为右手时：
- **不可**把 `d405_mount` 放进 `d405pad_wrap` 里，否则相机本身会被镜像（`det = -1`）。
- 正确做法：`d405_mount` 作为同级兄弟节点，令 `Sy = [1, -1, 1]`，则：
  - `t_R = t_L * Sy`
  - `n_R = n_L * Sy`、`eh_R = eh_L * Sy`
  - 用同一 `make_mount_pose(n_R, eh_R, s_z)` 直接生成正定右手法 `q_dm_R`（`det = +1`）。
- **手性权衡**：镜像使支架特征跨 Y 轴翻转，而 `X_d = n_R` 也翻转，若 `s_z` 取同一符号使两手 USB-C 都指向手腕穿线孔（`-e_holes`），右手镜像帧内 `(X_cam, Y_cam)` 的上方向会自动翻转 180°；若必须两侧图像都不倒置，则一侧需 `s_z = +1`（USB-C 朝外）另一侧 `s_z = -1`（USB-C 朝内）。

---

## 3. USD 关键配置模板

### A. 支架金属改黑色塑料材质覆写（L6 / Xhand1 `brace.usd` 通用）
```usda
over "Looks"
{
    over "silver"
    {
        over "silver"
        {
            color3f inputs:base_color_factor = (0.01, 0.01, 0.01)
            float inputs:metallic_factor = 0.05
            float inputs:roughness_factor = 1
        }
    }
}
```
注：若 CAD `.usdc` 本身已带 `plastic_black`（如 `d405pad.usdc` 中的 `Principled_BSDF` `diffuseColor=(0,0,0), roughness=1`），无需重复覆写。

### B. D405 相机节点及 `optical_frame` 标准写法
```usda
def Xform "d405_mount"
{
    quatd xformOp:orient = (...)
    double3 xformOp:scale = (1, 1, 1)
    double3 xformOp:translate = (...)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]

    def "d405" (
        prepend payload = @../../../../../sensors/realsense/d405.usd@
    )
    {
        quatf xformOp:orient = (1, 0, 0, 0)
        double xformOp:rotateX:unitsResolve = 90
        float3 xformOp:scale = (1, 1, 1)
        double3 xformOp:translate = (0, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale", "xformOp:rotateX:unitsResolve"]

        over "optical_frame"
        {
            over "Camera" (
                active = false
            )
            {
            }

            def Camera "left_hand_camera" # 右手改为 right_hand_camera
            {
                float2 clippingRange = (0.01, 10000000)
                float focalLength = 18.147562
                float focusDistance = 400
                float horizontalAperture = 34.44279
                token projection = "perspective"
                float verticalAperture = 20.11872
                quatd xformOp:orient = (1, 0, 0, 0)
                double3 xformOp:scale = (1, 1, 1)
                double3 xformOp:translate = (0, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]
            }
        }
    }
}
```

### C. 机械臂 EE `variantSet "Sensor"` 同步旋转模板（M6_CCS 示例）
在被机械臂使用的所有 EE 挂载文件（如 `EE/Xhand1.usda`、`Side/payloads/EE/xhand1_left.usda`、`xhand1_right.usda`）中，**务必先移除 local `xformOp:orient` 与 local `AssemblerFixedJoint.physics:localRot0`**：

```usda
def "Xhand1" (
    prepend payload = @../../../../../dexhands/RobotEra/Xhand1/Xhand1.usda@
    variants = {
        string Flange = "default"
        string Side = "default"
    }
    prepend variantSets = "Sensor"
)
{
    double3 xformOp:scale = (1, 1, 1)
    double3 xformOp:translate = (0, 0, 0.028644)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]

    over "hand_base"
    {
        def PhysicsFixedJoint "AssemblerFixedJoint"
        {
            rel physics:body0 = </M6_CCS/link7/tcp>
            rel physics:body1 = </M6_CCS/link7/tcp/Xhand1/hand_base>
            point3f physics:localPos0 = (0, 0, 0.028644)
            point3f physics:localPos1 = (0, 0, 0)
            quatf physics:localRot1 = (1, 0, 0, 0)
        }
    }

    variantSet "Sensor" = {
        "none" {
            quatd xformOp:orient = (0, 0, 0, 1)
            over "hand_base" { over "AssemblerFixedJoint" { quatf physics:localRot0 = (0, 0, 0, 1) } }
        }
        "sensors" {
            quatd xformOp:orient = (0, 0, 0, 1)
            over "hand_base" { over "AssemblerFixedJoint" { quatf physics:localRot0 = (0, 0, 0, 1) } }
        }
        "d405" {
            quatd xformOp:orient = (0, 0, 0, 1)
            over "hand_base" { over "AssemblerFixedJoint" { quatf physics:localRot0 = (0, 0, 0, 1) } }
        }
        "d405_v2" {
            # 例：left/default 整体 Rz=+140° (ΔRz=-40°) -> (cos 70°, 0, 0, sin 70°)
            # right 镜像 Rz=-140° (ΔRz=+40°) -> (cos 70°, 0, 0, -sin 70°)
            quatd xformOp:orient = (0.3420201433256688, 0, 0, 0.9396926207859083)
            over "hand_base" { over "AssemblerFixedJoint" { quatf physics:localRot0 = (0.34202015, 0, 0, 0.93969262) } }
        }
    }
}
```

---

## 4. `pxr` 自动验收与视觉复核清单

每次改动完成后执行以下验证：
1. **独立手阶段 (`<Hand>.usda`)**：
   - 验证默认 variants 保持出厂状态（`Sensor="none"`, `Side="default"`, `ROS="none"`）。
   - 切到 `Flange="default"`, `Sensor="<new>"`, `ROS="enable"`, `Side in ["default","left","right"]`：
     - 检查 `det(M_d405_mount) > 0.99`。
     - 用 `XformCache` 将 `d405_mount` 局部 `(-0.023, 0, 0)` 和 `(-0.023, 0, ±0.010)` 变到 `hand_base`，验证背面平面间隙 `< 0.05 mm`、M4 孔距误差 `< 0.05 mm`、USB-C（`+Z_dm`）朝向点积 `> 0.999`。
     - 验证 `optical_frame/Camera` 为 `IsActive() == False`，且 `/<Hand>/Graph/ROS_XhandCamera/RenderProduct` 的 `inputs:cameraPrim` 唯一指向激活的 `left_hand_camera` / `right_hand_camera`。
2. **机械臂合成阶段 (`M6_CCS.usda`, `Physics="physx"`, `EE="<Hand>"`, `Side in ["default","left","right"]`)**：
   - 遍历 `Sensor in ["none","sensors","d405","<new>"]`，断言 `xformOp:orient` 与 `AssemblerFixedJoint.physics:localRot0` 夹角 `< 1e-4°`。
   - 对新支架计算机器人侧 M6 沉头孔变换至 `/M6_CCS/link7/tcp` XY 平面的位置，确认与 `link7` 四个标准 ISO-50 螺纹孔（`-135°, -45°, +45°, +135°`）的最近邻偏差 `< 0.1 mm`。
3. **三联诊断图（用 `matplotlib` 保存 PNG 后 `read_file` 目检）**：
   - 图 1：`M6_CCS/link7/tcp` XY 端面孔位叠图（`link7` 孔 vs 支架 M6 孔，确认同心）。
   - 图 2：整手 + `print` + 支架 + D405 + 相机光轴射线（`tcp` XY 视图，确认手/相机/光轴指向抓取区且无自碰）。
   - 图 3：沿安装板边缘正交截面（`u = e_holes`, `w = n_look`），确认 D405 背面零间隙贴靠 `w = 0`，且 USB-C 凹口朝向期望方向。
