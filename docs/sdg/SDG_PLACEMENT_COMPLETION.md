# 配置化顺序放置成功判据

2026-12-04 新增 `done_when.type: placement_sequence`。适用于由提起、放置、释放组成的有序任务；不是任意任务的表达式引擎。没有 type 或 type=insertion 的 G1/G1D 仍走原插管检测器，配置未迁移。检测器只读取采集数据，不发布动作，不提前停止编排。

## 数据来源与接入

- 动态物体放在 `tracked_prims`；每帧记录其实际刚体世界位姿。
- 一回合内固定的普通 Xform 参考放在 `static_prims: {label: /absolute/prim/path}`。在随机化完成、采集 arm 时通过 USD 读取一次；每帧写入 `obj/<label>_pos/quat`，并在 session.json 的 static_objects 保存路径和初始值。不要把视觉框包装成 RigidPrim 或运行时添加物理 schema。
- static_prims 不支持回合内移动的参考，且不自动恢复回放布局。layout manifest、采集数据具备位置证据，不等于 live replay/离线重渲染已经消费这些位置。
- 使用 joint、ee、object 采集项。tools 绑定实际末端字段前缀、实际夹爪 DOF 和末端局部 tip_offset（米）。夹爪开合方向/单位按机型定义，不从名称推断。
- 所有位姿 quaternion 为 wxyz；检测器在 reference 局部坐标系计算物体中心 XY、Z、倾角和 yaw。速度由相邻采样的实际位姿及 capture-relative sim_time 求差；不是命令速度。
- 缺 prim、末端或 DOF 会拒绝启动新判据；缺帧、无效数据会清零连续计数，不能默认成功。

项目可保存独立片段，注册任务的 done_when 映射与它同步；当前不支持 YAML include。完整实例：`environment/fa-project-usd/Fiveages/2026-11 act test/sdg/completion.yaml`，对应 `configs/fiveages_w2/tasks/parcel_relay.yaml`。

## schema

顶层必需 `type: placement_sequence`、`object`（采集标签）、`final`；`stages` 是可选有序列表，`tools` 是可选工具绑定。`stop_on_complete` 必须为 false；只在停止采集时 finalize。每条规则的必需键为 `id`（唯一）、`reference`（采集标签）、`z_range: [min,max]`（米）、`consecutive_frames`。

可选约束：`xy_tol_m`、`max_tilt_deg`、`yaw_tol_deg`、`yaw_symmetry_deg`（默认360，正方体90）、`max_speed_m_s`、`max_angular_speed_deg_s`。工具约束为 `tools.<name>.{gripper_min,gripper_max,distance_min,distance_max}`；distance 是工具 tip 到物体中心距离，单位米。

中间 stages 逐个满足连续帧要求后锁存证据；下一阶段不能替代之前阶段。final **不锁存中途成功**，必须在整个编排结束后的最后连续帧满足。session.json 的 done_checker 保存完整配置、已通过阶段及指标；done 保存最终成功证据，未完成时为 null。CLI status 显示当前阶段及误差。进程退出0仅表示编排/采集正常结束，不等于 task_success=true。

## 翻转与偏置放置

- `target_xy_m: [x, y]` 用参考物局部坐标系指定目标中心，默认 `[0, 0]`，需配 `xy_tol_m`。`xy_m` 记录物体中心到该目标的平面距离。
- `up_axis` 指定物体哪根局部轴应朝向参考物局部 +Z，默认 `"+z"`，可选有符号的 x、y、z 六个方向，需配 `max_tilt_deg`。yaw 用物体局部 X 的投影计算，选择 ±X 朝上时禁用 yaw 约束。
- [Siemens 叶片](../../exts/fasim.replicator.sdg/configs/fiveages_w2/tasks/siemens_transfer_blade.yaml)先要求双爪持物抬起，再检查翻转后 +Y 朝上，最终在工作台局部 `[0.22, 0.30]` m 附近双爪释放并连续稳定 8 帧。平面容差 0.25 m 用于判定落在工作区域，精定位任务需另行标定。导航期间的持稳由本例的队列 Judge 另验，自动采集同时要求两方通过。
- 手动选择 `smoke` 等缺少必要采集项的预设时跳过放置判定，不能给样本贴成功标签。自动采集仍严格校验来源。已选择采集但实际找不到的 prim 应先修复。

## W2 接力配置与误差语义

1. 右手闭爪、接近方块，方块离开右侧桌面并连续提起2帧。
2. 中央放置：中心 XY 偏差≤3 mm，中心高度22–28 mm，倾角≤5°，按正方形90°对称的 yaw 偏差≤3°；速度≤15 mm/s、角速度≤10°/s，右爪打开，双爪尖端各距物体中心至少 45 mm，连续 3 帧。这样可以排除左手合爪后才纠正的布局。
3. 左手闭爪、接近方块，从中央提起并连续2帧。
4. 左侧最终放置：同样的对齐/稳定阈值，双夹爪打开且离开物体60 mm；结束前连续8帧满足。

50 mm 方块和50 mm净框未放大。这里衡量带容差的中心/姿态对齐，不声称严格几何包含（等尺寸下非零偏差就可能越线），也不是接触力或真实抓持检测。提起、夹爪和距离是可审计的几何证据。20 fps 时连续8帧覆盖7个间隔，即0.35 s；改变采样频率时重新评估连续帧设置。

动作的 pose_tol_pos 与成功判据相互独立：不能用放宽成功标签来掩盖放置误差；也不能直接把全部 approach 的到位容差压到最终物体精度。最新两轮见[装配与交接回归](../archive/SDG_REGRESSION_20261217.md)，早期验收见 [W2 数采记录](../archive/w2/collection/W2_SDG_COLLECTION_20261204.md)。

## 采集端发现与修复

Replicator 首次 annotator 可能暂时返回空 RGB/depth 或缺内参。当前 emit 在保存前校验请求的图像尺寸及相机参数，跳过未就绪样本，session 记录 incomplete_frames_skipped；开始落帧后的跳过也计入 capture_errors。不要只检查平均帧率，需要检查首帧、完整率和帧间时间。

Kit 热重载扩展不一定刷新顶层 live_capture 模块。扩展重新连接时，仅在没有活跃采集的情况下刷新缓存模块，并保留已分离的 render-product 缓存；开发期间不边改 Python 边采集。出现旧 detector 日志时应先查模块版本，不反复试错改配置。中止编排后确认自己启动的 motion 进程确实退出再重载场景，TERM 发送成功不等于进程已结束。
