# W2 随机化接力：数采与成功判据验收（2026-12-04）

## 当前结论

W2 的正式 `parcel_relay` 已启用 v2 随机化和 `placement_sequence` 自动成功判定。两轮相邻布局完成一键“随机化 → 采集 → 18块编排 → 末尾判定 → 裁剪/打包”，其中第二轮没有重载场景；均保留原始帧且未导出训练。G1/G1D 配置及原插管检测实现未修改；本轮没有切换它们的场景在线重跑，也没有修改 lerobot_ros2 子模块。

这是小样本数采验收，不代表连续随机域全可达、长期批采稳定、回放或采训推已闭环。

## 样本与证据

本机批次：`/home/fiveages/fasim_data/fiveages_w2/parcel_relay/w2_randomization_acceptance_20261204`，标记为 validation_only。日志在父仓忽略目录 `log/w2_capture_acceptance_20261204/`，正式原始样本在批次 `raw/run_NNN`。完整原始帧、session、randomization_layout、模型快照、motion.log 分开留存；只有正常收尾的轮次有自动裁剪/打包。

| run | seed=20261204 的 episode | 原始帧 | 结果 | 证据/原因 |
|---|---:|---:|---|---|
| 001 | 0 | 695 | 中止，不可作成功样本 | Kit仍缓存旧live_capture，新增判据未运行；首帧RGB/depth为空；保留回归证据 |
| 002 | 1 | 990 | 编排完成，任务判失败 | 中央1.667 mm；最终3.289 mm超过3 mm阈值，检测正确拒绝 |
| 003 | 2 | 447 | 动作超时，中止 | 尝试3 mm动作到位阈值，右place approach停在4.1 mm，8 s超时 |
| 004 | 3 | 986 | 成功 | 中央2.010 mm，最终1.736 mm；末尾连续169帧满足 |
| 005 | 4 | 871 | 成功，无场景重载 | 中央2.189 mm，最终1.480 mm；末尾连续165帧满足 |

两轮成功的 pose_tol_pos：place=5 mm，pick/move_relative=10 mm（显式恢复，避免编排上下文继承）；成功标签阈值始终3 mm，没有放宽。均完成右提起、中央对齐释放、左提起以及最终左侧对齐释放。auto-sixth/auto-seventh 对应run004/005；全过程约84.5/83.3 s（含随机化、采集、打包），实际采集约80.6/79.8 s。原始986/871帧分别裁剪为926/793帧，原始数据未删。

测试包装脚本另外有两次启动前失败：残留motion触发随机化互斥；一次把FASIM_SDG_BATCH写成名称而非完整路径。均未启动新动作/采集，不计作任务成功率样本；后者是调用错误。正式菜单负责设置批次路径，命令行环境变量必须是包含batch.json的目录。

## 成功标签与离线一致性

[顺序放置配置](../../../sdg/SDG_PLACEMENT_COMPLETION.md)包含两次对齐、提起、释放和末尾稳定性，位置及夹爪来自真实观测字段。新增 `static_prims` 将随机化后的视觉目标参考录入session和每帧object字段，不构造RigidPrim。run002/004/005从原始帧重算：成功/失败、阶段序号/时间/指标与在线结果完全一致；静态参考和layout manifest的位置差为0。

白框与方块都是50 mm，3 mm中心及3°yaw容差表示容差对齐，不是严格投影包含。该检测没有力传感器证据。任务判据不能被编排退出码替代；`stop_reason=manual` 在当前接口中也可能是自动编排结束但判据未满足，不一定是用户手动停止。

## 数据质量

正式 `sdg.sh diag` 对run002/004/005通过，run004三路contact sheet已人工检查：

- 三路640×480 RGB-D，32 DOF观测及joint_pos_cmd，双末端，动态parcel及3个静态目标参考；相机内参可用，模型快照存在。
- run004/005：分别986/986、871/871有效RGB，深度完整，相邻完全相同图像0对；capture_errors均0。run004首次相机未就绪样本跳过1次，其余0次；未将空图写进正式帧。
- 仿真采样间隔50 ms（20 fps），两轮最大时间抖动0；墙钟物理速度约122/109 Hz，低于设定200 Hz，不应误称墙钟20 fps。第二轮同时做上一轮离线QA，不能据此推断长期性能衰减。
- 物体数据无NaN；FK模型与实测对照一致，但基座是录制数据反解，该检查不是独立绝对精度测量。运动中FK指令↔实测平均约7 mm，最大约65 mm，不能当作放置稳态误差。
- head可见完整桌面任务；body_lower提供近距离抓放视图，左右边缘较紧；body_upper下沿会裁掉部分小白框/方块，背景深度无效约20–21%。后者是补充视角，不宜单独训练，训练前再决定是否调整镜头构图。未把这些身体相机标称为腕相机。

当前未执行LeRobot导出、训练、在线策略推理或场景回放。layout/static_prims录制完备不代表回放入口已经自动恢复白框；需后续单独接入和验证。

## 运行稳定性与保留问题

两轮成功时pad轴采样最小距离约196 mm，监测没有触发倾斜、底盘偏航、阶段超时或末端接近桌面中止。它不是精确夹爪碰撞检查，pad碰撞体仍未补齐。BASE_LOCK属于控制约束，底盘有被动平移：两轮结束odom x约-13.6/-20.4 mm；长期连续采集应监测漂移及可达性，不能假定底座焊死。

结束时机器人保留高位HOLD、BASE_LOCK，最后方块位于随机化后的左框；没有再改变布局。下一轮auto会按保存的基线重新随机化。没有推送远端。

## 本轮修复、回归与备份

- 新增通用顺序检测器和static_prims录制；CLI status/auto摘要按检测器类型显示指标。
- 防止相机启动期空图/缺内参落盘，记录跳过次数；Kit缓存旧live_capture时只在空闲状态刷新模块并保留RP缓存。
- 不在采集中修改扩展Python；中止后检查自己的motion进程实际结束，不能只相信TERM已发送。
- 回归：父仓 `tests/test_sdg_*.py` 113项通过，扩展随机化/顺序判据31项通过（含USD），skill quick_validate通过。测试包括原G1/G1D v1配置语义、失败回滚、缺字段、顺序缺失、夹持悬空、最终滑出、旋转参考、3 mm边界等。
- 文档/skill和相关源码修改前备份在 `log/w2_capture_acceptance_20261204/backup/`；随机化基线提交父仓42decd2、项目c614cb5。更早资产/编排基线也保留，用户既有robots改动不纳入本次提交。

正式命令（使用已有验收批次，首次保留原始且不导出）：

```bash
FASIM_SDG_BATCH=/home/fiveages/fasim_data/fiveages_w2/parcel_relay/w2_randomization_acceptance_20261204 \
  bash exts/fasim.replicator.sdg/scripts/sdg.sh auto \
  --robot fiveages_w2 --task parcel_relay --rounds 1 --every 10 --camera all --no-export
```

日常优先用sdg.sh菜单选择W2、parcel_relay并新建正式批次；验收批次混有失败/中止样本，不整批直接用于训练。带自动判据时必须采集其所需的joint/ee/object，简化smoke缺字段会被拒绝，应使用act_train或显式配置完整字段。
