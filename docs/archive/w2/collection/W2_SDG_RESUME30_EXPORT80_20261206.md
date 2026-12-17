# W2 修复后追加30轮与80轮数据集（2026-12-06）

## 编排修复与采集

左手 Approach 自碰撞保护的诊断、原布局复跑和两轮修复验收见 [run_051 记录](W2_RUN051_DIAGNOSIS_20261206.md)。仅项目 YAML 新增左臂外侧朝下准备姿态；所有原任务块、到达容差、8秒阶段上限、3 mm几何成功标准保持不变。未修改 SDG/WBC 公共代码、lerobot_ros2 子模块、G1/G1D 配置。

原批次 `fiveages_w2/parcel_relay/w2_parcel_relay_001_20261205` 追加 **run_052–run_081，30/30成功，28,408帧**。原失败run_051不计入；三轮独立诊断采集不混入正式训练集。新布局episode_index为56–85，接续原51失败布局的55，未因重启重置序号。

- 全部capture_errors=0，原始帧数量与会话一致，完整回合与trimmed均打包。
- 双工具轴线监护全程最小间距196.177 mm，未触发140 mm阈值；这属于采样包络监护，未新增pad碰撞体。
- 每轮以冻结planning URDF复算实测/指令关节的8组配置碰撞对；最小采样指令间距80.035 mm，没有保护停机或阶段超时。这不等于完整环境/工具的连续碰撞证明。
- 原始帧逐帧重算顺序成功判据，全部与在线证据一致；中央最大对齐误差2.642 mm，最终最大2.401 mm。
- 单轮采集耗时80.1–107.8s，合计2713.7s（不含重启及后处理）。第4/8/12/15/19/23/27轮后因速度下降重启；每次先实际切PhysX并读回，再加载room、Play、验证四个控制器active和时钟/关节反馈。
- run_052、066、081用正式SDG diag抽查；关键阶段head相机联系图在证据目录。编排成功标签、FK/字段健全性与视频有效性分别检查。
- 个别监护节点退出时仍见已知rmw_zenoh_cpp SubscriberCallback日志；退出码0、原始数据及下一轮启动正常，未在本次修改通信代码。

结束后timeline已STOPPED、SDG armed=false，临时启动注入逐字恢复原配置。证据：`log/w2_resume30_after_run051_20261206/`，批次根`collection_report_to80.json`及配置快照`config/parcel_relay.after_run051.yaml`。

## 导出与归档

批次内保留三份正式LeRobot：

| 目录（均位于批次 `lerobot/` 下） | Episodes | Frames |
|---|---:|---:|
| `w2_parcel_relay_50ep_20261206`（原数据，未改动） | 50 | 44,998 |
| `w2_parcel_relay_runs052_081_20261206`（新增） | 30 | 28,408 |
| `w2_parcel_relay_80ep_20261206`（合并，训练使用此版） | 80 | 73,406 |

使用SDG正式export、20fps、ee_absolute_gripper（16维action）、32维state、三路640×480 RGB，保留完整回合。新增全部28,408行独立复核：EE指令/观测、物体坐标与配置坐标转换一致，关节state不变；左右夹爪闭合标签分别8,943和6,398帧，与原始指令一致。四元数模长最大误差1.192e-7；帧索引、时间轴及有限数值检查通过。

合并使用已安装LeRobot的官方aggregate_datasets API，未修改lerobot_ros2。全部73,406行数值与源数据一致；16对源/目标视频文件SHA256完全相同，每回合视频时间区间不变，未重新编码。新增30轮和合并80轮均通过SDG export-check（官方loader、首/中/末图像、前2000行健全性）；80轮保存原50轮和新增30轮的raw来源及导出契约。原run_051不纳入，episode索引仍为连续0–79。未训练或验收ACT策略。

SDG raw-clean先逐值核对新增全量数据、逐帧解码三路视频与RAW比较，再复查文件指纹并清理。各相机均28,408帧有效，最大RGB MAE：body_lower 2.331、body_upper 2.389、head 3.414，均低于8。只删除run_052–081的RAW/NPZ，释放209,940,648,773字节（195.52 GiB）。编号水位81，随机化下一个episode_index为86；原失败run_051保留，之后不能按RAW目录剩余数量重新编号。

核验记录：批次 `archive_checks/20261206_181921_608475.json`；清理记录：`archive_records/20261206_182132_949375/cleanup.json`。会话、动作日志、模型快照保存在归档记录，布局保存在 `archive_layouts/run_052.json`–`run_081.json`。LeRobot是训练归档，不含原始深度等未导出字段，不能把它当无损RAW备份。

三轮手动固定布局诊断数据另在忽略路径 `log/w2_run051_diagnosis_20261206/` 中管理，不混入上述训练集。附加整理脚本曾错误假定 `auto --skip-randomize` 会生成每轮 `randomization_layout.json`；已核对三轮首帧parcel/两目标位置与保存的固定布局误差均为0，并单独记录映射到 `archive_layouts/fixed_run051_layout.json` 的证据。没有伪造自动生成的manifest或修改原始会话，也没有因此改平台代码。诊断归档的最终状态见同目录的归档记录及主证据目录 `finish-progress.json`。


诊断归档收尾已完成：3 episodes / 2,956帧保存为诊断批次 `lerobot/run051_validation_3ep`，带 `VALIDATION_ONLY.json`，不在80轮训练集内；经SDG同样的数值/视频/官方加载核验后清理诊断RAW/NPZ，另释放20.35 GiB。正式新增30轮与诊断合计释放215.87 GiB；正式批次RAW只保留失败run_051。附加整理错误及恢复过程保留在证据目录，最终 `finish-progress.json` 为complete。

资产子模块本地修复提交：`fe9139f`（左臂准备姿态与项目验收文档）。未推送。
