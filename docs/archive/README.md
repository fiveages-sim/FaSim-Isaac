# SDG 历史记录

按实验先后和依赖关系排列。日期以记录内容为准，归档提交时间可能更晚。安装与日常操作请回到[现行手册](../SDG_HANDBOOK.md)。

**最近验证** · [2026-12-17 三机型回归与 W2 装配修正](SDG_REGRESSION_20261217.md)

## 早期评测与原型

11 月的采集接口、外部运控和数据集对照仅供复盘。当前任务通过项目 YAML 和内置运控接入。

- [调试问题记录（sdg 平台搭建 → 评测完成）](early-sdg/DEBUG_LOG.md)
- [G1D 话题采集 + 外部运控（评测标准流程）](early-sdg/TOPIC_CAPTURE_SETUP.md)
- [数采方案对比评测：FaSim sdg（Isaac 内部）vs lerobot_ros2（ROS 话题）](early-sdg/benchmark-vs-topic-capture.md)
- [同事数据集分析：hole_4_to_hole_3（data-collector-platform 产出）](early-sdg/colleague-dataset-analysis.md)
- [数据质量判据：为什么"图像重复"不能看全图均值](early-sdg/frame-duplication-metrics.md)
- [数据组织与批量处理](early-sdg/data-organization-and-batch.md)
- [层2.5 旁路采集 —— 使用说明](early-sdg/README_live_capture.md)
- [半自动数采：一键起编排 + 任务完成检测](early-sdg/semi-auto-collect.md)
- [sdg 数据 → ACT 训练（本文范围：采集侧）](early-sdg/ACT_TRAINING_ROADMAP.md)

## 交付与项目迁移

12 月 3 日起，试管编排迁入 fa-project-usd。迁移后的路径优先于首次交接清单。

- [SDG 交接修订与验证记录（历史快照）](migration/SDG_HANDOVER_REVIEW.md)
- [交付内容与远程分支审查（2026-12-03）](migration/DELIVERY_AUDIT_20261203.md)
- [Sinopec 项目编排迁移与合并记录](migration/SINOPEC_PROJECT_MIGRATION_20261203.md)
- [项目迁移后复检与资产能力对照（2026-12-03）](migration/SDG_POST_MIGRATION_CHECK_20261203.md)

## Unitree 试管与平台验收

先看 12 月 2 日的 G1D 检查与 G1 站立复测，再看 3 日的 TF、插管修正和 4 日的数据清理。当前表现见上方最新回归。

- [G1D 本地复测：推理与独立数据小循环](unitree/G1D_LOCAL_RETEST.md)
- [G1D 两轮 SDG 数据检查（2026-12-02）](unitree/G1D_SDG_DATA_QA_20261202.md)
- [G1 站立与一键采集复测（2026-12-02）](unitree/G1_SDG_RETEST_20261202.md)
- [G1 EE 与站立姿态实测（2026-12-03）](unitree/G1_EE_FRAME_AUDIT_20261203.md)
- [G1：TF 修复与分段插入验证](unitree/G1_TF_INSERT_VALIDATION_20261203.md)
- [SDG v1.1 交付检查：G1 / G1D 新批次](unitree/SDG_RELEASE_QA_20261203.md)
- [补充：连续采集性能排查（2026-12-04）](unitree/SDG_CAPTURE_PERFORMANCE_20261204.md)
- [补充：G1 数据与原始数据清理验收（2026-12-04）](unitree/SDG_DATA_ARCHIVE_QA_20261204.md)

## W2 采集与补采

12 月 4 日接入，6 日按 20 → 50 → 80 回合扩充。run_051 暴露自碰撞。修正四元数后追加 30 回合得到 110 回合基线。

- [W2 桌面接力接入检查（2026-12-04）](w2/collection/W2_SDG_ONBOARDING_20261204.md)
- [W2 随机化接力：数采与成功判据验收（2026-12-04）](w2/collection/W2_SDG_COLLECTION_20261204.md)
- [W2 正式第一批采集记录（2026-12-06）](w2/collection/W2_SDG_BATCH_20261206.md)
- [W2 LeRobot 抽样导出质检（2026-12-06）](w2/collection/W2_SDG_EXPORT_QA_20261206.md)
- [W2 追加30轮采集与50轮合并验收（2026-12-06）](w2/collection/W2_SDG_BATCH30_EXPORT50_20261206.md)
- [W2 本地提交、50轮归档与追加首轮中止（2026-12-06）](w2/collection/W2_SDG_ARCHIVE_RETRY_20261206.md)
- [W2 run_051：Approach 超时与自碰撞保护](w2/collection/W2_RUN051_DIAGNOSIS_20261206.md)
- [W2 修复后追加30轮与80轮数据集（2026-12-06）](w2/collection/W2_SDG_RESUME30_EXPORT80_20261206.md)
- [W2 续采前的 Isaac 启动恢复](w2/collection/W2_ISAAC_STARTUP_RECOVERY_20261207.md)
- [W2 新导出契约追加30轮与110轮合并归档](w2/collection/W2_SDG_APPEND30_20261207.md)

## W2 训练与标签

早期 80 回合策略已退役。应以四元数修正后的 110 回合训练结果为准，保留当时装配与相机设置。

- [W2 ACT 短训练与离线验证（2026-12-06）](w2/training/W2_ACT_SMOKE_20261206.md)
- [W2 ACT 正式 80k 训练（2026-12-06 启动）](w2/training/W2_ACT_80K_20261206.md)
- [W2 四元数顺序与连续性排查（2026-12-07）](w2/training/W2_QUATERNION_AUDIT_20261207.md)
- [W2 四元数配置修复与小批次训练（2026-12-07）](w2/training/W2_QUATERNION_FIX_TEST_20261207.md)
- [W2 头部相机与 EE 策略的控制一致性检查](w2/training/W2_HEAD_CAMERA_EE_AUDIT_20261207.md)
- [W2 修正后110轮数据的ACT 80k训练](w2/training/W2_ACT_110EP_80K_20261207.md)

## W2 回放与推理

12 月 7 日验证短链路后，完整任务失败。随后修复观测时间与动作交接，9 日定位控制层级差异。时标发送器实验未交付。

- [W2：EE 回放执行链路与推理基础（2026-12-07）](w2/inference/W2_EE_REPLAY_AND_INFERENCE_FOUNDATION_20261207.md)
- [W2 在线策略链路验证（2026-12-07）](w2/inference/W2_ONLINE_POLICY_SMOKE_20261207.md)
- [W2 从工作初姿开始的完整窗口策略尝试（2026-12-07）](w2/inference/W2_FULL_POLICY_ATTEMPT_20261207.md)
- [W2 策略脉冲与执行链路诊断（2026-12-07）](w2/inference/W2_POLICY_PULSE_DIAGNOSIS_20261207.md)
- [W2 执行基础修复与在线验收（2026-12-07）](w2/inference/W2_EXECUTION_FOUNDATION_FIX_20261207.md)
- [W2 第二段回跳：离线复现、时序与训练数据对照](w2/inference/W2_CHUNK1_DIAGNOSIS_20261207.md)
- [W2 观测时间与动作交接修复（2026-12-08）](w2/inference/W2_OBSERVATION_HANDOFF_FIX_20261208.md)
- [W2 训练动作与部署 EE 控制层级对照（2026-12-09）](w2/inference/W2_CONTROL_LAYER_AUDIT_20261209.md)
- [W2 带时间戳 EE 参考入口实验（2026-12-09）](w2/inference/W2_TIMED_EE_REFERENCE_20261209.md)

## 设计讨论

早期设想与已落地能力分开查。随机化以[现行 v2 配置](../sdg/SDG_RANDOMIZATION_V2.md)为准。

- [EE 指令与双足采集的后续改进建议](design/SDG_EE_AND_HUMANOID_OPTIONS.md)
- [文档归档后的开发顺序：EE 指令与 G1 操作](design/SDG_NEXT_DEVELOPMENT.md)
- [SDG 通用随机化设计提案](design/SDG_RANDOMIZATION_DESIGN.md)

## 已撤回的控制器参考实验

12 月 3 日撤回了运行实现，保留补丁、清单和原始测量。当前导出仍使用驱动目标 FK。

- [控制器内部 EE 参考采集：G1D 验证方案归档](ee_reference_20261203/SDG_CONTROLLER_EE_REFERENCE_ARCHIVE.md)
- [SDG_EE_REFERENCE_CAPTURE_V1](ee_reference_20261203/SDG_EE_REFERENCE_CAPTURE_V1.md)
- [SDG_EE_REFERENCE_V2_AUDIT](ee_reference_20261203/SDG_EE_REFERENCE_V2_AUDIT.md)
- [撤回前的实现](ee_reference_20261203/implementation-historical.md)
- [撤回前的验收](ee_reference_20261203/validation-historical.md)
