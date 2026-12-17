# 附加模块：排障与本机验证

仅在主线验收不通过或用户要求质量检查时读取。不将本机历史修复当成每个机器人都必须执行的步骤。

## 正式入口与调试包装

正式命令为 `exts/fasim.replicator.sdg/scripts/sdg.sh`。`tools/sdg-local-test.sh`仅是本机G1D隔离路径的包装，不是SDG依赖。新机器通过菜单配置共享路径并新建采集批次；不能因包装脚本存在就让所有用户运行它。

## 运控退出

持续观察/fsm_state，区别从未进入OCS2与2→3→2保护退出。后者先查实际info/URDF、自碰撞和其他指令源，不持续重发3。G1D历史肩部碰撞对误触发见 [复测记录](../../../../docs/archive/unitree/G1D_LOCAL_RETEST.md)；不要把G1D碰撞对替换套给G1。

## 数据成功与数据完整性

先看session.json的done_checker是否为空；首轮为空、后续正常曾由初始化误读上一轮obj_views导致。修复应使用本轮对象集合，不调松几何阈值。对历史样本可复放原判据，备份元数据并记录重判来源，不伪造当时启用了检测。

采集完成、任务几何成功、数据可训练分别记录。参考 [两轮工具验收](../../../../docs/archive/unitree/G1D_SDG_DATA_QA_20261202.md)：info/diag/fk/shots用于质量检查；trim保留joint_pos_cmd；export读取完整frames，不自动采用trimmed文件；先筛选成功会话，再独立目录导出并export-check。诊断的接近距离只是提示，不作为通用任务成功标准。

自动采集的 `ok` 表示保存完成，`task_success` 才是任务判定。菜单已分开统计；motion.log 随 run 保存。编排异常会返回非零，但正常退出仍不能证明物理成功。SDG 不根据任务失败改动作或停止批次，旧 failure_recovery 不再生效；HOME 由编排负责。G1 的反馈纠偏失败继续计划动作，最后连续帧判定结果。

## G1验收边界

按 [双足专章](humanoid.md) 启动唯一站立runner；先验内部运控，再验编排/SDG。目标若只是跑动作与采集，插管失败不能误写成基础设施失败；也不能因此宣称任务成功。基础复测见 [G1复测](../../../../docs/archive/unitree/G1_SDG_RETEST_20261202.md)，后续坐标／倾斜测量见 [12月3日审计](../../../../docs/archive/unitree/G1_EE_FRAME_AUDIT_20261203.md)。后者是历史诊断。TF 时间轴已修复；最新反馈插入与四轮数据验收见 [验证记录](../../../../docs/archive/unitree/G1_TF_INSERT_VALIDATION_20261203.md) 和 [交付数据检查](../../../../docs/archive/unitree/SDG_RELEASE_QA_20261203.md)。世界目标持续保持仍未实现，不因小批量成功就宣称晃动已解决。

图像完整性筛选已支持状态-only、单相机及不同相机尺寸；按每路元数据校验，不要求三路同尺寸。跨 episode 的同名相机尺寸仍须一致。

## 当前 FK 诊断与历史实验

当前交接版本使用 joint_pos_cmd 经 FK 生成末端指令，不要求运控新增采集接口。diag 优先会话模型快照，支持显式 URDF、末端 frame 和帧目录；检查未完成不能报告全部通过，见 [诊断说明](../../../../docs/sdg/SDG_DIAGNOSTICS.md)。

控制器内部 EE 参考方案已撤回并归档，只有用户明确要求重新研究时才读 [实现与验证归档](../../../../docs/archive/ee_reference_20261203/SDG_CONTROLLER_EE_REFERENCE_ARCHIVE.md)。不要把历史 controller_reference 配置、重编实验库或时序探针加入日常部署流程。

## 连续采集变慢

先查本轮证据，不把历史“每轮累积 render product/annotator”的推测当作现状。当前 G1 三轮已复用这些对象；另发现逐帧 XformPrim 对照读取与 SDK 回调闭包的资源保留路径，尚未做修复后的 A/B。详见 [性能诊断](../../../../docs/archive/unitree/SDG_CAPTURE_PERFORMANCE_20261204.md)。不要直接销毁与 ROS 相机可能共享的 render product，也不要为采样擅自退出站立 runner。
