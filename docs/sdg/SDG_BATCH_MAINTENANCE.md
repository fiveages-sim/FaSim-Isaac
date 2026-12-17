# 批次维护与 2026-12-03 数据整理

## 日常操作

正式 sdg.sh → 机器人 → 任务 → 批次 → 数据工具 → **批量处理 / 多选删除 / 删除整个批次**。

支持整批或多选 pack、trim、info、shots、diag、FK、bench。每轮独立执行，失败不冒充成功，结果写入批次 tools_时间.json。诊断/FK 前需 pack；已裁掉原始帧的历史会话禁止批量重新 pack/trim，以免损坏完整历史产物。

删除选中会话时列出名称，输入 DELETE 才执行，删除 raw/run_NNN 与对应 npz/run_NNN。删除整个批次需输入 DELETE 加批次名，包含 raw、npz、lerobot 全部内容。仍在采集或无法确认运行状态时不执行删除。删除不可恢复，不因 done=false 自动删除：任务失败样本仍可能有诊断价值。

编号按最大已用编号向后递增；通过菜单删除最高编号或全部 run 后，批次的 .run_high_water 仍保留编号上限，不补洞、不重排。绕过菜单直接手动删除目录无法保证这一记录更新。不支持多个采集进程同时往同一批次写数据。

删除 raw 不会修改已导出的 LeRobot 数据集；要排除这些轨迹，应另导出新数据集并重新验证，不能直接删除 parquet 中的某一段。新电脑没有散落 run 时不显示兼容入口，不需要理解“旧数据”。

## 补充：连续采集参数与训练数据归档

- 任务级相机 prim、每路分辨率在 `configs/<robot>/tasks/<task>.yaml`；采集预设在同文件 `capture_presets`。批次 `batch.json` 的 settings 保存默认 preset/every/camera/rounds；批次 config 副本用于溯源，运行仍读取当前任务配置，实际值以 session.json 为准。
- 快捷“一键数采”会询问本次轮数，采用当前批次采样默认值。高级 auto 的参数单独填写，不自动继承快捷入口全部默认项。同一批次内连续多轮；改变相机集合、尺寸、采样间隔或动作语义时另开批次。混合分辨率任务不要填写会覆盖全部相机的全局 width/height。
- 正常轮间只结束本轮记录、处理数据、随机化并开始下一轮，保持 Isaac Play。全部动作及 HOME 来自编排；任务成败只作标签。连接/TF/配置等执行故障仍需报告，不能理解成任意编排异常也保证执行完毕。
- 双腿人形若依赖独立站立策略，整批期间一直开启；不要因单轮失败退出 runner，也不要在轮间 Stop/Play。SDG 不管理站立策略。用户 Ctrl+C 中断 SDG 后不启动下一轮；需要重启仿真时由用户协调站立会话与场景。性能排查见 [连续采集诊断](../archive/unitree/SDG_CAPTURE_PERFORMANCE_20261204.md)。

新入口：**数据工具 → 批量处理 → 清理已导出原始数据**。选择会话与本批次 LeRobot 数据集后，先完整验证，再输入 DELETE 执行。参数化入口 `sdg.sh raw-clean --batch <批次> --dataset <数据集> --runs run_001 run_002` 默认只验证；加 `--apply` 才进入删除确认，脚本另加 `--yes` 才跳过该确认。

此功能与“删除选中会话”不同：需要新版 export 生成的 `meta/sdg_sources.json`。按顺序核对来源、全部数值帧、所有视频帧数/尺寸及 RGB 编码差异，并实际用 LeRobotDataset 回读；验证通过才生成 archive_checks 报告。删除前再次检查采集状态和源/目标 SHA256，防止清理未导出、改动后或损坏的数据。历史无来源清单的数据集默认拒绝清理，应重新导出并验证。暂不支持 `--no-videos` 的 image 数据集清理，不以未实现的检查冒充通过。

删除范围为所选 `raw/run_*` 和对应 `npz/run_*`；保留 LeRobot、批次配置、验证报告、编号水位，以及 archive_records 中的 session.json、motion.log 和模型快照。删除记录允许追溯来源，编号不回退；不会自动扩大到失败轮或其他批次。

**训练格式不是无损 RAW 备份。** RGB 视频有损编码；深度、相机内参/外参、逐帧墙钟、Xform 对照等不一定导出。选择 EE action 时 FK 指令保存在 action，但原始 joint_pos_cmd 不会完整保留，删除 NPZ 后也不能重新选择动作语义或重算 FK。界面列出未逐值保留的 RAW 字段；需要这些字段继续调试时应保留原始数据。

本机 G1 三轮实验数据的完整核验、实际清理及删除后训练加载结果见 [2026-12-04 验收记录](../archive/unitree/SDG_DATA_ARCHIVE_QA_20261204.md)。

## 本机历史归档

归档位置：`~/fasim_data/unitree_g1d/sinopec_test_tube/archive_g1d_tube_v2_80k/`。

- 保留 131 个来源 run，原编号不改。130 条完整 joint_pos 与 v2 的 observation.state 序列逐值匹配；episode 0 对应 run_042，其历史仅剩 8 个原始采样帧，8 点全部一致。
- 不按编号段强行划分所谓“两批”。本次按实际用于 v2 训练的数据集合归档，episode→原 run 映射保存在 migration.json。
- 完整 v2 数据集存入归档的 lerobot/g1d_tube_v2，旧 `~/lerobot_datasets/g1d_tube_v2` 是兼容链接，现有推理命令继续有效。80k 策略保留在原 act_runs 下。
- 删除 51 个未匹配训练来源的旧 G1D run、14 个散落旧 G1 run，以及此前隐藏归档中的旧 G1 run_009/015/016。当前 G1/G1D 新批次不动。
- 这次归档不是重新生成数据：历史 raw 很多已经稀疏裁剪，不能恢复被删原始帧。配置快照为整理当天配置，不声称是训练时配置；训练数据及保留的 session.json 才是历史依据。

## 新批次检查

| 批次 | run_001 | run_002 | run_003 |
|---|---:|---:|---:|
| G1D / 20261203_160350 | 655 | 651 | 636 |
| G1 / 20261203_163522 | 586 | 575 | 591 |

逐帧读取 3694 个原始 NPZ：文件数与记录一致，capture_errors=0，数值无 NaN/Inf，sim_step 间隔均为 10。完整 episode 的关节实测、关节指令、左右 FK 末端指令形状正常；裁剪文件保留关节指令。G1D 三轮均记录 task_completed；G1 第一轮 task_completed，后二轮 manual，不能据此认定 G1 三轮任务均成功。本次没有人工逐图评判画面或重新在线运行机器人。
