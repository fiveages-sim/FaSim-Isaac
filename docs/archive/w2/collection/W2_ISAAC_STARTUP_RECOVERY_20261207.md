# W2 续采前的 Isaac 启动恢复

## 定位范围

前一轮第27次采集成功后，Isaac 6.2.0-rc.14以Newton应用启动，在任务USDA尚未加载时，约15.57秒报“Cannot create a PhysicsScene without a USD stage”，随后持续重复Newton无有效physics scene的警告。没有`app ready`或PhysX就绪记录，故不能归因于W2抓取轨迹或导出四元数，也不能把监督脚本的统一socket超时当作socket根因。

检查本机SDK可见：`SimulationManager._on_play()`会触发物理初始化；Newton更新/步进会在尚未初始化时尝试建立模型。场景不存在或solver不匹配时，这条路径会反复输出初始化警告。原本本机`--exec`脚本先等待30次app update才停止timeline、切引擎，启动期间缺少禁步保护。

已定位到**启动阶段物理步进与stage/引擎就绪顺序的保护缺口**。旧日志无法追溯是谁发起了最早的PLAY/初始化，具体底层偶发触发源未完全复现；本次没有修改SDK，也不声称修复了Newton的所有启动问题。

## 本次处理

仅调整本次本机启动包装：

1. Kit启动参数临时加`--/app/player/playSimulations=false`，在扩展启动期间禁止物理步进。
2. `--exec`脚本入口同步停止timeline，不先等待固定30帧。
3. 确认存在有效匿名USD stage；若不存在则`await context.new_stage_async()`建立空场景。此时不加载任务USDA。
4. 调用`SimulationManager.switch_physics_engine('physx')`并读回；timeline仍停止。
5. 将`/app/player/playSimulations`恢复为`true`，写PhysX就绪记录。
6. 确认SDG socket，然后加载W2 `room.usda`、Play，验证内部控制器与clock。

脚本记录`script_entered → empty_stage_ready → switching_engine → physx_ready`各阶段及PID；监督脚本分别报告bootstrap/PhysX阶段与socket阶段超时，不再统一归为socket故障。依然使用`run.sh --yes --cpu 0 --physics newton --kit-profile newton-physx`，W2实际采集物理引擎为PhysX。

这不是通过加长超时等待异常自行消失。`playSimulations=false`只用于启动保护，必须在PhysX就绪、打开任务之前恢复；否则Play后没有正常物理推进。场景/编排/运控参数均未改变。

## 实际验证

- 两次冷启动均完整通过保护流程，均读回PhysX，均先于任务加载。
- 两次启动后`joint_state_broadcaster`、`ocs2_wbc_controller`、左右gripper controller均active，clock持续推进，22个运控关节反馈有效。
- 对应`isaac-restart-09.log`、`isaac-restart-10.log`未再出现上述两条无stage/无solver警告。
- 接续同一批次run_028–030，随机化序号113–115；3/3通过，新增2,901帧，单轮76.46、77.60、87.16秒，采集错误0，原成功/安全判据未放宽。
- 新批次累计30轮、28,638帧，随后进入独立的导出/合并验收流程。
- 采集完成后正常STOP、关闭本任务Isaac；`config/fa_sim.local.conf`已与本次备份逐字节一致。

证据目录：`log/w2_resume3_to110_20261207/`，含`physx_bootstrap.py`、`supervisor.py`、两份`bootstrap-<PID>.json`与原启动配置备份。原27轮和后续3轮的统一进度、监控/质检文件仍在`log/w2_append30_to110_20261207/`。未重新执行已完成的27轮，也未重置随机化状态。

## 归档阶段的残留socket

采集后Isaac正常退出，但`~/fasim_data/.runtime/capture.sock`仍在。`raw-clean`首次因此报“正在采集或状态不明”，尚未删除任何RAW。这与之前启动前无stage的异常是两件事。

核实本机无Kit进程、30个session均为`written`、目标Unix socket连接明确返回`ECONNREFUSED`，复核socket inode未变化后，仅删除该失效socket，再执行正式`raw-clean`。没有跳过空闲检查、来源哈希、全量数值/视频校验。不能仅因为socket文件存在就认定采集仍活跃，也不能对连接正常的socket这样处理。证据为`stale-socket-cleanup.json`和`raw-clean-before-socket-cleanup.log`。
