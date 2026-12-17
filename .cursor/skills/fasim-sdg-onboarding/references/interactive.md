# 环境验收后的交互操作交接

开发者已通过资产、运控和编排验收时，交付菜单操作流程，不要求重新安装或手写全部命令。完整步骤在 [handbook 第 6、8—10 节](../../../../docs/SDG_HANDBOOK.md)，可逐步测试的清单在 [交互验收](../../../../docs/sdg/SDG_INTERACTIVE_BATCHES.md)。

1. 从 FaSim 根运行 `./exts/fasim.replicator.sdg/scripts/sdg.sh`，选择机器人 → 任务 → 新建／已有批次。单任务自动选中；确认项目 motion workspace。任务注册依旧由 YAML 完成，菜单不生成机器人适配代码。
2. 新建批次填写数据根、名称、preset、every 和轮数。正式训练采集用 act_train；smoke 单独成批。批次分 raw/npz/lerobot，配置副本只是溯源，运行仍读取当前任务 YAML；实际参数以 session.json 为准。
3. 环境自检 → 一键起编排／只预检 → 初态快照与随机化 → 一键数采。快捷一键数采保留 raw、不自动导出；高级 auto 使用 CLI 自己的默认值，首次启用 no-export，不能把两种入口默认行为混写。
4. 数据工具 → 单轮或批量 info/pack/trim/shots/diag/fk。先看数据完整、图像和动作语义，再看成功标签。重复打包前检查原始帧是否已裁剪。
5. 数据工具 → export → 当前批次或单轮。G1D v2 参考需明确选 ee_absolute_gripper，菜单默认 absolute 并不是该基准语义。输出放当前批次 lerobot，之后通过全部命令／export-check 加载验收。
6. 失败轮可显式确认删除，多选／整批删除见 [维护说明](../../../../docs/sdg/SDG_BATCH_MAINTENANCE.md)。菜单删除保留编号水位，不重编号；不会反向移除已导出数据集中的 episode。整个批次删除包括其 lerobot 产物。

单独“采集”只录制，“一键起编排”只执行动作；结束采集不终止独立编排，退出菜单也不保证后台进程结束。回放、编排、推理不能同时写目标。G1 先运行站立策略，不能用 SDG 代替它。

辅助回放使用当前 robot/task 的 replay 配置，不从采集 preset 猜测话题或控制权。先 `live <episode.npz> --drive ee|joints --check` 做离线检查；G1 保持腿部策略。关节模式默认只暂停配置列出的上身控制器，结束后需恢复运控才能继续 EE/采集。EE 仍是关节指令 FK，不宣称复现原始编排全部消息；已提供 G1、G1D 和 W2 配置，在线验收与操作见 [回放补充](../../../../docs/sdg/SDG_REPLAY.md)。

批次临时输出根与控制 socket 分开，改批次输出无需重启 Isaac；持久路径配置写 config/sdg.local.json，保存后重启菜单和受影响的 Isaac。环境变量和 fa_sim.local.conf 的旧覆盖要先清点。配置不移动数据，不提交本机绝对路径。

菜单选择不传播到另一个独立 shell。需要 CLI 继续同一批次时显式指定该批次环境（FASIM_SDG_BATCH）并核对实际 --out；不设批次的旧 CLI 仍可能写任务根 run_NNN。不要将它当作当前菜单批次。

训练和策略推理用 handbook 第 11—12 节独立入口。全部命令菜单提供参数引导，部分路径仍需输入；不能宣称所有操作均为无参数点选，或菜单入口存在即已运行验收。

一键数采结束后分别读取“采集/保存完成”和“任务判定”。失败轮没有自动删除；详情在 run 内 motion.log、session.json 和批次 collection_*.json。动作与 HOME 均由编排文件决定；SDG 只在整轮结束后判定，失败轮保留且继续到指定次数。旧 failure_recovery 不再生效。用户中断才停止（基础设施故障可显式选 --stop-on-error）；站立 runner 不随批次退出。

## 补充：参数与连续运行

每路相机尺寸/prim 和 preset 在任务 YAML，批次 settings 保存默认采样参数；实际值检查 session.json。改变相机集合、尺寸、every 或 action 语义时新建批次，混合尺寸任务不要用全局 width/height 覆盖。正常轮间保持 Isaac Play；依赖站立策略的双腿人形保持独立 runner，不因失败轮或批次收尾主动退出它。

批量工具新增“清理已导出原始数据”：先验证 LeRobot 来源、全部数值和视频，再确认删除所选 raw/npz，保留 LeRobot 与追溯记录。它不是无损备份；深度、相机参数、原始关节指令等是否保留取决于导出格式，删除后不能重算 FK。详细操作与限制见 [维护补充](../../../../docs/sdg/SDG_BATCH_MAINTENANCE.md)。
