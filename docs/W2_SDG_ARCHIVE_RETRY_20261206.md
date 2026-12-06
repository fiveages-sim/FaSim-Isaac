# W2 本地提交、50轮归档与追加首轮中止（2026-12-06）

后续：run_051 的自碰撞保护原因及修复验收见 [诊断与补采记录](W2_RUN051_DIAGNOSIS_20261206.md)。本页保留首次失败并停止时的历史状态。


## 已完成

- 父仓本地提交 `d550989`：配置化夹爪/EE导出、相关测试、PhysX流程及50轮验收文档。项目子模块本地提交 `3fd6fe3`：W2导出配置和接入记录。未推送、未切分支；robots已有改动保留。
- 对原批次run_001–run_050执行正式 `sdg.sh raw-clean --apply --yes`。全44,998帧数值、三路各44,998视频帧、RGB对应关系和LeRobot回读均通过；三路最大RGB MAE分别2.331、2.450、3.335/255，低于8/255门限。
- 清理上述50轮raw/npz完成，释放332544662141字节（309.71 GiB）。50轮LeRobot未改动，批次编号水位保存50；session/motion/model与删除记录由平台保存在archive_records，另保留archive_layouts中的小型随机化清单。
- 数据集：`/home/fiveages/fasim_data/fiveages_w2/parcel_relay/w2_parcel_relay_001_20261205/lerobot/w2_parcel_relay_50ep_20261206`。验证凭据：`archive_checks/20261206_160702_677751.json`；删除记录：`archive_records/20261206_161047_295977/cleanup.json`。历史QA与先前文档的“原始帧保留”描述的是本次清理前状态，当前以此归档记录为准。

## 新增第一轮失败，按用户要求停止

计划继续30轮并合并80轮；实际仅尝试run_051，未新增成功回合，未创建30轮增量或80轮合并数据集。启动顺序已确认：run.sh newton-physx → 切PhysX并读回 → 加载room → Play → 四个内部控制器active/时钟和关节正常 → SDG auto。原编号、随机化进度正确延续：seed=20261204，episode_index=55。

右手提起、中央对齐释放完成，中央误差1.818 mm；到第12/18块single_arm.pick（左手）的第一阶段Approach时，日志报告：

```
TaskQ pick timeout [TaskQ-Pick-1-Approach]: left_arm(pos_dist=0.1348, ori_dist=0.0349, elapsed=8.05s)
```

监督程序立即终止本轮编排、停止采集并Stop仿真，未继续夹取。保存750帧，capture_errors=0，stop_reason=manual（外部监督中止），done=null，未进入打包。该位置误差约13.48 cm；尚未定位是IK、目标/反馈或其他运控原因，不能仅凭超时认定应放宽判据。未修改编排、运控或业务代码，未重试失败布局。

失败数据保留在raw/run_051，并增加现有`.capture_failed.json`标记以排除后续训练导出；session和原始帧不改。最后SDG armed=false，未遗留编排/监督进程，仿真已停止，临时--exec启动注入撤销，本机配置恢复为修改前字节内容。

## 后续与证据

先复核该固定布局的左手Approach，再决定续采；遵守此前“任务失败/重启异常就停，不现场改代码”的约定。现有50轮LeRobot仍可独立使用，不能将仅含run_051的raw目录重新export当作完整数据集。

后续若追加成功，须将新数据独立导出，通过验收后用官方LeRobot聚合接口合并已有50轮，保留SDG导出契约和来源；合并核验通过后再清理新RAW。当前只准备了操作脚本，没有执行或验收合并。

本次证据：父仓忽略目录 `log/w2_expand80_20261206/`，包括cleanup-first50.log、batch-progress.json、PhysX启动记录、round-01.log/jsonl/result、final-status与配置备份。无训练或策略推理。
