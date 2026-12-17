# G1D 两轮 SDG 数据检查（2026-12-02）

数据：`~/fasim_data_handover/g1d_retest_20261202_01/unitree_g1d/sinopec_test_tube/run_001`、`run_002`。原始帧未修改。工具测试使用 `/tmp/g1d-sdg-qa/` 副本，导出到 `/tmp/g1d-sdg-qa/lerobot`；临时目录不是长期训练数据存储位置。

## 第一轮为何误判

`live_capture.arm_capture()` 创建了本轮 `obj_views`，但初始化完成检测器时却查 `_S['obj_views']`。该全局状态在后面才更新，因此第一次采集读到空集合，禁用了检测器；下一轮才借用了上一轮的物体集合。两轮 session 分别记录 `done_checker=null` 和正常检测器，吻合这一缺陷。

修复为校验本轮局部 `obj_views`，不改成功阈值。冷启动、切换任务、上一轮有而本轮缺物体三个回归测试通过。当前 Isaac 缓存了已导入的采集模块，下一次验证首次采集前应重启 Isaac。此次没有额外新采一轮，因此冷启动修复的验证是回归测试加原始帧离线复判，不称为已实采验收。

同一判据逐帧重放结果：

| 会话 | 帧数 | 首次成功帧（从0开始） | XY偏差 | dz | 倾角 |
|---|---:|---:|---:|---:|---:|
| run_001 | 653 | 458 | 5.18mm | −99.34mm | 4.09° |
| run_002 | 648 | 453 | 14.33mm | −98.00mm | 9.35° |

均连续8帧满足原有25mm／−60mm／30°阈值。已将原 run_001/session.json 的 stop_reason、done 修正，并写 completion_recheck 溯源；原记录备份为同目录 `session.before-completion-recheck.json`。done_checker=null 保留其在线检测未启用的事实，不能伪造为当时启用了检测。

另修复 auto 汇总文字：`ok` 表示采到数据，`task_success` 表示任务判据成功；现在分别统计，避免前面报失败、结尾又报2/2成功。

## 数据质量

- 1301个原始帧文件均可读，帧编号连续。两轮各32关节、三路640×480 RGBA、三路深度，图像格式一致。
- 仿真采样周期50ms，即20Hz；全部已打包数值数组有限，无NaN/Inf。深度全部有限。RGB无整段冻结，联络图可见抓取、交接、插入及收尾。
- 动态末端与规划URDF的实测FK一致到毫米级；run_001均值约0.8mm、最大约1.6mm。指令与实测末端约7mm平均差是控制跟踪残差，不能混淆两种标签。
- LeRobot导出：2 episode、1301帧、32维state、16维末端绝对位姿及双夹爪action，20fps。四元数范数为1，夹爪值为0/1，两侧均有开合。PyAV实际加载与解码通过。
- 当前 export 读原始 frames 并配合完整 episode.npz，不会因为存在 episode_trimmed.npz 就自动裁剪导出；所以导出是1301帧，而不是585+578帧。手工批量 export 只过滤采集损坏，不保证过滤任务几何失败；先筛选任务结果。

## 工具验证与修复

| 工具 | 结果 |
|---|---|
| info | 两轮会话读取通过 |
| pack | 两轮重新打包通过，t、关节实测/指令、双臂指令FK与原包一致 |
| trim | 修复遗漏joint_pos_cmd；实测585帧裁剪结果与源指令逐项一致，另有独立回归测试 |
| diag | 修复将“接近量不足50mm”当数据错误；该任务相关启发式改为提示，完整性检查仍保留 |
| fk | 两轮FK检查通过 |
| shots | 两轮三相机联络图生成，抽看头部及腕部图像无黑屏/明显错位 |
| export / export-check | 完整导出，LeRobotDataset + PyAV加载和数值检查通过 |
| bench | 会话指标输出通过 |
| live / fk-diag | 在线静止2帧及运动40帧回放通过；运动段相对采集末端平均差左1.6mm、右5.2mm，右最大14.6mm。不是完整任务回放成功率验收 |
| describe | 修复shell转发解析器后读取G1D任务配置通过 |
| render / record | 同一入口错误已修复，help解析通过；本轮未额外启动独立Isaac做离线渲染/旧HDF5采集 |

在线回放使用测试副本，选择joint_pos_cmd并指定restore-cm恢复运控；物体会被回放工具复位，下一轮采集前按正常随机化流程恢复。完整工具日志、图像和测试导出在 `/tmp/g1d-sdg-qa/`。

代码检查：4个回归测试通过，修改Python可编译、shell语法检查及git diff --check通过。全部改动未提交。

## 下次快速复测

重启Isaac、打开G1D场景并Play后，沿用独立测试目录再采一轮。检查session里的done_checker不再为null，并比较task_success和实物结果，不仅看auto汇总的采集轮数。

```bash
cd ~/FaSim-Isaac
./tools/sdg-local-test.sh auto --robot unitree_g1d --task sinopec_test_tube --rounds 1 --every 10 --camera all --no-export
# 将下列路径替换成刚生成的新run
./tools/sdg-local-test.sh info /path/to/new_run
./tools/sdg-local-test.sh diag /path/to/new_run/episode.npz
./tools/sdg-local-test.sh shots /path/to/new_run --camera head --cols 5 --rows 3
```
