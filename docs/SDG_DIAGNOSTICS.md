# SDG 数据诊断：模型与路径

当前交接版本使用 joint_pos_cmd → FK 生成 EE 指令，无需控制器内部采集接口。以下修复已保留，与历史 EE 参考实验无关。

### diag 的模型和相机路径

日常仍从「数据工具 → diag → 当前批次全部」进入，无需改菜单操作。

- 模型默认优先使用会话保存的 `fk_model` 快照；其次读取采集配置、批次的 `config/robot.yaml`，最后才读当前机器人配置。没有机器人身份时，不跨机器人选择缓存。旧数据没有模型快照，若使用同机器人最新缓存，会明确提示它不一定是采集时的版本。
- 新采集在 arm 时复制配置所选的 URDF 到 `raw/<run>/model/`，记录 SHA256、末端 frame、选择时点。pack 沿用这份快照。旧会话首次 pack 时可保存 pack 所用的模型，但明确标记 `selected_at=pack`，不能冒充采集时模型。复制批次交接时保留 `raw/<run>/model/`。`urdf: auto` 仍是缓存候选规则，快照不证明候选一定等于控制器实际加载的文件；需要严格一致时显式配置 `planning.urdf`。
- `planning.urdf`、`planning.cache_dir` 支持环境变量和 `~`；相对路径以所属机器人 YAML 的目录为基准。显式 URDF 不存在时报错；显式缓存目录为空时，不再悄悄换到其他目录。
- 相机首先遵守显式目录，自动模式保留原始 episode 路径，再识别 `npz/<run>` 对应的 `raw/<run>`，最后兼容 metadata 中的原会话路径。不会因为解析了 episode 的软链接，就去 `npz/<run>/frames` 找图像。
- 相机 prim 仍在任务 YAML 的 `cameras[].prim` 配置。离线 `--frames-dir` 指的是已落盘的帧目录，不会修改场景中的相机 prim。

需要复核自定义模型、迁移后数据或非标准目录时，可显式覆盖：

```bash
./exts/fasim.replicator.sdg/scripts/sdg.sh diag "$EPISODE" \
  --urdf "$PLANNING_URDF" \
  --ee-frame left=left_tcp --ee-frame right=right_tcp \
  --frames-dir "$FRAME_DIR"
```

上述 frame 名只是示例，按机器人的 planning 模型填写。也可用 `--robot <配置key>` 切换当前机器人配置，或 `--session-dir <原始会话>` 指定会话来源。普通批次不需要这些参数。

移除了“最大关节差乘固定臂长”的末端误差推算，改为显示已有 FK 指令与实测末端的实际距离。运动幅度小、亮度变化小、物体名字包含 rack 等都不能直接证明数据坏了。

相机统计补上缺帧、损坏帧、相邻完全相同图像对数；深度无效比例按总像素数计算。某一检查没有完成时，不再输出“全部通过”。退出码：0 表示已执行的完整性检查通过，2 表示发现完整性问题，3 表示 FK 或相机检查未完成。退出码 0 不代表任务成功、参考适合训练或图像曝光与物理步严格同步。
