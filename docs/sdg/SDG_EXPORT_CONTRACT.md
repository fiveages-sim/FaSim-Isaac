# 配置化 LeRobot 导出语义

新增 opt-in `export.schema_version: 1`。未配置任务继续旧导出行为；G1/G1D 配置不变。采集原始帧、FK episode.npz 均保留 USD world，不原地修改历史数据。无需修改 lerobot_ros2。

## 新任务配置

在 `configs/<robot>/tasks/<task>.yaml` 增加：

```yaml
export:
  schema_version: 1
  grippers:
    left:
      joint: left_gripper_joint
      position_at_zero: 0.0       # 实际指令关节的闭合端点；不是观测夹持位置
      position_at_one: 0.038372   # 张开端点；示例数值不能套用其他夹爪
    right:
      joint: right_gripper_joint
      position_at_zero: 0.0
      position_at_one: 0.038372
  pose_frame:
    source: usd_world
    target: world                # 部署接收 Pose 的坐标系，不是仅重命名
    reference_prim: /World/robot/motion_world_origin
```

`reference_prim` 是**回合内固定、非刚体**的运控原点 Xform；必须核对其轴向、原点与实际运控一致，不能直接拿会随底盘移动的 base_link 代替。采集开始用 USD 读取，不创建刚体、不改变物理 schema，解析后的 `target_in_source` 和配置冻结在 `session.json.export_config`。跨回合不一致时禁止混导。移动坐标系、逐帧 TF 暂不支持。

也可直接配置固定 `target_in_source`，格式见下。它表示目标坐标系在源坐标系中的位姿，单位米、四元数 wxyz。换机器人位置后应更新固定值，或使用已正确随资产摆放的 reference_prim。

默认按到两个显式端点的距离生成 0=闭合、1=张开，支持反向关节。不依赖首帧或该回合是否同时出现开/合；常闭回合保持 0。只有控制器有独立闲置值时才增加 `idle_position`、`idle_tolerance`（默认1e-6）、`initial_state`（默认1=张开），闲置保持上一状态。idle 不允许与端点重合；RG75 零位就是闭合，不能再当 idle。显式配置缺关节、非有限数值、无效四元数、拼错字段立即失败。

### 接触后限力的二值夹爪

若编排只发全开和闭合两种命令，且接触后驱动目标会停在中间位置，可给 `grippers.left` 和 `grippers.right` 分别设置 `open_tolerance`。其单位与关节位置一致，必须大于 0 且小于半行程。闲置区间仍优先保持上次状态，不能与全开区间重叠。其他样本仅在 `abs(joint_pos_cmd - position_at_one) <= open_tolerance` 时标 1，其余标 0。部分张开也是有效动作的任务不适用。

W2 接力任务的 RG75 全开为 0.038372 m，`open_tolerance: 0.0001`。启用力反馈时，抓住方块后的目标约为 0.02317 m，超过两端点中值 0.019186 m。此时按最近端点会误报张开。验收时从 `session.json` 的 `done.stages` 取帧号，对照导出动作列。右手提起和左手提起时对应夹爪应为 0，中间释放时右爪应为 1，最终两爪均为 1。仅统计全程 0/1 占比容易漏掉此错误。

新配置仅随新采集冻结。历史快照不自动改写，不能用新 YAML 覆盖旧快照。升级运控或仿真启动代码后先采单轮核对，发现误标的旧导出应隔离，保留原始帧。

## 历史数据补充

旧会话没有配置快照时，使用独立 YAML（根节点直接是导出配置，不包 `export`）：

```yaml
schema_version: 1
# grippers: ... 同上
pose_frame:
  source: usd_world
  target: world
  target_in_source:
    position: [0.05, 0, 0]
    quaternion_wxyz: [1, 0, 0, 0]
```

通过正式入口 `sdg.sh export <raw或抽样目录> --export-config <文件> --action-space ee_absolute_gripper ...`。离线导出不会查询当前场景，也不偷偷读取已被修改的当前任务配置。历史固定值须来自对应录制场景的证据。新旧会话合并时可以传同一份补充配置，但不得与新会话的快照冲突（位置/旋转数值容差1e-6；忽略 reference_prim 路径来源差异）。不配置与配置的数据不允许静默混导。

W2 首20轮对应项目 `sdg/export.yaml`；任务注册配置用 `motion_world_origin` 实时解析快照。核心代码无 W2 判断或 5 cm 常量。

## 可选的绝对动作四元数连续化

新配置为同一 schema_version 1 的可选扩展；省略时不改变旧导出数值，G1/G1D 配置不启用。W2 parcel_relay 的**未来采集**已启用：

```yaml
export:
  schema_version: 1
  quaternions:
    mode: continuous
    initial: largest_component_positive
  # grippers / pose_frame 仍按任务配置
```

处理范围仅为 `ee_absolute` / `ee_absolute_gripper` 的 action 四元数；不自动改 observation.ee、物体位姿、原始帧或 FK NPZ。其他 action_space 搭配此策略会报错，避免配置被静默忽略。先执行参考系变换，再逐回合、逐末端处理符号，最后按 xyzw 写 action。首帧选绝对值最大分量为正，平局按 wxyz 顺序；后续与前帧点积为负时整体取负。只翻号、不归一化掩盖坏数据；非有限或范数偏离 1 超过 1e-3 时失败。不能逐帧强制 w 为正。

策略随 export_config 冻结到新 session，并记录在导出元数据的 contracts 中。已有会话快照继续严格防覆盖，不能用新策略偷偷覆盖旧快照；不同策略不得混导；后续采集宜新建批次，避免与旧快照混合。项目原有 `sdg/export.yaml` 是历史坐标／夹爪契约，保持原样。

### 原始数据已清理：派生新 LeRobot 版本

```bash
env -u PYTHONPATH ./exts/fasim.replicator.sdg/scripts/sdg.sh derive-lerobot \
  /path/to/original_lerobot_v3 \
  --out /path/to/new_lerobot_v3 \
  --export-config /path/to/quaternion_continuity.yaml \
  --lerobot-python /path/to/lerobot_ros2/.venv-train/bin/python
```

这里的 YAML 根节点只允许 `schema_version: 1` 和上述 `quaternions`，不包 export，不允许再应用 pose_frame 或 grippers。已有 LeRobot action 已完成坐标转换及夹爪标注，重复应用会出错。W2 示例位于项目 `sdg/quaternion_continuity.yaml`。

工具只支持已完整导出的本地 v3.0 数据树，不筛选／重编号 episode；小批次训练通过 `--dataset.episodes` 选回合。按动作 feature 中 `*.quat.x/y/z/w` 名称识别完整组，支持不同末端名称及数量。输出必须是源树之外的新目录，不覆盖；失败目录带 `.partial-*` 标记。视频原样复制，不重编码，不与源文件共享可写硬链接；数据索引、时间戳、其他列和元数据保留。

四元数修改后，以 float64 累积计算全局和逐回合 action 的 mean/std/min/max/count/quantiles，避免 float32 长序列统计对近常量维度产生显著误差。写入 `SDG_DERIVATION.json` 和 `meta/info.json.sdg_derivations`，保留原导出契约并追加来源及处理策略；不复制旧 QA_ACCEPTED 标记。重新运行 export-check 和数值／视频核验后才用于训练，不给旧 checkpoint 偷换新统计。

2026-12-07 W2 派生版本的全量 73,406 帧已核对：3,955 行仅四元数符号改变，物理旋转不变，左右回合内跳变均为 0，16 个视频 SHA256 一致。小训练记录见 `docs/archive/w2/training/W2_QUATERNION_FIX_TEST_20261207.md`。

## 原有字段与验收

转换公式 `T_target_object = inverse(T_source_target) * T_source_object`，支持平移和旋转。绝对 EE action 的 FK 指令、observation.ee、可用的 observation.ee_cmd、所有 observation.objects.* 同步转换；关节 state、图像保持不变。action EE 四元数仍为 **xyzw**，观测位姿为 **wxyz**。`meta/info.json.sdg_export` 记录逐回合配置、来源回合、四元数顺序及字段范围。

配置 pose_frame 时暂拒绝 ee_delta，避免混入未经验证的增量约定；absolute/delta 关节动作不做位姿转换，仅转换位姿观测。部署直接发布转换后的绝对 EE action，禁止再次扣除偏移。

验收须同时包括：端点方向及冷/热启动回归、旋转坐标系测试、旧任务无配置回归、SDG正式导出、官方export-check、逐回合全部parquet与原始指令/观测对照、四元数顺序、三相机解码和连续时间轴。闭合标签必须与抓取阶段相符；GRIPPER_NEVER_CLOSED 是诊断信号，不能把确实常闭/常开回合改造为假开合。导出和离线数据通过不等于ACT在线策略已验收。raw-clean 的逐值核验同样读取导出契约，当前工作不删除原始数据。
