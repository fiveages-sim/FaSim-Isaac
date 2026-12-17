# SDG 配置化布局随机化 v2

2026-12-04。基线提交 `6e5567a` 之后新增，当前保持 opt-in；未指定 `schema_version` 的 G1/G1D 仍走 v1 的 axes/follow/place_on，seed=0 的旧语义不变。不修改 lerobot_ros2。设计方向见 [原提案](../archive/design/SDG_RANDOMIZATION_DESIGN.md)，本文件才是当前可执行 schema；提案中的 entities/rules/DAG 不可直接加载。

## 当前范围

- 纯采样器 `randomization_v2.py`，Isaac 适配器 `randomization_backend.py`，socket/CLI 与原随机化入口按版本分流。
- 显式 prim，或限定 root 的相对路径 glob（区分大小写）、exclude 和 max_matches。拒绝空选择、重复、父子目标同时选择、超限匹配；glob 按完整相对路径匹配，`*` 也可能匹配 `/`，应使用窄 root 和数量上限。
- 自由刚体和普通 Xform；拒绝关节连接刚体、articulation/其子节点、包含刚体的 Xform 组。动态物体只读有效物理 tensor，不回退到可能过期的 USD 姿态。必须在 Play 前预写 PhysxRigidBodyAPI，运行时不临时加 schema。
- 单位米（stage metersPerUnit 必须为 1），四元数内部 wxyz；矩形区域支持世界平面内 yaw，显式 footprint 按旋转后的投影收缩可用范围。区域 size/footprint 是物理米数，不随 frame 缩放。普通 Xform 使用 session layer 世界变换，保持线性伸缩，支持旋转/非均匀缩放父级与 resetXformStack；拒绝退化/镜像变换。
- 世界系相对初始快照的平移偏移；区域内均匀采样；绕 Z 的 yaw。seed + episode_index + id + prim 派生独立随机流，新增无关对象不扰动已有对象采样。**v2 seed=0 是固定种子**。
- 全量采样成功后才写场景；暂停、写入、清零刚体速度、settle、读回容差检查、记录 manifest。当前 socket 的 settle_steps 沿用 Kit app.update 次数，不保证每次 update 恰好一个物理子步；读回是该等待窗口后的检查，不是无限期稳定保证。写入/读回/落盘失败尝试恢复本次操作前的目标姿态和速度，并报告 rollback_errors。回滚不是整台机器人或整场物理状态的时间倒流；settle 期间非目标物体的运动不在恢复范围内。
- preview 不写场景、不推进回合号；restore-baseline 清零目标速度并恢复基线姿态，不推进回合号。显式 episode 会复现该回合，不影响配置以外的目标。

未实现：碰撞检测/任意物体间 no_overlap、自动表面求交、可达性/IK 检查、移动参考系依赖 DAG、关节随机化、域随机化、layout 的自动回放/重渲染消费。当前 v2 不支持 follow/place_on；旧试管任务继续使用 v1。几何合法不是抓放可达，也不是任务成功。

## YAML

任务主配置的 `randomize:` 可以内嵌以下 mapping；独立文件也可以直接写 mapping，通过 CLI `--config` 加载。未知键报错，不执行 Python 表达式。

```yaml
schema_version: 2
seed: 20261204
regions:
  source:
    frame: /World/room/scene/source_zone/placement_center  # 或 world
    center: [0, 0, 0]   # frame 内局部偏移，可省略
    size: [0.22, 0.22]
objects:
  - id: parcel
    prim: /World/room/scene/parcel
    kind: rigid_body    # rigid_body | xform | auto
    footprint: [0.05, 0.05]
    sample:
      region: source
      z: 0.025         # 相对于区域中心平面的物体中心高度
      margin: 0        # 额外安全内缩，米
      yaw_deg: [0, 0]  # 相对于区域 frame 的绝对 yaw
  - id: target_markers
    select:
      root: /World/room/scene
      glob: '*_zone'
      exclude: [source_zone]
      max_matches: 2
    kind: xform
    sample:
      offset: {x: 0.02, y: [-0.02, 0.02]}
      yaw_deg: [0, 0]  # 此处为相对于基线姿态的世界 Z 旋转增量
execution:
  settle_steps: 30
  position_tolerance: 0.003
  orientation_tolerance_deg: 2
```

`offset.x/y/z` 的正标量是对称半范围；双元素列表是 [min,max]，未指定轴为零。yaw_deg 同样支持半范围/区间。region 与 offset 二选一；region 必须给 footprint 和 z。区域 frame 必须静态且不在本轮随机目标之下；frame 被人工挪动后要求重建基线。

220 mm 框容纳无旋转 50 mm 方块时，中心范围 ±85 mm。中/左白框本身仍为 50 mm，当前实验配置只让框中心 XY 各移动 ±20 mm。尺寸和移动范围分开配置。

## W2 操作与恢复

先在初始场景 Play，机器人保持 HOLD、夹爪远离桌面、底座姿态正确，结束编排/采集/回放。快照不能在上一轮方块仍在手里或终点时随意重建。基线绑定根层路径、已加载资产文件大小/mtime 和目标选择；资产修订或选择变化要求重建。

从 FaSim 根目录：

```bash
sdg=exts/fasim.replicator.sdg/scripts/sdg.sh
cfg='environment/fa-project-usd/Fiveages/2026-11 act test/sdg/randomization_v2.yaml'
data="$PWD/log/w2_randomization_dev"
# 独立目录不会覆盖旧试管或正式任务快照。
bash "$sdg" randomize --robot fiveages_w2 --task parcel_relay --config "$cfg" --data-dir "$data" --snapshot
bash "$sdg" randomize --robot fiveages_w2 --task parcel_relay --config "$cfg" --data-dir "$data" --preview --episode 2
bash "$sdg" randomize --robot fiveages_w2 --task parcel_relay --config "$cfg" --data-dir "$data" --episode 2
bash "$sdg" randomize --robot fiveages_w2 --task parcel_relay --config "$cfg" --data-dir "$data" --restore-baseline
```

`--verify-snapshot` 检查基线与当前选择/资产/frame；`--rounds N` 连续执行，缺省回合号只在成功后递增。`--range-x/y/z` 和 legacy `--selftest` 不用于 v2。preview 可以与 restore-baseline 合用，预览基线恢复目标。

W2 正式 `configs/fiveages_w2/tasks/parcel_relay.yaml` 已在用户授权及前移修正验收后启用与项目片段一致的 v2 mapping。override 仍只影响该次命令；其他任务不能因示例已启用而跳过动作验证。后续采集验收见 [W2 数采记录](../archive/w2/collection/W2_SDG_COLLECTION_20261204.md)。

## 记录与数据边界

- `scene_initial_poses.json`：不可随回合漂移的基线。
- `layouts/episode_*.json`：每次成功的采样目标、settle 后实际姿态/速度、seed、episode、配置/基线哈希、场景签名。
- `layout.json`：最新已提交布局（恢复时 operation=restore_baseline）；历史恢复记录为 `layouts/restore_*.json`。
- `randomization_v2_state.json`：下一回合序号。新快照重置序号并清除 latest layout，历史 manifest 保留。
- auto 流程收到 v2 成功布局时，在实际采集目录保存 `randomization_layout.json`；落盘失败则停止采集，不继续编排。此连接已做离线测试及 W2 在线采集验收，见上述数采记录。单独 capture 不会自动读取任意调试目录的 layout。

普通白框不要加入当前只支持 RigidPrim 的 tracked_prims；layout 已记录每回合静态框位置，但 live replay/离线 renderer 尚不会自动消费它，不能声称回放及采训推闭环完成。修改源码会触发 Isaac 扩展热重载，开发时不能同时采集。

## 2026-12-04 早期验证与发现

以下记录使用当时的 18 块编排。现行 W2 使用 19 块，装配和交接判据的变更见[最新回归](../archive/SDG_REGRESSION_20261217.md)。

1. 本次基线中的顺序双臂回位在线完整任务 53.62 s、退出 0；pad 轴最小间距约 281 mm（两侧各预留 60 mm 后约 161 mm）。这是当前轨迹检查，不是夹爪碰撞模型已补齐。
2. v2 首轮在线 6 个不同布局全部应用成功，框读回误差 0，方块约 0.5 mm 沉降；重复 episode 的目标一致。
3. seed=20261204, episode=0：方块 x≈0.7433 m，右手 CloseIn 8 s 后位置误差约 19.7 mm，测试看护中止。episode=5：右手 Place Approach 8 s 后误差约 100.6 mm，同时底盘发生侧移/约 18° 偏转。用户指出偏转后已停止、重载场景、重新 Play，实际底座旋转接近零。**这两轮动作失败，不是随机化全任务验收通过。** 超时后的恢复检查也必须检查返回结果，不得因测试脚本进程返回就继续下一轮。
4. 该阶段仅完成布局层能力与部分在线检查；随机化范围的可达性、固定身体姿态/底盘稳定性需要单独调试。保留大源框范围，不偷偷缩框或放宽到位误差宣称通过；当时正式 W2 随机化保持关闭；后续启用状态见上文。

测试入口（系统 Python 会跳过 USD 用例；全套使用已配置 pxr 的 Python）：

```bash
python3 -m unittest discover -s exts/fasim.replicator.sdg/tests -p 'test_randomization*.py'
```

覆盖确定性、旋转 footprint、选择与类型、空/过宽选择拒绝、失败回滚、基线/frame 失效、恢复不递增、G1/G1D 实际 YAML 的 axes/place_on 语义，以及 USD session 层旋转/缩放父级、运行互斥。G1/G1D 仅做离线回归，没有切换它们的场景在线重跑。


### 用户建议的前移 50 mm 与坐标原点修正

W2 env 中机器人根平移改为 `(0.05, 0, 0.04)`。单独移动资产后，Isaac 末端世界 x≈0.782 m，而 `/right_current_pose`（header=world）x≈0.732 m；TF world→odom 为单位变换，证明两套 world 有固定 50 mm 差。不能直接把 USD 世界点发给运控，也不能把世界平移塞进会随方块旋转的 object_position_offset。

项目 env 在机器人根下新增无物理属性的 `motion_world_origin`，局部 `(0,0,-0.04)`，使其 USD 世界位置为 `(0.05,0,0)`；它表示运控 odom 原点。编排 `runtime_defaults.base_link_entity_path` 指向该静态参考，`frame_id: odom`，各段继续 `motion_frame_id: world`，复用现有对象坐标转换和 TF odom→world。机器人真正的 articulation/base_link、SDG base_prim 和 grasp frame 未改；参考 prim 是编排坐标桥，不是底盘刚体。

修改 env 后必须重载并重建 v2 baseline，旧快照会被 scene_signature 拒绝。此映射只在线验证了当前零初始 yaw、前移 50 mm 的 W2；换控制器、底座高度/初始 yaw/定位原点后必须重新核对 USD 与 TF，不能盲目复制。

seed=20261204, episode=0 在上述修正后完整18块退出0，53.57 s，无阶段超时；最终方块中心误差1.456 mm，yaw≈0.78°。轨迹中 pad 轴最小距离195.6 mm，底座 odom 偏航约0；底座仍有被动平移，BASE_LOCK 不是物理焊接。该结果替代“该远端样本不可达”的暂时判断，但不证明整个连续随机域都可达。证据 `log/w2_return_randomize_20261204/v2-forward50-origin-episode0.*` 和 `v2-forward50-origin-final0.json`。

最终版布局接口还在线完成3轮采样及 restore-baseline：白框恢复误差0、方块约0.00012 mm；恢复不推进回合号。离线共21项测试通过（包含 auto manifest 成功/磁盘失败拦截和 v1 不写 v2 文件），没有进行在线采集。

后续复测 seed=20261204 / episode=5 同样完成18块，53.80s、退出0、无阶段超时，左框中心误差1.552mm，未再次出现明显底盘偏航。两轮均使用干净重载场景，尚未验证不重载的长期连续批量采集，也未穷举整个随机区域。结束后已通过 restore-baseline 恢复方块与白框，机器人留在高位 HOLD、BASE_LOCK。汇总证据：父仓 `log/w2_return_randomize_20261204/verification-forward50.json`。
