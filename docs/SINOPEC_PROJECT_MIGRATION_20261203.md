# Sinopec 项目编排迁移与合并记录

本轮按用户授权更新并整合远程版本，未推送。FaSim 工作分支为 `feature/ros2-control-node`，其 main 已快进到 `d1f9720`；robots 更新到 `73e7f49`，project 更新到 `c9ffd27` 后新增本次 Sinopec 修改，Gen2 更新到 `dd89ee0`。artvip/fiveages_env 已是各自最新 main。

Galbot 没有单独拉取/检出/修改，ros2_ws 和站立仓库也未修改。robots 的上游提交本身包含 Galbot gitlink 变化，本机 Galbot 工作区仍保留原版本，不声称全量递归子模块已对齐。robots 内原有 Gen3 指针和 Gen2 未跟踪调试脚本仍保留。

## 全部 FaSim 冲突及取舍

| 冲突文件 | 处理 |
|---|---|
| `.cursor/skills/fasim-ros2-control-launch/SKILL.md` | main 最新，SDG onboarding skill 独立保留 |
| `.gitignore` | 本地，保留测试日志/包装脚本忽略项 |
| `README.md` | 本地 SDG 文档入口 |
| `config/fa_sim.conf` | main 最新；本机 local 配置未覆盖 |
| `config/fa_sim.local.template.conf` | main 最新 |
| `exts/fasim.ros2.nodes/fasim/ros2/nodes/ogn/python/nodes/OgnROS2ControlLaunch.py` | main 最新 |
| `init.sh` | 保留 SDG 扩展安装逻辑；与 main 的功能差异为 SDG 挂载 |
| `run.sh` | 保留已有启动配置与 Zenoh router 复用，资产区选项保留 |

非 SDG 的两个扩展目录 `exts/fasim.ros2.nodes`、`exts/fasim.steering.nodes` 整体与 origin/main 一致，包括新的舵轮节点输入。lerobot_ros2 的唯一冲突是 `init.sh`，按用户要求保留本地；main 的其他提交正常合入。

## 新目录与调用约定

`environment/fa-project-usd/Sinopec/2026-10 Test Tube Picking/motion/{G1,G1D}` 各自包含：

- `robot.yaml`：extends 对应共享 profile，`robots_root` 引用 `${LEROBOT_ROOT}/examples/IsaacSim/robots`。
- `task_configs/{pick_tube_full,home_only}.yaml` 和隐藏 `.meta`：从 lerobot 原目录完整迁移。
- `env`：相对链接到原项目 env/G1 或 env/G1D，不复制场景。

lerobot 中共享 `robot.yaml`、`lerobot_config.py` 保留，任务 YAML 删除并留下迁移说明。直接 motion-generation/inference.py 必须传上述项目 `--workspace`。不能再从 examples/IsaacSim 默认工作区查找 Sinopec 任务。

SDG 的任务 YAML 新增 `motion.workspace/robot/task`；workspace 相对 FaSim 仓库根解析，允许显式路径或环境变量。配置了项目就验证项目和目标任务，缺失时明确失败，不悄悄回退旧目录。旧任务没有 motion 段仍兼容原搜索。自动采集收尾/失败恢复携带原 SDG 任务上下文，只覆盖 motion task 为 home_only。

G1 场景绑定改为跨仓库相对路径。约定 FaSim 在 `~/FaSim-Isaac`，站立仓库在 `~/robot-policy-deployment`；更换用户名不需改 USD。站立仓库仍有本机未发布修复，单纯 clone main 不保证与本机一致。

## 验证

- FaSim 14项、lerobot 5项测试通过，含项目路由、含空格路径、错误机型/缺任务拒绝和 HOME 路由回归。
- 真实 composer 成功发现 G1/G1D 各两个任务；两套训练环境 LeRobot profile 可加载。
- 10份迁移的 YAML/meta 与 lerobot 迁移前提交逐字节相同。
- 非 SDG 扩展与 main 无差异；shell语法、Python解析、skill格式和diff检查通过。
- 一键 motion 的两机器人预检与 home_only 路由检查通过。auto dry-run 未连接到 Isaac，故没有执行在线采集/运动；不得将静态通过当成此次机器人验收。
- source 本机运控仍提示 dexcap 的 local_setup 缺失，但上述配置读取完成；本轮未处理 ros2_ws。

## 用户重测步骤

代码/节点已变化，先关闭并重新启动 Isaac；若扩展不是软链接安装或刚升级 Isaac，先按 handbook 第2节重新安装本机扩展。使用正式入口，不依赖 tools/sdg-local-test.sh。

先测 G1D。为避免覆盖旧数据，在启动 Isaac 和运行 SDG 的两个终端使用相同设置：

```bash
export FASIM_SDG_DATA="$HOME/fasim_data_handover/project_migration_20261203"
export FASIM_SDG_RUNTIME="$HOME/fasim_data/.runtime"
export LEROBOT_ROS2_DIR="$HOME/lerobot_ros2"
```

本机 `config/fa_sim.local.conf` 可能覆盖终端变量。启动前将该文件内 FASIM_SDG_DATA 调为同一新目录，或删除该项后从终端传入；只改本机文件，不提交。任务 output.dir 保持 null。数据按机器人分目录，已有 run 编号不会覆盖。

```bash
cd ~/FaSim-Isaac
./run.sh
# G1D场景选ROS=fiveages后Play；另一个终端执行：
./exts/fasim.replicator.sdg/scripts/sdg.sh doctor
./exts/fasim.replicator.sdg/scripts/sdg.sh motion --robot unitree_g1d --task sinopec_test_tube --check
./exts/fasim.replicator.sdg/scripts/sdg.sh motion --robot unitree_g1d --task sinopec_test_tube
```

预检输出的工作区必须以 `Sinopec/2026-10 Test Tube Picking/motion/G1D` 结束。确认编排完成后恢复物体初态，记录快照，再采两轮：

```bash
./exts/fasim.replicator.sdg/scripts/sdg.sh randomize --robot unitree_g1d --task sinopec_test_tube --snapshot
./exts/fasim.replicator.sdg/scripts/sdg.sh auto --robot unitree_g1d --task sinopec_test_tube \
  --rounds 2 --every 10 --camera all --no-export
```

然后换 G1 场景保持Stop，先运行站立 runner（handbook第13节），站稳后把上述 robot 换成 unitree_g1；预检工作区应以 motion/G1 结束。G1验收动作执行、采集和HOME恢复，不要求插管成功。检查每轮 session.json 的 capture_errors、done_checker 和数据完整性，分别记录采集完成与任务成功。
