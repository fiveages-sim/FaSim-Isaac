# 双足人形：站立与上身控制分离

只在机器人需要腿部站立控制时读此页。详见 handbook 第 13 节。先问当前控制方案与目标，不能因机器人长得像人就默认接 G1 策略。

## 先检查控制权

列出腿、腰、臂、夹爪各由哪个控制器写 command。state 接口可以共享，command 不应互抢。G1 参考：ROS `split_body`／`enableBody=false`，OCS2 用 `isaac_waist.info` 规划双臂；腿由外部 Unitree 站立策略，腰由当前 USD 驱动保持。NVIDIA Balance 会控制腰，不能未经验证就替换。

## 仓库与版本

`robot-policy-deployment` 独立仓库 main；本轮核对为 `d6253cc`（G1优化），工作区干净但本地比跟踪远端领先 1 提交。新电脑须确认远端包含该提交，不能只 clone 旧 main 就声称复现。

外部 Python 3.11／uv／ONNX Runtime，TCP `127.0.0.1:18791`，不需要 ROS。Isaac 侧由行为脚本提供服务，不另起控制器 Python 进程。脚本模型路径以该仓库为根解析。

## 资产和操作

- G1 articulation：`/World/G1/G1_Lower/pelvis`；SDG DOF 33。不要套用 G1D 根和 32 DOF。
- `/World` 保留 `OmniScriptingAPI`，`omni:scripting:scripts` 相对绑定同级策略仓库的 `src/g1_policy_deployment/isaac_sim/g1_sim_controller.py`；启用 `omni.behavior.scripting.core`。
- 换电脑先保持下述同级目录布局并验证脚本可加载，布局变化才改 USD 绑定；换机器人根需检查脚本 `ROOT`（当前尚未配置化）。不通过盲改关节增益解决路径问题。
- Stop 打开场景 → `SIM CONTROLLER WAITING` → 启动一个 runner → 首条有效命令自动 Play → 站稳后验双臂／夹爪 → SDG。

```bash
cd ~/robot-policy-deployment
env -u PYTHONPATH uv run --locked python -m g1_policy_deployment.policies.unitree.policy_runner
```

结束先 Ctrl+C runner，等 `Session drive parameters restored` 再 Stop。出现明确 reload/reset 提示则重载场景。不能同时起两个站立 runner 或另一套腿部控制。

## 按最终记录解释问题

飞书后续记录修复了 physics-view 重建时的重附着、观测中手臂运动干扰和手动 Stop 后锁定，均需核对实际工作区代码。不能复制早期“尚未修”的段落当现状。

旧 `align_segments` 和 interface 超时实验已回退；当前独立实现为 composer 可选反馈插入。G1 项目在孔口上方 1 cm 检查，至多两次残差修正（gain=0.45），G1 的 feedback_failure=continue_nominal 在反馈纠偏失败时仍执行剩余下探、松爪与回撤。资产 resetOnStop 已统一；interface 按 TF 边判时间回退。它不是控制周期级 world 保持，站立晃动仍存在。HOME 由编排文件执行；任务失败只标注，不停止批次。站立 runner 保持运行，不因单轮失败主动退出。

G1 已验证到编排／采集；不能把 G1D 的 ACT 成功记录套给它。训练和部署必须保持站立策略、机体漂移及坐标语义一致。

## 最小采集验收

先在菜单新建独立批次（CLI 单独运行需显式指定批次），任务 YAML 的 `output.dir` 保持留空，并确认当前 Isaac 的 runtime/socket。在另一个终端运行正式入口，不使用 G1D 本机调试包装脚本：

```bash
cd ~/FaSim-Isaac
./exts/fasim.replicator.sdg/scripts/sdg.sh doctor
./exts/fasim.replicator.sdg/scripts/sdg.sh auto \
  --robot unitree_g1 --task sinopec_test_tube \
  --rounds 1 --every 10 --camera all --no-export
```

分别报告站立运行、动作执行、采集完整、任务几何成功四项。是否要求任务成功以本次用户目标为准，不把旧测试允许失败的范围套到新任务。基础运行证据见仓库 `docs/archive/unitree/G1_SDG_RETEST_20261202.md`；后续 [倾斜与 TF 审计](../../../../docs/archive/unitree/G1_EE_FRAME_AUDIT_20261203.md) 记录的是早期时间轴偏移与世界目标一次转换问题；后续 TF 修复与反馈插入见 [最新验证](../../../../docs/archive/unitree/G1_TF_INSERT_VALIDATION_20261203.md)。时间轴修复已落地，持续 world 保持仍未实现。物理视图失效导致的 runner 中断也不能写成已经根治。相关方案见 [后续开发](../../../../docs/archive/design/SDG_NEXT_DEVELOPMENT.md)，属于附加模块，不改变部署主线。

## 新电脑的仓库位置

将 `git@github.com:fiveages-sim/robot-policy-deployment.git` 拉到 `$HOME/robot-policy-deployment`，FaSim 放 `$HOME/FaSim-Isaac`，保持同级目录和仓库名。G1场景使用跨仓库相对脚本绑定，改目录布局才需要调整绑定。仍须确认远端包含本机已验证的 d6253cc，未发布时由仓库负责人交付对应提交。Sinopec 动作任务现位于 project 的 `motion/G1/task_configs`；共享接口留在 lerobot 中。
