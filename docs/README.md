# FaSim 文档导航

首次部署从 [SDG Handbook](SDG_HANDBOOK.md) 开始。智能体接手项目时读取仓库内唯一的 [SDG 接入 Skill](../.agents/skills/fasim-sdg-onboarding/SKILL.md)，按任务加载所需参考页。该目录和手册使用相对路径互相引用，更新仓库即可同步。

## 日常使用

| 目标 | 维护中的说明 |
|---|---|
| 新项目目录、编排与 P0/P1/P2 验证 | [项目编排 Skill](../.agents/skills/fasim-project-motion-generation/SKILL.md) |
| Judge 版本、阶段报告与 SDG 工作区绑定 | [工具版本](SDG_HANDBOOK.md#23-lerobot_ros2-编排环境) · [编排交接](SDG_HANDBOOK.md#7-motion-generation-接入接口物体和流程) |
| 安装插件、启动 PhysX、验证内置运控 | [手册第 1 至 5 节](SDG_HANDBOOK.md) |
| 选择任务、批次、相机与录制参数 | [交互菜单](sdg/SDG_INTERACTIVE_BATCHES.md) · [SDG 接口](../exts/fasim.replicator.sdg/README.md) |
| 配置抓取区域、白框位置和可复现布局 | [随机化 v2](sdg/SDG_RANDOMIZATION_V2.md) |
| 验证交接和最终释放，排除误判 | [顺序放置](sdg/SDG_PLACEMENT_COMPLETION.md) |
| 检查采样与末端轨迹，复查录制动作 | [诊断](sdg/SDG_DIAGNOSTICS.md) · [回放](sdg/SDG_REPLAY.md) |
| 筛选、打包和维护批次 | [批次维护](sdg/SDG_BATCH_MAINTENANCE.md) |
| 导出夹爪、EE、坐标系及四元数 | [LeRobot 导出契约](sdg/SDG_EXPORT_CONTRACT.md) |
| 训练或验证策略 | [手册第 10 至 12 节](SDG_HANDBOOK.md) · [采训推检查清单](../.agents/skills/fasim-sdg-onboarding/references/training-inference.md) |

## 版本和验证范围

[12 月 17 日早期回归](archive/SDG_REGRESSION_20261217.md)记录了资产更新前的测试。新机以[手册第 1 节](SDG_HANDBOOK.md#1-拉取仓库并核对分支)的主线部署和资产提交为准。查旧故障、数据批次、对照评测和已撤回的实验时，按[归档索引](archive/README.md)追溯。

更新部署流程时直接修订 Handbook 和接入 Skill。通用字段与接口维护在 `sdg/`。一次性实测记录放入 `archive/` 相应主题目录，记录日期、机型、版本和验证边界。
