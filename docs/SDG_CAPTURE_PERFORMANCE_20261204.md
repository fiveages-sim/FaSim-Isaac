# 补充：连续采集性能排查（2026-12-04）

本记录是本机 Isaac Sim 6.2 / PhysX 的诊断证据，不是安装步骤，也不把 G1 参数作为平台默认。此次只调查原因，未修改采集热路径或 Isaac SDK。

## 已观察到的下降

用户重启 Isaac 并打开 G1 Stop 场景，启动独立站立 runner 后，在同一进程连续采集三轮，均完整执行编排并 HOME。数据位于独立实验批次 `g1_mixed_resolution_manual_start_20261204_01` 的 run_003～run_005。

| 会话 | 帧数 | 采集墙钟秒 | 整轮秒 | 墙钟物理步/秒 |
|---|---:|---:|---:|---:|
| run_003 | 819 | 77.98 | 83.8 | 105.07 |
| run_004 | 899 | 94.01 | 98.7 | 95.63 |
| run_005 | 795 | 96.52 | 101.6 | 82.39 |

首末步率下降约 21.6%。原始帧的 sim_step 间隔始终为 10；每 100 帧的墙钟间隔中位数从第一轮开头 89.5ms，逐渐增加至第三轮末尾 129.1ms。下降发生在单轮内部，不能只解释成轮间重新启动编排的开销。不同轮的动作等待与帧数也不同，整轮耗时不能单独用来证明泄漏。

## 确认的资源保留路径

`scripts/live_capture.py::_emit_frame` 为左右 TCP 调用 `_read_xform_world`，后者每帧重新构造 `XformPrim(prim_path)`，并优先尝试 Fabric 后端。这部分只是对照诊断；主要 EE 标签来自复用的 RigidPrim 和 TCP offset。

本机 SDK 源码显示：

1. `isaacsim.core.experimental.prims/.../impl/prim.py:69` 的构造函数为每个对象注册 PHYSICS_READY 和 PRIM_DELETION 回调。
2. `isaacsim.core.simulation_manager/.../impl/simulation_manager.py:1214` 的回调包装虽然设置了 `weakref.proxy(callback.__self__)`，函数体仍使用 `callback.__name__`，闭包因此保留绑定方法及其对象。抽取原始包装函数做独立 GC 复现：删除外部引用后对象仍存活；移除回调后才释放。这不是仅凭注释推测。
3. `isaacsim.core.experimental.prims/.../impl/xform_prim.py:1287` 首次 Fabric 读取创建 `isaacsim:fabric:index:{hash(self)}` 属性，并分配视图选择和 Warp 缓冲。逐帧构造与对象保留组合起来，存在持续增加对象、回调和 Fabric 属性的路径。

这三轮共 2513 帧、两路 TCP，正常 Fabric 首次读取成功的路径会执行约 5026 次此类包装对象构造；这是由调用路径推算的数量，不是对当前进程对象表的实测计数。

**结论：找到明确的累积机制，不能将当前变慢视为 Replicator 不可避免的正常现象。** 它是目前最具体的疑点，但尚未做修复前后对照，不能宣称已证明全部 21.6% 下降都由它造成。

## 已排除或尚未证实的解释

- 本轮日志显示第二、三轮复用相同 render product；只有首轮新建 9 个 RGB/depth/camera_params annotator。当前代码已有缓存，不能再直接断言“每轮增加一套 render product/annotator”。
- 三轮采集错误为 0，原始图像没有相邻逐位相同帧；没有观察到重复订阅导致同一物理步重复写帧的证据。
- 采集结束后只读采样：Isaac RSS 约 13.1GiB，主机可用内存约 101GiB、swap 未使用、iodelay=0；GPU 约 97% 利用率、4.6GiB 显存、59°C、2715MHz。此快照不支持内存耗尽或明显热降频，但它不是采集中的完整时序，不能据此完全排除 IO/CPU/GPU 竞争。
- `perf` 采样受主机 `perf_event_paranoid=4` 限制，没有修改系统设置，未获得 native 热点分布。没有暂停仿真或终止站立策略。

## 下一步定位与修复验收

2026-12-04 用户决定暂缓性能修复，自己在电脑旁通过菜单分组采集并手动重启；以下为后续方案，本次未实施，也未自动重启仿真。

优先让只读 Xform 视图按 stage/path 复用，或移除默认采集中的逐帧 Xform 对照；保留主要 RigidPrim EE 标签。必须正确处理 stage 变化，不能跨场景盲复用句柄，也不要直接销毁可能与 ROS 相机共享的 render product。

之后在用户重启的相同 PhysX 场景做 A/B：记录每轮物理步率、采样回调耗时、对象/回调/Fabric 属性数量和 GPU 状态；保持相机尺寸、every、站立策略与动作不变。性能恢复及数量稳定后才能宣布解决。当前仍由用户按小批次节奏重启；SDG 不在轮间 Stop/Play，不退出站立 runner。
