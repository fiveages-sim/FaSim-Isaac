"""扩展启动钩子：随 Isaac Sim 自动加载，通过 **Unix socket** 接受采集指令。

架构位置
========
::

    sdg.sh capture          ← 用户只碰这个（交互式 CLI）
        │  发 JSON 指令
        ▼
    <runtime>/capture.sock  ← Unix domain socket
        │  omni.kit.app 的 update 事件驱动（不开线程处理渲染）
        ▼
    本模块 on_startup → 监听 socket → 调 live_capture
        │
        ▼
    live_capture 挂 physics step 回调 → 采 RGB-D + 关节

为什么用 socket 而不是控制文件
==============================
早期版本用 ``echo start > control.txt`` 轮询文件。缺点是：

- CLI 拿不到结果，用户要去看 Isaac 终端日志才知道成没成功
- 文件残留会误触发
- 延迟最多一帧

socket 让 CLI 能同步拿到 ``{"ok": true, "cameras": [...], "frames": 0}``，
``sdg.sh status`` 也能查到实时帧数。

**兼容**：仍保留文件监听（``<runtime>/control.txt``），老脚本不受影响。

为什么不自己开线程
==================
``omni.kit.app`` 的 update 事件已经在主循环里。socket 用非阻塞 accept，
每次 update 里 ``select`` 一下，开销可忽略。开线程反而要处理 GIL 和
跨线程调 Replicator 的安全问题（会崩）。
"""

from __future__ import annotations

import json
import os
import socket
import threading

import omni.ext
import omni.kit.app

from fasim.replicator.sdg import runtime

#: 采集器实例（延迟导入，避免扩展加载时就去 import replicator）
_CAPTURE = None
_APP = None
_UPDATE_SUB = None

_SRV: dict = {"sock": None, "conn": None, "buf": b""}
_CTRL_LAST = {"exists": False, "mtime": 0.0}


def _log(msg: str) -> None:
    print(f"[sdg] {msg}", flush=True)


def _ensure_capture():
    """延迟导入采集模块（此时 kit 已就绪，replicator 可安全 import）。"""
    global _CAPTURE
    if _CAPTURE is not None:
        return _CAPTURE
    import sys

    ext = runtime.ext_home()
    scripts = ext / "scripts"
    for p in (str(ext), str(scripts)):
        if p not in sys.path:
            sys.path.insert(0, p)

    # Kit reloads this extension, but scripts/live_capture.py is a top-level
    # module and can remain cached. Refresh only while idle, preserving detached
    # render-product/annotator caches so a reload does not allocate duplicates.
    cached = sys.modules.get("live_capture")
    if cached is not None and not cached._S.get("armed"):
        import importlib
        state = cached._S
        lc = importlib.reload(cached)
        lc._S.update(state)
    else:
        import live_capture as lc  # noqa: PLC0415

    _CAPTURE = lc
    return lc


# ---------------------------------------------------------------- 指令处理


def _parse_kv(text: str) -> tuple[str, dict]:
    """``start every=20 camera=head`` → ("start", {"every": 20, ...})。"""
    parts = text.strip().split()
    if not parts:
        return "", {}
    verb = parts[0].lower()
    kwargs: dict = {}
    for tok in parts[1:]:
        if "=" not in tok:
            continue
        k, v = tok.split("=", 1)
        k, v = k.strip(), v.strip().strip("\"'")
        if k in ("every", "width", "height"):
            try:
                kwargs[k] = int(v)
            except ValueError:
                _log(f"忽略非法 {k}={v}（要整数）")
        elif k in ("depth", "record_joints"):
            kwargs[k] = v.lower() not in ("0", "false", "no", "off")
        else:
            kwargs[k] = v
    return verb, kwargs


def _dispatch(req: dict) -> dict:
    """执行一条指令，返回可 JSON 序列化的结果。

    所有异常都在这里收口 —— 扩展绝不能被一条坏指令搞崩。
    """
    from fasim.replicator.sdg.randomization_backend import is_active
    if is_active():
        return {"ok": False, "error": "Layout transaction active; retry after it completes"}
    verb = str(req.get("cmd", "")).strip().lower()
    if not verb:
        return {"ok": False, "error": "缺少 cmd"}

    try:
        if verb.startswith("cinema_"):
            from fasim.replicator.sdg import cinema_recorder as _cin

            req.pop("cmd", None)
            if verb == "cinema_record_start":
                return _cin.start_record(**req)
            if verb == "cinema_record_cue":
                return _cin.record_cue(req)
            if verb == "cinema_record_stop":
                return _cin.stop_record()
            if verb == "cinema_record_status":
                return _cin.record_status()
            if verb == "cinema_live_start":
                return _cin.start_live(**req)
            if verb == "cinema_live_cue":
                return _cin.live_cue(req)
            if verb == "cinema_live_stop":
                return _cin.stop_live()
            if verb == "cinema_live_status":
                return {"ok": True, "active": bool(_cin._LIVE.get("active"))}
            return {"ok": False, "error": f"未知运镜指令 {verb!r}"}

        lc = _ensure_capture()
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": f"加载采集/运镜模块失败: {exc}"}

    try:
        if verb.startswith('observe_'):
            from fasim.replicator.sdg import inference_observation as obs
            if verb == 'observe_status':
                return {'ok': True, **obs.status()}
            if verb == 'observe_stop':
                return obs.stop()
            if verb == 'observe_start':
                from fasim.replicator.sdg import live_replay
                if lc._S.get('armed') or live_replay.status().get('playing'):
                    raise RuntimeError('Stop capture/replay before starting inference observations')
                return obs.start(str(req['robot_key']), str(req['task_key']),
                                 str(req.get('namespace', '/sdg/inference')), float(req.get('hz', 20)))
        if verb in ('start', 'live', 'play', 'randomize'):
            from fasim.replicator.sdg import inference_observation as obs
            if obs.status()['active']:
                raise RuntimeError('Stop inference observations before capture/replay/layout changes')
        if verb == "start":
            # 允许 CLI 传 out_dir；没传就用默认 <data>/<robot>/<task>/<时间戳>
            if "out" in req and "out_dir" not in req:
                req["out_dir"] = req.pop("out")
            req.pop("cmd", None)
            res = lc.arm_capture(**req)
            if not res:
                reason = "已在采集中，先 stop" if lc._S.get("armed") else (
                    lc._S.get("arm_error") or "采集初始化失败，请检查 Isaac 日志及采集配置"
                )
                return {"ok": False, "error": reason}
            return {"ok": True, **res}

        if verb == "stop":
            info = lc.stop_capture()
            if not info:
                return {"ok": False, "error": "当前未采集"}
            return {"ok": True, **info}

        if verb == "status":
            s = lc._S
            if s.get("armed"):
                checker = s.get("done_checker")
                return {
                    "ok": True,
                    "armed": True,
                    "frames": s["saved"],
                    "physics_steps": s["step"],
                    "errors": s.get("errors", 0),
                    "out": str(s["out"]) if s["out"] else "",
                    "cameras": [c["name"] for c in s["cameras"]],
                    "every": s["every"],
                    "what": s.get("what", []),
                    # 任务完成检测（未配置时 done=None）
                    "done": s.get("done_info"),
                    "done_checker": (
                        checker.status() if checker is not None else None
                    ),
                }
            return {"ok": True, "armed": False}

        if verb in ("live", "play"):
            if lc._S.get("armed"):
                return {"ok": False, "error": "当前正在采集，不能同时开始回放"}
            # 在同一实例里回放 episode（非阻塞，靠 update 推进）
            # 注意：这里**不做热重载**。重载正在使用的模块会破坏扩展状态
            # （实测导致 socket 断开、connection refused）。改代码后请重启 Isaac。
            from fasim.replicator.sdg import live_replay

            ep = str(req.pop("episode", "") or "")
            if not ep:
                return {"ok": False, "error": "缺少 episode 路径"}
            req.pop("cmd", None)
            res = live_replay.play_episode(ep, **req)
            return res

        if verb == "live_stop":
            from fasim.replicator.sdg import live_replay

            live_replay.stop()
            return {"ok": True}

        if verb == "live_pause":
            from fasim.replicator.sdg import live_replay

            live_replay.pause()
            return {"ok": True}

        if verb == "live_resume":
            from fasim.replicator.sdg import live_replay

            live_replay.resume()
            return {"ok": True}

        if verb == "live_status":
            from fasim.replicator.sdg import live_replay

            return {"ok": True, **live_replay.status()}

        # ---------------- 物体随机化（自动化采集用） ----------------
        if verb == "randomize":
            # 单轮：恢复到初始快照 → 叠加随机偏移 → settle → 读回验证
            from fasim.replicator.sdg import randomize as rnd

            req.pop("cmd", None)
            data_dir = str(req.pop("data_dir", "") or "")
            if not data_dir:
                return {"ok": False, "error": "缺少 data_dir（存初始位姿快照的目录）"}
            cfg = req.pop("cfg", None)
            if cfg is None:
                # 没给 cfg 就用任务配置里的 randomize 段
                try:
                    from fasim.replicator.sdg.config_io import load_task_config
                    rk = str(req.get("robot_key") or "")
                    tk = str(req.get("task_key") or "")
                    if rk and tk:
                        cfg = rnd.load_config(load_task_config(rk, tk))
                except Exception as exc:  # noqa: BLE001
                    return {"ok": False, "error": f"读任务配置失败: {exc}"}
            if not cfg:
                return {"ok": False, "error": "没有 randomize 配置（任务 yaml 缺该段）"}

            def _settle(n_steps: int) -> None:
                import omni.kit.app
                app = omni.kit.app.get_app()
                for _ in range(max(0, int(n_steps))):
                    app.update()

            # ---- 自检：确认 Isaac 内的读/写通道能用 ----
            # 这一步很重要：randomize 是在 app.update() 回调里跑的，
            # ROS 服务会超时。如果 USD API 也不可用，就会静默退回服务、
            # 然后超时 → 物体被跳过（用户看到的「试管躺在旁边」）。
            if req.pop("selftest", False):
                if rnd.schema_version(cfg) == 2:
                    return {"ok": False, "error": "v2 uses --preview and --verify-snapshot; legacy selftest is unsupported"}
                return {"ok": True, "selftest": rnd.isaac_channel_selftest()}

            if rnd.schema_version(cfg) == 2:
                from fasim.replicator.sdg import randomization_v2
                res = randomization_v2.execute(
                    cfg, data_dir, preview=bool(req.get("preview", False)),
                    episode_index=req.get("episode_index"), settle_fn=_settle,
                    restore=bool(req.get("restore_baseline", False)))
            else:
                if req.get("preview") or req.get("restore_baseline") or req.get("episode_index") is not None:
                    return {"ok": False, "error": "preview/episode_index require schema_version: 2"}
                res = rnd.restore_and_randomize(cfg, data_dir=data_dir, settle_fn=_settle)
            out = dict(res)
            out["ok"] = bool(res.get("ok"))
            if not out["ok"]:
                # 把 warning 提升为 error，方便 CLI 显示具体原因
                out["error"] = "; ".join(res.get("warnings") or []) or "随机化失败（无细节）"
            return out

        if verb == "randomize_verify_snapshot":
            # 校验快照是否可信（与 USD 资产关系交叉验证）
            from fasim.replicator.sdg import randomize as rnd

            req.pop("cmd", None)
            data_dir = str(req.pop("data_dir", "") or "")
            if not data_dir:
                return {"ok": False, "error": "缺少 data_dir"}
            cfg = req.pop("cfg", None)
            if cfg is None:
                try:
                    from fasim.replicator.sdg.config_io import load_task_config
                    rk = str(req.get("robot_key") or "")
                    tk = str(req.get("task_key") or "")
                    if rk and tk:
                        cfg = rnd.load_config(load_task_config(rk, tk))
                except Exception as exc:  # noqa: BLE001
                    return {"ok": False, "error": f"读任务配置失败: {exc}"}
            if not cfg:
                return {"ok": False, "error": "没有 randomize 配置"}
            snap = rnd.load_snapshot(data_dir)
            if snap is None:
                return {"ok": False, "error": "没有快照文件，先跑 --snapshot"}
            if rnd.schema_version(cfg) == 2:
                from fasim.replicator.sdg.randomization_v2 import validate_snapshot
                from fasim.replicator.sdg.randomization_backend import IsaacLayoutBackend
                probs = validate_snapshot(cfg, snap, IsaacLayoutBackend())
            else:
                probs = rnd.validate_snapshot(cfg, snap, data_dir)
            return {"ok": True, "problems": probs}

        if verb == "randomize_snapshot":
            # 记录初始位姿（第一轮采集开始前调一次）
            from fasim.replicator.sdg import randomize as rnd

            req.pop("cmd", None)
            data_dir = str(req.pop("data_dir", "") or "")
            if not data_dir:
                return {"ok": False, "error": "缺少 data_dir"}
            cfg = req.pop("cfg", None)
            if cfg is None:
                try:
                    from fasim.replicator.sdg.config_io import load_task_config
                    rk = str(req.get("robot_key") or "")
                    tk = str(req.get("task_key") or "")
                    if rk and tk:
                        cfg = rnd.load_config(load_task_config(rk, tk))
                except Exception as exc:  # noqa: BLE001
                    return {"ok": False, "error": f"读任务配置失败: {exc}"}
            if not cfg:
                return {"ok": False, "error": "没有 randomize 配置"}
            snap = rnd.save_snapshot(cfg, data_dir)
            return {"ok": True, "snapshot": snap}

        return {"ok": False, "error": f"未知指令 {verb!r}（支持 start/stop/status/live*/randomize*/cinema_*）"}
    except Exception as exc:  # noqa: BLE001
        import traceback

        traceback.print_exc()
        return {"ok": False, "error": f"{type(exc).__name__}: {exc}"}


def _handle_text(text: str) -> dict:
    """文本指令（兼容旧的控制文件写法）。"""
    verb, kwargs = _parse_kv(text)
    return _dispatch({"cmd": verb, **kwargs})


# ---------------------------------------------------------------- socket


def _start_server() -> bool:
    path = runtime.socket_path()
    try:
        runtime.ensure_runtime_dir()
        if path.exists():
            # 残留的旧 socket（上次异常退出）：能连上说明有别的实例在用
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            probe.settimeout(0.2)
            try:
                probe.connect(str(path))
                probe.close()
                _log(f"WARN socket 已被占用，跳过监听: {path}")
                return False
            except OSError:
                path.unlink(missing_ok=True)
            finally:
                try:
                    probe.close()
                except OSError:
                    pass

        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        srv.bind(str(path))
        srv.listen(4)
        srv.setblocking(False)
        os.chmod(path, 0o600)
        _SRV["sock"] = srv
        _log(f"socket 已监听: {path}")
        return True
    except OSError as exc:
        _log(f"WARN 无法创建 socket（{exc}），退回仅文件触发")
        return False


def _pump_socket() -> None:
    """每帧调用：accept 新连接、读一行、回一行。非阻塞。"""
    srv = _SRV.get("sock")
    if srv is None:
        return
    import select

    try:
        # 先处理已有连接的数据
        conn = _SRV.get("conn")
        if conn is not None:
            try:
                chunk = conn.recv(65536)
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                _close_conn()
                return
            if not chunk:
                _close_conn()
                return
            _SRV["buf"] += chunk
            if b"\n" not in _SRV["buf"]:
                return
            line, _, rest = _SRV["buf"].partition(b"\n")
            _SRV["buf"] = rest
            text = line.decode("utf-8", "replace").strip()
            if not text:
                return
            try:
                req = json.loads(text)
                resp = _dispatch(req) if isinstance(req, dict) else _handle_text(text)
            except json.JSONDecodeError:
                resp = _handle_text(text)
            try:
                conn.sendall((json.dumps(resp, ensure_ascii=False) + "\n").encode())
            except OSError:
                pass
            _close_conn()
            return

        # 没有活动连接时尝试 accept
        r, _, _ = select.select([srv], [], [], 0)
        if srv in r:
            conn, _ = srv.accept()
            conn.setblocking(False)
            _SRV["conn"] = conn
            _SRV["buf"] = b""
    except (OSError, ValueError):
        _close_conn()


def _close_conn() -> None:
    conn = _SRV.get("conn")
    _SRV["conn"] = None
    _SRV["buf"] = b""
    if conn is not None:
        try:
            conn.close()
        except OSError:
            pass


# ---------------------------------------------------------------- 文件兼容


def _pump_control_file() -> None:
    """兼容旧方式：``echo start > <runtime>/control.txt``。"""
    p = runtime.runtime_dir() / "control.txt"
    try:
        if not p.exists():
            _CTRL_LAST["exists"] = False
            return
        mtime = p.stat().st_mtime
        if _CTRL_LAST["exists"] and mtime == _CTRL_LAST["mtime"]:
            return
        _CTRL_LAST["exists"] = True
        _CTRL_LAST["mtime"] = mtime
        text = p.read_text(encoding="utf-8", errors="replace").strip()
        if text:
            _log(f"控制文件: {text!r}")
            resp = _handle_text(text)
            _log(f"  结果: {resp}")
        p.write_text("", encoding="utf-8")
    except OSError as exc:
        _log(f"读控制文件失败: {exc}")


def _on_app_update(_event) -> None:
    _pump_socket()
    _pump_control_file()
    _pump_auto_stop()


def _pump_auto_stop() -> None:
    """每帧检查「完成检测是否命中且要求自动停」，命中就收尾。

    为什么放在 app.update 而不是物理步回调：stop_capture() 要 detach
    annotator、写 session.json，在物理步回调里做会打断步进
    （见 live_capture._emit_frame 的注释）。这里只做一个字典读 + 一次调用，
    且只在真正命中那一帧才执行重活。

    用模块级的 ``_CAPTURE``（由 ``_ensure_capture()`` 填）而不是直接
    ``import live_capture``：扩展刚加载时 sys.path 里可能还没加
    scripts 目录，直接 import 会失败。而 ``_CAPTURE`` 为空时说明采集
    模块还没加载过 —— 那就不可能在采集，直接返回即可。
    """
    if _CAPTURE is None:
        return
    try:
        lc = _CAPTURE
        if not lc._S.get("armed"):
            return
        if not lc._S.get("done_info"):
            return
        checker = lc._S.get("done_checker")
        if checker is None or not getattr(checker, "stop_on_complete", False):
            return
        lc.request_stop("task_completed")
    except Exception as exc:  # noqa: BLE001
        # 绝不能因为收尾逻辑把扩展搞崩；只记一次
        if not _SRV.get("autostop_err_logged"):
            _SRV["autostop_err_logged"] = True
            _log(f"WARN 自动收尾失败: {exc}")


# ---------------------------------------------------------------- 扩展


class PublicExtension(omni.ext.IExt):
    def on_startup(self, ext_id: str) -> None:
        global _APP, _UPDATE_SUB

        sock_ok = _start_server()
        try:
            _APP = omni.kit.app.get_app()
            _UPDATE_SUB = _APP.get_update_event_stream().create_subscription_to_pop(
                _on_app_update, name="fasim.sdg.capture_ipc"
            )
        except Exception as exc:  # noqa: BLE001
            _log(f"WARN 监听 app update 失败: {exc}")

        ctrl = runtime.runtime_dir() / "control.txt"
        _log("=" * 68)
        _log("数采扩展已就绪")
        _log(f"  扩展根目录 : {runtime.ext_home()}")
        _log(f"  数据根目录 : {runtime.data_root()}")
        _log(f"  指令 socket: {runtime.socket_path()}"
             + ("" if sock_ok else "  (不可用，仅支持文件)"))
        _log(f"  兼容文件   : {ctrl}")
        _log("")
        _log("  推荐用法（另开终端）:")
        _log("    ./scripts/sdg.sh capture     # 交互式开始采集")
        _log("    ./scripts/sdg.sh status      # 看进度")
        _log("    ./scripts/sdg.sh stop        # 结束")
        _log("=" * 68)

    def on_shutdown(self) -> None:
        global _UPDATE_SUB, _CAPTURE
        try:
            from fasim.replicator.sdg import inference_observation
            inference_observation.stop()
        except Exception:
            pass
        try:
            from fasim.replicator.sdg import cinema_recorder as _cin

            if _cin._REC.get("active"):
                _cin.stop_record()
            if _cin._LIVE.get("active"):
                _cin.stop_live()
        except Exception:
            pass
        try:
            if _CAPTURE is not None and _CAPTURE._S.get("armed"):
                _CAPTURE.stop_capture()
        except Exception:  # noqa: BLE001
            pass
        _close_conn()
        srv = _SRV.get("sock")
        if srv is not None:
            try:
                srv.close()
            except OSError:
                pass
            _SRV["sock"] = None
        try:
            runtime.socket_path().unlink(missing_ok=True)
        except OSError:
            pass
        _UPDATE_SUB = None
        _CAPTURE = None
