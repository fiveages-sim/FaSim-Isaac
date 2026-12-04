"""逐帧判断插入任务是否完成；不是通用任务成功判定器。

配置通过 done_when 指定物体/架子 label、架子局部孔偏移和阈值。
每帧由架子当前位姿计算孔的世界位置，检查物体中心的水平距离、
相对世界高度 dz = object_z - hole_z，以及物体 +Z 与世界 +Z 的夹角。
自动采集使用 evaluate_on_stop：只缓存最后连续帧，完整编排结束后判定。
直接采集可沿用旧逐帧锁存模式；两种模式都不负责机器人动作。

当前默认值来自试管入架参考任务，G1/G1D 均可使用相应任务配置。
换物体、孔或插入方向需要重新标定；其他任务需要另写判据。
缺物体/架子位置或架子姿态时不判成功；最终判定还要求倾角判据使用的
物体姿态完整有限。旧锁存模式缺物体姿态时仍跳过倾角检查。
"""

from __future__ import annotations

from collections import deque

import numpy as np

#: 参考资产 hole_3 的局部偏移（米）；新任务通过 done_when.hole_offset 覆盖。
HOLE_3_LOCAL = (-0.021, -0.010, 0.110)

#: 参考任务阈值，不保证适合其他孔间距、物体尺寸或邻孔判别。
DEFAULT_XY_TOL_M = 0.025

#: 世界 z 差的上限（毫米）：负值表示物体中心低于孔参考点。
DEFAULT_DZ_INSIDE_MM = -60.0

#: 物体局部 +Z 与世界 +Z 的最大夹角（度）。
DEFAULT_MAX_TILT_DEG = 30.0


def _quat_rotate_wxyz(q, v) -> np.ndarray:
    """wxyz 四元数旋转向量（与 Isaac/UsdGeom 同约定）。"""
    w, x, y, z = (float(t) for t in np.asarray(q).reshape(-1)[:4])
    vx, vy, vz = (float(t) for t in np.asarray(v).reshape(-1)[:3])
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return np.array([
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    ])


def tilt_deg_from_upright(quat_wxyz) -> float:
    """物体局部 +Z 轴与**世界竖直**方向的夹角（度）。

    试管在资产里是沿 +Z 竖立的，所以「+Z 偏离竖直多少度」就是它的倾倒角。
    该函数不判断任务是否成功，阈值由调用方配置。
    """
    axis = _quat_rotate_wxyz(quat_wxyz, np.array([0.0, 0.0, 1.0]))
    cos = float(np.clip(axis[2], -1.0, 1.0))   # 与世界 +Z 的夹角
    return float(np.degrees(np.arccos(cos)))


def load_config(task_config) -> dict | None:
    """从任务配置取 ``done_when`` 段；没有就返回 None（不启用完成检测）。"""
    if task_config is None:
        return None
    cfg = getattr(task_config, "done_when", None)
    if cfg is None and isinstance(task_config, dict):
        cfg = task_config.get("done_when")
    if not cfg:
        return None
    return dict(cfg)


def resolve_hole_offset(cfg: dict) -> np.ndarray:
    """孔位的局部偏移：配置优先，否则用实测的 hole_3 常量。"""
    raw = cfg.get("hole_offset")
    if raw is None:
        return np.asarray(HOLE_3_LOCAL, dtype=np.float64)
    arr = np.asarray(raw, dtype=np.float64).reshape(-1)
    if arr.size != 3:
        raise ValueError(f"done_when.hole_offset 需要 3 个数，得到 {raw!r}")
    return arr


class CompletionChecker:
    """逐帧判断任务是否完成。

    用法（在 ``live_capture.arm_capture`` 里建、在 ``_emit_frame`` 里喂）::

        checker = CompletionChecker(cfg)          # cfg = done_when 段
        ...
        verdict = checker.update(payload)         # 每帧一次
        if verdict is not None:
            # verdict = {"reason": ..., "d_xy_mm": ..., ...}
            ...
    """

    def __init__(self, cfg: dict):
        self.cfg = dict(cfg or {})
        self.object_label = str(self.cfg.get("object") or "test_tube")
        self.rack_label = str(self.cfg.get("rack") or "test_tube_rack")
        self.tol_m = float(self.cfg.get("xy_tol_m", DEFAULT_XY_TOL_M))
        # z 判据：物体中心相对孔参考点的世界高度差上限（mm）。
        # 设为 None 可关掉。
        raw_dz = self.cfg.get("dz_inside_mm", DEFAULT_DZ_INSIDE_MM)
        self.dz_inside_mm = None if raw_dz is None else float(raw_dz)
        # 姿态判据：允许的倾角由任务配置决定。
        raw_tilt = self.cfg.get("max_tilt_deg", DEFAULT_MAX_TILT_DEG)
        self.max_tilt_deg = None if raw_tilt is None else float(raw_tilt)
        self.hole_offset = resolve_hole_offset(self.cfg)
        # 连续多少帧满足才算（防抖：试管经过孔口上方时会瞬间重合）
        self.min_consecutive = max(1, int(self.cfg.get("consecutive_frames", 8)))
        # 完成后是否立即停；False 时只返回判定，由外部决定（默认 True）
        self.evaluate_on_stop = bool(self.cfg.get("evaluate_on_stop", False))
        self.stop_on_complete = (not self.evaluate_on_stop
                                 and bool(self.cfg.get("stop_on_complete", True)))
        self._final_window = deque(maxlen=self.min_consecutive)

        self._streak = 0
        self._done = False
        self._last_d_xy_mm: float | None = None
        self._last_dz_mm: float | None = None
        self._last_tilt_deg: float | None = None
        self._done_frame: int | None = None

    def update(self, payload: dict) -> dict | None:
        """喂一帧。完成时返回判定 dict，否则返回 None（之后不再返回）。"""
        if self.evaluate_on_stop:
            # Keep only object state, never camera arrays. Outcome is evaluated
            # after the full orchestration, so an earlier success cannot latch.
            keys = [f"obj/{label}_{field}" for label in (self.object_label, self.rack_label)
                    for field in ("pos", "quat")]
            self._final_window.append({key: np.array(payload[key], copy=True)
                                       for key in keys if key in payload}
                                      | {"frame": payload.get("frame", -1)})
            return None
        if self._done:
            return None

        op = payload.get(f"obj/{self.object_label}_pos")
        rp = payload.get(f"obj/{self.rack_label}_pos")
        rq = payload.get(f"obj/{self.rack_label}_quat")
        if op is None or rp is None or rq is None:
            # 缺字段：不判（可能配置写错 label，或该任务没采物体位姿）
            self._streak = 0
            return None

        tube = np.asarray(op, dtype=np.float64).reshape(-1)[:3]
        rack_pos = np.asarray(rp, dtype=np.float64).reshape(-1)[:3]
        rack_quat = np.asarray(rq, dtype=np.float64).reshape(-1)[:4]

        # 随机化后架子会动 → hole 世界位置每帧现算
        hole = rack_pos + _quat_rotate_wxyz(rack_quat, self.hole_offset)
        d_xy = float(np.linalg.norm(tube[:2] - hole[:2]))
        dz_mm = float((tube[2] - hole[2]) * 1000.0)
        self._last_d_xy_mm = d_xy * 1000.0
        self._last_dz_mm = dz_mm

        # 姿态：需要 test_tube_quat。没采就跳过这条判据（不因此判失败）。
        tq = payload.get(f"obj/{self.object_label}_quat")
        tilt = None
        if tq is not None:
            tilt = tilt_deg_from_upright(np.asarray(tq, dtype=np.float64).reshape(-1)[:4])
            self._last_tilt_deg = tilt

        xy_ok = d_xy <= self.tol_m
        z_ok = (self.dz_inside_mm is None) or (dz_mm <= self.dz_inside_mm)
        tilt_ok = (
            self.max_tilt_deg is None
            or tilt is None
            or tilt <= self.max_tilt_deg
        )

        if xy_ok and z_ok and tilt_ok:
            self._streak += 1
        else:
            self._streak = 0

        if self._streak < self.min_consecutive:
            return None

        self._done = True
        self._done_frame = int(payload.get("frame", -1))
        return {
            "reason": "task_completed",
            "object": self.object_label,
            "rack": self.rack_label,
            "d_xy_mm": round(self._last_d_xy_mm, 2),
            "dz_mm": round(dz_mm, 2),
            "tilt_deg": None if tilt is None else round(tilt, 2),
            "xy_tol_m": self.tol_m,
            "dz_inside_mm": self.dz_inside_mm,
            "max_tilt_deg": self.max_tilt_deg,
            "consecutive_frames": self._streak,
            "frame": self._done_frame,
        }

    def finalize(self) -> dict | None:
        """Evaluate the final consecutive frames without affecting motion."""
        if not self.evaluate_on_stop:
            return None
        checker = CompletionChecker(dict(self.cfg, evaluate_on_stop=False, stop_on_complete=False))
        verdict = None
        required = [f"obj/{self.object_label}_pos", f"obj/{self.rack_label}_pos",
                    f"obj/{self.rack_label}_quat"]
        if self.max_tilt_deg is not None:
            required.append(f"obj/{self.object_label}_quat")
        for payload in self._final_window:
            valid = all(key in payload and np.asarray(payload[key]).size == (4 if key.endswith('_quat') else 3)
                        and np.isfinite(payload[key]).all() for key in required)
            verdict = checker.update(payload if valid else {})
        self._streak = checker._streak
        self._done = checker._done
        self._done_frame = checker._done_frame
        self._last_d_xy_mm = checker._last_d_xy_mm
        self._last_dz_mm = checker._last_dz_mm
        self._last_tilt_deg = checker._last_tilt_deg
        return verdict

    def status(self) -> dict:
        """当前状态（供 socket status 查询/日志）。"""
        return {
            "enabled": True,
            "evaluate_on_stop": self.evaluate_on_stop,
            "object": self.object_label,
            "rack": self.rack_label,
            "xy_tol_mm": round(self.tol_m * 1000.0, 2),
            "dz_inside_mm": self.dz_inside_mm,
            "max_tilt_deg": self.max_tilt_deg,
            "consecutive_frames": self.min_consecutive,
            "streak": self._streak,
            "done": self._done,
            "done_frame": self._done_frame,
            "last_d_xy_mm": (
                round(self._last_d_xy_mm, 2)
                if self._last_d_xy_mm is not None else None
            ),
            "last_dz_mm": (
                round(self._last_dz_mm, 2)
                if self._last_dz_mm is not None else None
            ),
            "last_tilt_deg": (
                round(self._last_tilt_deg, 2)
                if self._last_tilt_deg is not None else None
            ),
        }
