"""Pass 1 stage trajectory + block-cue recorder (and optional live bypass capture).

Runs inside the Isaac Sim process (invoked via ``fasim.replicator.sdg`` Unix
socket). Strictly **read-only** on PhysX tensors:

  - Uses ``SimulationManager.get_physics_sim_view().create_rigid_body_view("/World/**")``
  - NEVER constructs ``experimental.prims.RigidPrim`` or mutates USD during Play
    (avoids the Isaac Sim 6.2 PhysX shape-resync / tensor-view invalidation bug).
  - Measured read cost on RTX 5090 (57 rigid bodies, LinkReal W2 + cabinet):
    ~0.002 ms per sample (virtually zero overhead on OCS2 / Nav2).
  - Records frames on an exact simulation-time grid (``sim_step * physics_dt``),
    completely decoupled from wall-clock RTF fluctuations.
"""

from __future__ import annotations

from collections import deque
import datetime
import fnmatch
import json
from pathlib import Path
import queue
import subprocess
import threading
import time
from typing import Any

import numpy as np
import yaml

from .cinema_director import (
    CameraDirector,
    CinemaScript,
    CueEvent,
    ScheduledShot,
    ShotSpec,
    TransitionSpec,
    apply_easing,
    load_cinema_script,
    look_at_to_usd_matrix,
)

_REC: dict[str, Any] = {
    "active": False,
    "sub": None,
}

_LIVE: dict[str, Any] = {
    "active": False,
    "phys_sub": None,
    "upd_sub": None,
}


def _log(msg: str) -> None:
    print(f"[SDG:cinema] {msg}", flush=True)


def _to_numpy_f32(x: Any) -> np.ndarray:
    if hasattr(x, "numpy"):
        return np.asarray(x.numpy(), dtype=np.float32)
    return np.asarray(x, dtype=np.float32)


def _get_physics_sim_view() -> Any:
    from isaacsim.core.simulation_manager import SimulationManager

    sv = SimulationManager.get_physics_sim_view()
    if sv is not None and getattr(sv, "is_valid", True):
        return sv
    sv_warp = getattr(SimulationManager, "_physics_sim_view__warp", None)
    if sv_warp is not None and getattr(sv_warp, "is_valid", True):
        return sv_warp
    return None


def _match_prim_pattern(path: str, pattern: str) -> bool:
    pat = str(pattern or "/World/**").strip()
    if not path.startswith("/"):
        return False
    if pat.endswith("/**"):
        prefix = pat[:-3].rstrip("/")
        return path == prefix or path.startswith(prefix + "/")
    return fnmatch.fnmatch(path, pat)


class _NewtonRigidBodyView:
    """Read-only RigidBodyView adapter backed by Newton's ``state_0.body_q`` GPU buffer."""

    def __init__(self, nstage: Any, indices: np.ndarray, prim_paths: list[str], scene_scale: float = 1.0) -> None:
        self._nstage = nstage
        self._indices = np.asarray(indices, dtype=np.int64)
        self.prim_paths = list(prim_paths)
        self.count = len(self.prim_paths)
        self._scene_scale = float(scene_scale)

    def get_transforms(self) -> np.ndarray:
        state = getattr(self._nstage, "state_0", None)
        body_q = getattr(state, "body_q", None) if state is not None else None
        if body_q is None:
            return np.empty((0, 7), dtype=np.float32)
        arr = _to_numpy_f32(body_q)
        if arr.ndim != 2 or arr.shape[1] != 7:
            return np.empty((0, 7), dtype=np.float32)
        out = arr[self._indices].copy()
        if abs(self._scene_scale - 1.0) > 1e-6:
            out[:, :3] *= self._scene_scale
        return out


class _NewtonStepSubscription:
    """Handle matching ``omni.physx`` subscription ``.unsubscribe()`` interface."""

    def __init__(self, sim_iface: Any, sub_id: int) -> None:
        self._sim_iface = sim_iface
        self._sub_id = sub_id

    def unsubscribe(self) -> None:
        if self._sub_id is not None:
            self._sim_iface.unsubscribe_physics_on_step_events(self._sub_id)
            self._sub_id = None


def _try_create_newton_rb_view(prim_pattern: str) -> _NewtonRigidBodyView | None:
    """Return a Newton-backed rigid-body view if Isaac Sim is currently stepping Newton."""
    try:
        import isaacsim.physics.newton.impl.extension as newton_ext
    except Exception:  # noqa: BLE001
        return None
    try:
        nstage = newton_ext.acquire_stage()
    except Exception:  # noqa: BLE001
        return None
    if nstage is None:
        return None
    model = getattr(nstage, "model", None)
    state = getattr(nstage, "state_0", None)
    if model is None or state is None or getattr(state, "body_q", None) is None:
        return None
    raw_labels = getattr(model, "body_label", None)
    if not raw_labels:
        return None

    indices: list[int] = []
    paths: list[str] = []
    seen: set[str] = set()
    for idx, raw_lbl in enumerate(raw_labels):
        lbl = str(raw_lbl or "").strip()
        if not lbl or lbl in seen or not _match_prim_pattern(lbl, prim_pattern):
            continue
        seen.add(lbl)
        indices.append(idx)
        paths.append(lbl)
    if not paths:
        return None

    scene_scale = 1.0
    try:
        import omni.usd
        from pxr import UsdGeom

        usd_stage = omni.usd.get_context().get_stage()
        if usd_stage is not None:
            mpu = float(UsdGeom.GetStageMetersPerUnit(usd_stage) or 1.0)
            if mpu > 0.0:
                scene_scale = 1.0 / mpu
    except Exception:  # noqa: BLE001
        pass

    return _NewtonRigidBodyView(nstage, np.asarray(indices, dtype=np.int64), paths, scene_scale=scene_scale)


def _get_physics_dt(default: float = 0.005, *, is_newton: bool = False) -> float:
    """Read true physics step dt (prefer USD PhysicsScene timeStepsPerSecond over Kit render dt)."""
    try:
        import omni.usd
        from pxr import UsdPhysics

        stage = omni.usd.get_context().get_stage()
        if stage is not None:
            attr_order = (
                ("newton:timeStepsPerSecond", "physxScene:timeStepsPerSecond")
                if is_newton
                else ("physxScene:timeStepsPerSecond", "newton:timeStepsPerSecond")
            )
            for prim in stage.Traverse():
                if prim.IsA(UsdPhysics.Scene):
                    for attr_name in attr_order:
                        attr = prim.GetAttribute(attr_name)
                        if attr and attr.IsValid():
                            hz = float(attr.Get() or 0.0)
                            if hz > 0.0:
                                return 1.0 / hz
    except Exception:  # noqa: BLE001
        pass
    try:
        from isaacsim.core.simulation_manager import SimulationManager

        dt = float(SimulationManager.get_physics_dt())
        if dt > 0.0:
            return dt
    except Exception:  # noqa: BLE001
        pass
    return float(default)


def _stage_metadata() -> dict[str, Any]:
    """Read current USD root path and top-level variant selections (read-only)."""
    info: dict[str, Any] = {"scene_usd": "", "variants": {}}
    try:
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return info
        root_layer = stage.GetRootLayer()
        info["scene_usd"] = str(root_layer.realPath or root_layer.identifier or "")
        variants: dict[str, dict[str, str]] = {}
        world = stage.GetPrimAtPath("/World")
        if world and world.IsValid():
            for child in world.GetChildren():
                vsets = child.GetVariantSets()
                names = list(vsets.GetNames())
                if not names:
                    continue
                sel = {}
                for nm in names:
                    val = vsets.GetVariantSet(nm).GetVariantSelection()
                    if val:
                        sel[nm] = str(val)
                if sel:
                    variants[str(child.GetPath())] = sel
        info["variants"] = variants
    except Exception as exc:  # noqa: BLE001
        _log(f"WARN reading stage metadata failed: {exc}")
    return info


def _default_take_dir(task_key: str = "") -> Path:
    from . import runtime

    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    tag = (task_key or "take").replace("/", "_").strip()
    return runtime.data_root() / "cinema_takes" / f"{stamp}_{tag}"


# ===========================================================================
# Pass 1: Zero-overhead stage rigid-body + cue recorder
# ===========================================================================


def start_record(
    *,
    take_dir: str = "",
    sample_fps: int = 30,
    scene_usd: str = "",
    robot_key: str = "",
    task_key: str = "",
    scene_preset: str = "",
    objects: dict[str, str] | None = None,
    active_object_prim: str = "",
    base_link_prim: str = "",
    camera_script: dict[str, Any] | str | None = None,
    prim_pattern: str = "/World/**",
) -> dict[str, Any]:
    """Start Pass 1 stage pose & block-cue recording (non-blocking)."""
    if _REC.get("active"):
        return {"ok": False, "error": "Cinema recording already active; call cinema_record_stop first"}

    import omni.timeline

    timeline = omni.timeline.get_timeline_interface()
    if not timeline.is_playing():
        return {"ok": False, "error": "Simulation timeline is not playing; start Play before recording"}

    eff_pattern = str(prim_pattern or "/World/**")
    backend_name = "physx"
    rb_view: Any = _try_create_newton_rb_view(eff_pattern)
    if rb_view is not None:
        backend_name = "newton"
    else:
        sim_view = _get_physics_sim_view()
        if sim_view is None:
            return {"ok": False, "error": "Physics SimulationView is unavailable; ensure PhysX or Newton is playing"}
        rb_view = sim_view.create_rigid_body_view(eff_pattern)
        if rb_view is None or int(getattr(rb_view, "count", 0)) <= 0:
            return {"ok": False, "error": f"No rigid bodies matched pattern {prim_pattern!r}"}

    paths = [str(p) for p in rb_view.prim_paths]
    physics_dt = _get_physics_dt(0.005, is_newton=(backend_name == "newton"))
    eff_fps = max(1, int(sample_fps or 30))
    sample_period = 1.0 / float(eff_fps)

    out_dir = Path(take_dir).expanduser().resolve() if str(take_dir or "").strip() else _default_take_dir(task_key)
    out_dir.mkdir(parents=True, exist_ok=True)

    stage_meta = _stage_metadata()
    eff_scene_usd = str(scene_usd or "").strip() or stage_meta["scene_usd"]

    # Snapshot initial camera script if passed as dict or path
    if camera_script is not None:
        try:
            script_out = out_dir / "camera_script.yaml"
            if isinstance(camera_script, str) and Path(camera_script).is_file():
                script_out.write_text(Path(camera_script).read_text(encoding="utf-8"), encoding="utf-8")
            elif isinstance(camera_script, dict):
                script_out.write_text(
                    yaml.safe_dump(camera_script, allow_unicode=True, sort_keys=False),
                    encoding="utf-8",
                )
        except Exception as exc:  # noqa: BLE001
            _log(f"WARN failed to snapshot camera_script.yaml: {exc}")

    now_wall = time.monotonic()
    _REC.clear()
    _REC.update(
        active=True,
        out_dir=out_dir,
        rb_view=rb_view,
        paths=paths,
        physics_dt=physics_dt,
        sim_time=0.0,
        sample_fps=eff_fps,
        sample_period=sample_period,
        step=0,
        next_sample_sim_t=0.0,
        sim_times=[],
        transforms=[],
        cues=[],
        errors=0,
        t0_wall=now_wall,
        meta={
            "schema_version": 1,
            "scene_usd": eff_scene_usd,
            "variants": stage_meta["variants"],
            "robot_key": str(robot_key or ""),
            "task_key": str(task_key or ""),
            "scene_preset": str(scene_preset or ""),
            "objects": {str(k): str(v) for k, v in (objects or {}).items()},
            "active_object_prim": str(active_object_prim or ""),
            "base_link_prim": str(base_link_prim or ""),
            "physics_dt": physics_dt,
            "physics_hz": round(1.0 / physics_dt, 3),
            "sample_fps": eff_fps,
            "prim_count": len(paths),
            "started_at": datetime.datetime.now().isoformat(timespec="seconds"),
        },
    )

    # Capture initial frame immediately at sim_t = 0.0
    try:
        tf0 = _to_numpy_f32(rb_view.get_transforms()).copy()
        if tf0.shape == (len(paths), 7) and np.all(np.isfinite(tf0)):
            _REC["sim_times"].append(0.0)
            _REC["transforms"].append(tf0)
            _REC["next_sample_sim_t"] = sample_period
    except Exception as exc:  # noqa: BLE001
        _log(f"WARN initial sample failed: {exc}")

    def _on_physics_step(dt: float) -> None:
        if not _REC.get("active"):
            return
        step_dt = float(dt) if (dt is not None and float(dt) > 0.0) else _REC["physics_dt"]
        _REC["step"] += 1
        _REC["sim_time"] += step_dt
        _REC["physics_dt"] = step_dt
        sim_t = _REC["sim_time"]
        if sim_t + 1e-9 < _REC["next_sample_sim_t"]:
            return
        try:
            tf = _to_numpy_f32(_REC["rb_view"].get_transforms())
            if tf.shape == (len(_REC["paths"]), 7):
                _REC["sim_times"].append(float(sim_t))
                _REC["transforms"].append(tf.copy())
            while _REC["next_sample_sim_t"] <= sim_t + 1e-9:
                _REC["next_sample_sim_t"] += _REC["sample_period"]
        except Exception as exc:  # noqa: BLE001
            _REC["errors"] += 1
            if _REC["errors"] <= 3:
                _log(f"WARN rigid-body sample error #{_REC['errors']}: {exc}")

    if backend_name == "newton":
        import omni.physics.core

        sim_iface = omni.physics.core.get_physics_simulation_interface()

        def _on_newton_step(step_dt: float, _ctx: Any = None) -> None:
            _on_physics_step(step_dt)

        sub_id = sim_iface.subscribe_physics_on_step_events(
            on_update=_on_newton_step,
            pre_step=False,
            order=0,
        )
        sub = _NewtonStepSubscription(sim_iface, sub_id)
    else:
        import omni.physx

        sub = omni.physx.get_physx_interface().subscribe_physics_step_events(_on_physics_step)
    _REC["sub"] = sub

    _log(
        f"Pass 1 recording started [{backend_name}] -> {out_dir} "
        f"({len(paths)} rigid bodies @ {eff_fps}Hz sim-time, physics_dt={physics_dt*1000:.2f}ms)"
    )
    return {
        "ok": True,
        "take_dir": str(out_dir),
        "prim_count": len(paths),
        "sample_fps": eff_fps,
        "physics_dt": physics_dt,
        "scene_usd": eff_scene_usd,
    }


def record_cue(payload: dict[str, Any]) -> dict[str, Any]:
    """Stamp a motion-generation block/stage cue with exact recorder sim_time."""
    if not _REC.get("active"):
        return {"ok": False, "error": "Cinema recording is not active"}
    sim_t = float(_REC.get("sim_time", 0.0))
    wall_t = float(time.monotonic() - _REC["t0_wall"])
    entry = {
        "sim_time": sim_t,
        "wall_time": wall_t,
        "ros_sim_time": payload.get("ros_sim_time"),
        "block_id": str(payload.get("block_id") or payload.get("block") or ""),
        "skill": str(payload.get("skill") or ""),
        "phase": str(payload.get("phase") or payload.get("on") or "pre").strip().lower(),
        "segment": int(payload.get("segment", 0) or 0),
        "task_key": str(payload.get("task_key") or _REC["meta"].get("task_key") or ""),
        "scene": str(payload.get("scene") or _REC["meta"].get("scene_preset") or ""),
        "active_object_prim": str(
            payload.get("active_object_prim") or _REC["meta"].get("active_object_prim") or ""
        ),
        "objects": dict(payload.get("objects") or _REC["meta"].get("objects") or {}),
    }
    _REC["cues"].append(entry)
    return {"ok": True, "sim_time": sim_t, "cue_count": len(_REC["cues"])}


def record_status() -> dict[str, Any]:
    if not _REC.get("active"):
        return {"ok": True, "active": False}
    sim_t = float(_REC.get("sim_time", 0.0))
    wall_t = max(1e-6, time.monotonic() - _REC["t0_wall"])
    return {
        "ok": True,
        "active": True,
        "take_dir": str(_REC["out_dir"]),
        "frames": len(_REC["sim_times"]),
        "cues": len(_REC["cues"]),
        "sim_time": round(sim_t, 3),
        "wall_time": round(wall_t, 3),
        "effective_rtf": round(sim_t / wall_t, 3),
        "errors": int(_REC["errors"]),
    }


def stop_record() -> dict[str, Any]:
    """Stop Pass 1 recording and flush ``stage_track.npz`` + ``cues.json`` atomically."""
    if not _REC.get("active"):
        return {"ok": False, "error": "Cinema recording is not active"}

    _REC["active"] = False
    sub = _REC.get("sub")
    if sub is not None:
        try:
            sub.unsubscribe()
        except Exception as exc:  # noqa: BLE001
            _log(f"WARN unsubscribe failed: {exc}")
    _REC["sub"] = None

    out_dir: Path = _REC["out_dir"]
    paths: list[str] = _REC["paths"]
    sim_times_list: list[float] = _REC["sim_times"]
    transforms_list: list[np.ndarray] = _REC["transforms"]
    wall_s = max(1e-6, time.monotonic() - _REC["t0_wall"])
    total_sim_s = float(_REC.get("sim_time", 0.0))

    if not transforms_list:
        return {
            "ok": False,
            "error": "No frames were recorded (check timeline was playing)",
            "take_dir": str(out_dir),
        }

    sim_times = np.asarray(sim_times_list, dtype=np.float64)
    transforms = np.stack(transforms_list, axis=0).astype(np.float32)

    track_path = out_dir / "stage_track.npz"
    np.savez_compressed(
        track_path,
        paths=np.array(paths, dtype=object),
        sim_times=sim_times,
        transforms=transforms,
    )

    meta = dict(_REC["meta"])
    eff_phys_dt = float(_REC.get("physics_dt", meta.get("physics_dt", 0.005)))
    meta.update(
        physics_dt=eff_phys_dt,
        physics_hz=round(1.0 / max(eff_phys_dt, 1e-9), 3),
        frames=int(transforms.shape[0]),
        duration_sim_s=round(float(sim_times[-1] - sim_times[0]) if len(sim_times) > 1 else 0.0, 4),
        total_physics_steps=int(_REC["step"]),
        total_sim_s=round(total_sim_s, 4),
        wall_s=round(wall_s, 3),
        effective_rtf=round(total_sim_s / wall_s, 3),
        cue_count=len(_REC["cues"]),
        errors=int(_REC["errors"]),
        finished_at=datetime.datetime.now().isoformat(timespec="seconds"),
    )

    cues_path = out_dir / "cues.json"
    cues_path.write_text(
        json.dumps({"meta": meta, "cues": _REC["cues"]}, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )

    size_mb = track_path.stat().st_size / (1024.0 * 1024.0)
    _log(
        f"Pass 1 complete: {transforms.shape[0]} frames, {len(paths)} prims, "
        f"{len(_REC['cues'])} cues, sim={meta['duration_sim_s']:.2f}s "
        f"(wall={wall_s:.1f}s, RTF={meta['effective_rtf']:.2f}) -> {track_path} ({size_mb:.2f} MB)"
    )

    _REC.clear()
    _REC["active"] = False
    return {
        "ok": True,
        "take_dir": str(out_dir),
        "stage_track": str(track_path),
        "cues_json": str(cues_path),
        "frames": meta["frames"],
        "prim_count": len(paths),
        "cue_count": meta["cue_count"],
        "duration_sim_s": meta["duration_sim_s"],
        "wall_s": meta["wall_s"],
        "effective_rtf": meta["effective_rtf"],
        "size_mb": round(size_mb, 2),
    }


# ===========================================================================
# Optional Single-Pass Live Mode (RaytracedLighting bypass -> ffmpeg MP4)
# ===========================================================================


class _AsyncFFmpegWriter:
    """Background thread piping raw RGB24 frames to ffmpeg without stalling Kit."""

    def __init__(self, out_path: Path, width: int, height: int, fps: int, crf: int = 18) -> None:
        self.out_path = out_path
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        cmd = [
            "ffmpeg",
            "-y",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-vcodec",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            f"{width}x{height}",
            "-r",
            str(fps),
            "-i",
            "-",
            "-an",
            "-vcodec",
            "libx264",
            "-preset",
            "fast",
            "-crf",
            str(crf),
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(self.out_path),
        ]
        self._proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
        self._q: queue.Queue[bytes | None] = queue.Queue(maxsize=64)
        self.frames_written = 0
        self.dropped = 0
        self.error: str | None = None
        self._thread = threading.Thread(target=self._loop, name="fasim_cinema_ffmpeg", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        assert self._proc.stdin is not None
        try:
            while True:
                item = self._q.get()
                if item is None:
                    break
                self._proc.stdin.write(item)
                self.frames_written += 1
        except Exception as exc:  # noqa: BLE001
            self.error = str(exc)
        finally:
            try:
                self._proc.stdin.close()
            except Exception:  # noqa: BLE001
                pass

    def push(self, rgb_u8: np.ndarray) -> None:
        raw = np.ascontiguousarray(rgb_u8[..., :3], dtype=np.uint8).tobytes()
        try:
            self._q.put_nowait(raw)
        except queue.Full:
            self.dropped += 1

    def close(self) -> int:
        self._q.put(None)
        self._thread.join(timeout=30.0)
        rc = self._proc.wait(timeout=30.0)
        return int(rc)


def _set_usd_camera_pose(stage: Any, cam_path: str, mat_np: np.ndarray, focal_length: float) -> None:
    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(cam_path)
    if not prim or not prim.IsValid():
        return
    cam = UsdGeom.Camera(prim)
    cam.GetFocalLengthAttr().Set(float(focal_length))
    m = Gf.Matrix4d(
        float(mat_np[0, 0]), float(mat_np[0, 1]), float(mat_np[0, 2]), float(mat_np[0, 3]),
        float(mat_np[1, 0]), float(mat_np[1, 1]), float(mat_np[1, 2]), float(mat_np[1, 3]),
        float(mat_np[2, 0]), float(mat_np[2, 1]), float(mat_np[2, 2]), float(mat_np[2, 3]),
        float(mat_np[3, 0]), float(mat_np[3, 1]), float(mat_np[3, 2]), float(mat_np[3, 3]),
    )
    xf = UsdGeom.Xformable(prim)
    ops = xf.GetOrderedXformOps()
    if len(ops) == 1 and ops[0].GetOpName() == "xformOp:transform":
        ops[0].Set(m)
    else:
        xf.ClearXformOpOrder()
        xf.AddTransformOp(UsdGeom.XformOp.PrecisionDouble).Set(m)


def start_live(
    *,
    output_mp4: str,
    camera_script: dict[str, Any] | str | None = None,
    fps: int | None = None,
    width: int | None = None,
    height: int | None = None,
    objects: dict[str, str] | None = None,
    active_object_prim: str = "",
    base_link_prim: str = "",
) -> dict[str, Any]:
    """Start optional single-pass live cinematography MP4 capture inside Isaac."""
    if _LIVE.get("active"):
        return {"ok": False, "error": "Live cinema capture already active"}

    import omni.kit.app
    import omni.physx
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from pxr import Gf, UsdGeom

    timeline = omni.timeline.get_timeline_interface()
    if not timeline.is_playing():
        return {"ok": False, "error": "Simulation timeline is not playing"}

    stage = omni.usd.get_context().get_stage()
    script = load_cinema_script(camera_script)
    eff_fps = max(1, int(fps or script.fps or 30))
    eff_w = int(width or script.resolution[0])
    eff_h = int(height or script.resolution[1])

    cam_path = script.camera_prim
    cam_prim = UsdGeom.Camera.Define(stage, cam_path)
    cam_prim.GetHorizontalApertureAttr().Set(float(script.horizontal_aperture))
    cam_prim.GetFocalLengthAttr().Set(float(script.default_focal_length))
    cam_prim.GetClippingRangeAttr().Set(Gf.Vec2f(*script.clipping_range))

    # Reuse render product + rgb annotator (never destroy rp; see live_capture.py)
    cache = _LIVE.setdefault("_rp_cache", {})
    key = f"{cam_path}@{eff_w}x{eff_h}"
    rp = cache.get(key)
    if rp is None:
        rp = rep.create.render_product(cam_path, (eff_w, eff_h))
        cache[key] = rp
    ann_cache = _LIVE.setdefault("_ann_cache", {})
    rgb_ann = ann_cache.get(key)
    if rgb_ann is None:
        rgb_ann = rep.annotators.get("rgb")
        ann_cache[key] = rgb_ann
    rgb_ann.attach(rp)

    sim_view = _get_physics_sim_view()
    rb_view = sim_view.create_rigid_body_view("/World/**") if sim_view is not None else None
    rb_idx = {str(p): i for i, p in enumerate(rb_view.prim_paths)} if rb_view is not None else {}

    director = CameraDirector(
        script,
        objects_map=objects,
        active_object_prim=active_object_prim,
        base_link_prim=base_link_prim,
    )
    default_sched = ScheduledShot(
        shot=ShotSpec(
            name="default_overview",
            mode="static",
            eye=script.default_eye,
            look_at=script.default_look_at,
            focal_length=script.default_focal_length,
            transition=TransitionSpec(kind="cut", duration_sim_s=0.0),
        ),
        start_sim_t=0.0,
        end_sim_t=1e9,
    )

    out_mp4 = Path(output_mp4).expanduser().resolve()
    writer = _AsyncFFmpegWriter(out_mp4, eff_w, eff_h, eff_fps)
    physics_dt = _get_physics_dt(0.005)

    _LIVE.update(
        active=True,
        stage=stage,
        cam_path=cam_path,
        rp=rp,
        rgb_ann=rgb_ann,
        rb_view=rb_view,
        rb_idx=rb_idx,
        script=script,
        director=director,
        active_sched=default_sched,
        prev_sched=None,
        writer=writer,
        out_mp4=out_mp4,
        fps=eff_fps,
        size=(eff_w, eff_h),
        physics_dt=physics_dt,
        sim_time=0.0,
        step=0,
        next_frame_sim_t=0.0,
        pending_capture=False,
        t0_wall=time.monotonic(),
    )

    # Set initial camera pose immediately
    m0 = look_at_to_usd_matrix(script.default_eye, script.default_look_at)
    _set_usd_camera_pose(stage, cam_path, m0, script.default_focal_length)

    def _pose_lookup(prim_path: str, _sim_t: float) -> tuple[np.ndarray, np.ndarray] | None:
        v = _LIVE.get("rb_view")
        if v is None:
            return None
        idx_map = _LIVE["rb_idx"]
        idx = idx_map.get(prim_path)
        if idx is None:
            for p, i in idx_map.items():
                if prim_path.startswith(p + "/") or p.startswith(prim_path + "/"):
                    idx = i
                    break
        if idx is None:
            return None
        tfs = _to_numpy_f32(v.get_transforms())
        row = tfs[idx].astype(np.float64)
        return row[:3], row[3:7]

    def _on_phys(dt: float) -> None:
        if not _LIVE.get("active"):
            return
        step_dt = float(dt) if (dt is not None and float(dt) > 0.0) else _LIVE["physics_dt"]
        _LIVE["step"] += 1
        _LIVE["sim_time"] += step_dt
        _LIVE["physics_dt"] = step_dt
        sim_t = _LIVE["sim_time"]
        if sim_t + 1e-9 >= _LIVE["next_frame_sim_t"]:
            _LIVE["pending_capture"] = True
            period = 1.0 / float(_LIVE["fps"])
            while _LIVE["next_frame_sim_t"] <= sim_t + 1e-9:
                _LIVE["next_frame_sim_t"] += period

    def _on_update(_evt: Any) -> None:
        if not _LIVE.get("active"):
            return
        sim_t = float(_LIVE.get("sim_time", 0.0))
        cur: ScheduledShot = _LIVE["active_sched"]
        prev: ScheduledShot | None = _LIVE.get("prev_sched")
        alpha = 1.0
        if (
            prev is not None
            and cur.shot.transition.kind == "blend"
            and cur.shot.transition.duration_sim_s > 1e-6
        ):
            u = (sim_t - cur.start_sim_t) / cur.shot.transition.duration_sim_s
            if u < 1.0:
                alpha = apply_easing(u, cur.shot.transition.easing)
        from .cinema_director import RenderFramePlan

        plan = RenderFramePlan(
            frame_idx=_LIVE["writer"].frames_written,
            video_t=sim_t,
            sim_t=sim_t,
            active=cur,
            prev=prev if alpha < 1.0 else None,
            blend_alpha=alpha,
            current_block_id="",
            speed=1.0,
        )
        res = _LIVE["director"].evaluate_frame(plan, _pose_lookup, use_filter=True)
        _set_usd_camera_pose(_LIVE["stage"], _LIVE["cam_path"], res.world_matrix, res.focal_length)

        if _LIVE.get("pending_capture"):
            _LIVE["pending_capture"] = False
            try:
                rgb = _LIVE["rgb_ann"].get_data()
                arr = np.asarray(rgb)
                if arr.ndim == 3 and arr.shape[:2] == (_LIVE["size"][1], _LIVE["size"][0]):
                    _LIVE["writer"].push(arr)
            except Exception as exc:  # noqa: BLE001
                _log(f"WARN live frame grab failed: {exc}")

    _LIVE["phys_sub"] = omni.physx.get_physx_interface().subscribe_physics_step_events(_on_phys)
    _LIVE["upd_sub"] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
        _on_update, name="fasim.sdg.cinema_live"
    )
    _log(f"Live cinema started -> {out_mp4} ({eff_w}x{eff_h} @ {eff_fps}fps)")
    return {"ok": True, "output_mp4": str(out_mp4), "fps": eff_fps, "resolution": [eff_w, eff_h]}


def live_cue(payload: dict[str, Any]) -> dict[str, Any]:
    """Trigger matching shot in live mode when a block cue arrives."""
    if not _LIVE.get("active"):
        return {"ok": False, "error": "Live cinema capture is not active"}
    sim_t = float(_LIVE.get("sim_time", 0.0))
    cue = CueEvent.from_dict({**payload, "sim_time": sim_t})
    script: CinemaScript = _LIVE["script"]
    matched_shot: ShotSpec | None = None
    for shot in script.shots:
        tr = shot.trigger
        if tr.block and tr.block != cue.block_id:
            continue
        if tr.skill and tr.skill != cue.skill:
            continue
        if tr.on and tr.on != cue.phase:
            continue
        if tr.segment is not None and tr.segment != cue.segment:
            continue
        if not tr.block and not tr.skill:
            continue
        matched_shot = shot
    if matched_shot is not None:
        _LIVE["prev_sched"] = _LIVE["active_sched"]
        _LIVE["active_sched"] = ScheduledShot(
            shot=matched_shot,
            start_sim_t=sim_t,
            end_sim_t=1e9,
            matched_cue=cue,
        )
        _log(f"Live shot -> {matched_shot.name} ({matched_shot.mode}) at sim_t={sim_t:.2f}s")
        return {"ok": True, "shot": matched_shot.name, "sim_time": sim_t}
    return {"ok": True, "shot": None, "sim_time": sim_t}


def stop_live() -> dict[str, Any]:
    """Stop live cinema capture and finalize MP4."""
    if not _LIVE.get("active"):
        return {"ok": False, "error": "Live cinema capture is not active"}
    _LIVE["active"] = False
    for k in ("phys_sub", "upd_sub"):
        sub = _LIVE.get(k)
        if sub is not None:
            try:
                sub.unsubscribe()
            except Exception:  # noqa: BLE001
                pass
            _LIVE[k] = None
    try:
        _LIVE["rgb_ann"].detach(_LIVE["rp"])
    except Exception:  # noqa: BLE001
        pass
    writer: _AsyncFFmpegWriter = _LIVE["writer"]
    rc = writer.close()
    out_mp4 = str(_LIVE["out_mp4"])
    _log(f"Live cinema stopped -> {out_mp4} (frames={writer.frames_written}, dropped={writer.dropped}, rc={rc})")
    return {
        "ok": rc == 0 and not writer.error,
        "output_mp4": out_mp4,
        "frames": writer.frames_written,
        "dropped": writer.dropped,
        "ffmpeg_rc": rc,
        "error": writer.error,
    }
