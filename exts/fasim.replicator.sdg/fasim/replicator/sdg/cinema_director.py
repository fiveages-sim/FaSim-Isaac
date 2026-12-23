"""Declarative cinematography director & simulation-time timeline engine.

Pure Python + NumPy (zero Isaac Sim / USD / ROS imports) so the same camera
script and math run identically in:
  - Pass 2 offline headless renderer (deterministic interpolation on ``StageTrack``)
  - Optional live bypass capture inside Isaac Sim
  - Fast offline unit tests and keyframe/timeline previews

Coordinate convention (USD / Isaac Sim Z-up right-handed):
  - World up = ``(0, 0, 1)``
  - USD Camera local axes: ``+X`` right, ``+Y`` up, ``-Z`` viewing direction
  - Quaternions stored in ``StageTrack`` follow ``omni.physics.tensors`` order:
    ``(qx, qy, qz, qw)``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence

import numpy as np
import yaml


# ---------------------------------------------------------------------------
# Math helpers
# ---------------------------------------------------------------------------


def _as_vec3(val: Sequence[float] | np.ndarray, default: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> np.ndarray:
    if val is None:
        return np.asarray(default, dtype=np.float64)
    arr = np.asarray(val, dtype=np.float64).reshape(-1)
    if arr.size != 3:
        raise ValueError(f"Expected 3-vector, got shape {arr.shape}: {val!r}")
    return arr.copy()


def _quat_normalize_xyzw(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64).reshape(4)
    n = float(np.linalg.norm(q))
    if n < 1e-12 or not np.all(np.isfinite(q)):
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    return q / n


def quat_slerp_xyzw(q0: np.ndarray, q1: np.ndarray, t: float) -> np.ndarray:
    """Spherical linear interpolation between two ``(qx, qy, qz, qw)`` quaternions."""
    a = _quat_normalize_xyzw(q0)
    b = _quat_normalize_xyzw(q1)
    dot = float(np.dot(a, b))
    if dot < 0.0:
        b = -b
        dot = -dot
    t = float(np.clip(t, 0.0, 1.0))
    if dot > 0.9995:
        return _quat_normalize_xyzw(a + t * (b - a))
    theta_0 = math.acos(min(1.0, max(-1.0, dot)))
    sin_theta_0 = math.sin(theta_0)
    if abs(sin_theta_0) < 1e-12:
        return a
    s0 = math.sin((1.0 - t) * theta_0) / sin_theta_0
    s1 = math.sin(t * theta_0) / sin_theta_0
    return _quat_normalize_xyzw(s0 * a + s1 * b)


def quat_rotate_xyzw(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate 3-vector ``v`` by unit quaternion ``(qx, qy, qz, qw)``."""
    qx, qy, qz, qw = _quat_normalize_xyzw(q)
    vx, vy, vz = float(v[0]), float(v[1]), float(v[2])
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return np.array(
        [
            vx + qw * tx + (qy * tz - qz * ty),
            vy + qw * ty + (qz * tx - qx * tz),
            vz + qw * tz + (qx * ty - qy * tx),
        ],
        dtype=np.float64,
    )


def quat_yaw_xyzw(q: np.ndarray) -> float:
    """Extract world-Z yaw (radians) from ``(qx, qy, qz, qw)``."""
    qx, qy, qz, qw = _quat_normalize_xyzw(q)
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def rotate_z(v: np.ndarray, yaw_rad: float) -> np.ndarray:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    return np.array(
        [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]],
        dtype=np.float64,
    )


def apply_easing(u: float, easing: str = "smoothstep") -> float:
    u = float(np.clip(u, 0.0, 1.0))
    mode = str(easing or "smoothstep").strip().lower()
    if mode == "linear":
        return u
    if mode in ("smootherstep", "quintic"):
        return u * u * u * (u * (u * 6.0 - 15.0) + 10.0)
    if mode in ("ease_in", "quad_in"):
        return u * u
    if mode in ("ease_out", "quad_out"):
        return 1.0 - (1.0 - u) * (1.0 - u)
    if mode in ("ease_in_out", "cosine"):
        return 0.5 - 0.5 * math.cos(math.pi * u)
    # Default: cubic smoothstep
    return u * u * (3.0 - 2.0 * u)


def look_at_to_usd_matrix(
    eye: Sequence[float] | np.ndarray,
    target: Sequence[float] | np.ndarray,
    up: Sequence[float] | np.ndarray = (0.0, 0.0, 1.0),
) -> np.ndarray:
    """Return 4x4 row-vector USD camera world transform matrix (``Gf.Matrix4d`` layout).

    USD cameras look down ``-Z``, with ``+X`` right and ``+Y`` up.
    In USD row-vector convention (``p_world = p_local @ M``), rows 0..2 are the
    camera's local ``X, Y, Z`` axes expressed in world space and row 3 is ``eye``.
    """
    eye_v = _as_vec3(eye)
    tgt_v = _as_vec3(target)
    up_v = _as_vec3(up, (0.0, 0.0, 1.0))

    fwd = tgt_v - eye_v
    fwd_norm = float(np.linalg.norm(fwd))
    if fwd_norm < 1e-9:
        fwd = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    else:
        fwd = fwd / fwd_norm

    up_norm = float(np.linalg.norm(up_v))
    up_v = up_v / up_norm if up_norm > 1e-9 else np.array([0.0, 0.0, 1.0], dtype=np.float64)

    # Guard against looking nearly straight up/down along world Z
    if abs(float(np.dot(fwd, up_v))) > 0.999:
        alt = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        if abs(float(np.dot(fwd, alt))) > 0.999:
            alt = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        up_v = alt

    right = np.cross(fwd, up_v)
    right = right / max(float(np.linalg.norm(right)), 1e-12)
    cam_up = np.cross(right, fwd)
    cam_up = cam_up / max(float(np.linalg.norm(cam_up)), 1e-12)
    cam_z = -fwd

    m = np.eye(4, dtype=np.float64)
    m[0, :3] = right
    m[1, :3] = cam_up
    m[2, :3] = cam_z
    m[3, :3] = eye_v
    return m


# ---------------------------------------------------------------------------
# Data models
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class CueEvent:
    sim_time: float
    block_id: str = ""
    skill: str = ""
    phase: str = "pre"  # "pre" | "post" | "start" | "end"
    segment: int = 0
    task_key: str = ""
    scene: str = ""
    active_object_prim: str = ""
    objects: dict[str, str] = field(default_factory=dict)
    wall_time: float = 0.0

    @classmethod
    def from_dict(cls, d: Mapping[str, Any]) -> "CueEvent":
        raw_objs = d.get("objects")
        objs = {str(k): str(v) for k, v in raw_objs.items()} if isinstance(raw_objs, Mapping) else {}
        return cls(
            sim_time=float(d.get("sim_time", 0.0) or 0.0),
            block_id=str(d.get("block_id") or d.get("block") or ""),
            skill=str(d.get("skill") or ""),
            phase=str(d.get("phase") or d.get("on") or "pre").strip().lower(),
            segment=int(d.get("segment", 0) or 0),
            task_key=str(d.get("task_key") or ""),
            scene=str(d.get("scene") or ""),
            active_object_prim=str(d.get("active_object_prim") or ""),
            objects=objs,
            wall_time=float(d.get("wall_time", 0.0) or 0.0),
        )


@dataclass(frozen=True)
class TransitionSpec:
    kind: str = "blend"  # "cut" | "blend"
    duration_sim_s: float = 0.8
    easing: str = "smoothstep"
    path: str = "linear"  # "linear" | "arc"
    arc_direction: str = "auto"  # "auto" | "ccw" | "cw"
    arc_center: tuple[float, float, float] | None = None
    arc_lift_z: float = 0.0
    arc_radius_boost: float = 0.0

    @classmethod
    def from_any(cls, raw: Any) -> "TransitionSpec":
        if raw is None:
            return cls()
        if isinstance(raw, str):
            k = raw.strip().lower()
            return cls(kind=k, duration_sim_s=0.0 if k == "cut" else 0.8)
        if isinstance(raw, Mapping):
            kind = str(raw.get("type") or raw.get("kind") or "blend").strip().lower()
            dur = float(raw.get("duration_sim_s", 0.0 if kind == "cut" else 0.8))
            easing = str(raw.get("easing") or "smoothstep").strip().lower()
            path = str(raw.get("path") or "linear").strip().lower()
            arc_dir = str(raw.get("arc_direction") or "auto").strip().lower()
            raw_center = raw.get("arc_center")
            arc_center: tuple[float, float, float] | None = None
            if raw_center is not None:
                c = _as_vec3(raw_center)
                arc_center = (float(c[0]), float(c[1]), float(c[2]))
            arc_lift_z = float(raw.get("arc_lift_z", 0.0) or 0.0)
            arc_radius_boost = float(raw.get("arc_radius_boost", 0.0) or 0.0)
            return cls(
                kind=kind,
                duration_sim_s=max(0.0, dur),
                easing=easing,
                path=path,
                arc_direction=arc_dir,
                arc_center=arc_center,
                arc_lift_z=arc_lift_z,
                arc_radius_boost=arc_radius_boost,
            )
        return cls()


@dataclass(frozen=True)
class TriggerSpec:
    block: str = ""
    skill: str = ""
    on: str = "pre"  # "pre" | "post"
    segment: int | None = None
    at_sim_time: float | None = None
    delay_sim_s: float = 0.0

    @classmethod
    def from_any(cls, raw: Any) -> "TriggerSpec":
        if raw is None:
            return cls(at_sim_time=0.0)
        if isinstance(raw, (int, float)):
            return cls(at_sim_time=float(raw))
        if isinstance(raw, str):
            return cls(block=raw.strip())
        if isinstance(raw, Mapping):
            at_t = raw.get("at_sim_time")
            seg = raw.get("segment")
            return cls(
                block=str(raw.get("block") or raw.get("block_id") or "").strip(),
                skill=str(raw.get("skill") or "").strip(),
                on=str(raw.get("on") or raw.get("phase") or "pre").strip().lower(),
                segment=int(seg) if seg is not None else None,
                at_sim_time=float(at_t) if at_t is not None else None,
                delay_sim_s=float(raw.get("delay_sim_s", 0.0) or 0.0),
            )
        return cls(at_sim_time=0.0)


@dataclass(frozen=True)
class ShotSpec:
    name: str
    mode: str = "static"  # static | track | follow | orbit | dolly | camera_prim
    trigger: TriggerSpec = field(default_factory=lambda: TriggerSpec(at_sim_time=0.0))
    transition: TransitionSpec = field(default_factory=TransitionSpec)
    label: str = ""
    focal_length: float = 24.0
    f_stop: float | None = None  # optional per-shot DoF aperture override (real full-frame f-number)
    speed: float = 1.0  # simulation-time speed multiplier for this shot (1.0 = real sim speed)

    # Static / Track / Dolly coordinates
    eye: tuple[float, float, float] | None = None
    look_at: tuple[float, float, float] | None = None
    eye_from: tuple[float, float, float] | None = None
    eye_to: tuple[float, float, float] | None = None
    look_from: tuple[float, float, float] | None = None
    look_to: tuple[float, float, float] | None = None

    # Dynamic target / follow / orbit
    target: str | tuple[float, float, float] | None = None
    offset: tuple[float, float, float] = (0.0, 0.0, 0.0)
    look_offset: tuple[float, float, float] = (0.0, 0.0, 0.0)
    follow_frame: str = "world"  # "world" | "target_yaw" | "target_local"
    smooth_tau_s: float = 0.25

    # Orbit parameters
    radius: float | tuple[float, float] = 2.0
    azim_deg: float | tuple[float, float] = (-30.0, 20.0)
    elev_deg: float | tuple[float, float] = 22.0
    azim_vel_deg_s: float | None = None
    duration_sim_s: float = 6.0
    easing: str = "smoothstep"

    # Existing USD camera prim override
    camera_prim: str = ""

    @classmethod
    def from_dict(cls, d: Mapping[str, Any], index: int = 0) -> "ShotSpec":
        def _opt_vec3(key: str) -> tuple[float, float, float] | None:
            v = d.get(key)
            if v is None:
                return None
            a = _as_vec3(v)
            return (float(a[0]), float(a[1]), float(a[2]))

        def _scalar_or_pair(key: str, default: float | tuple[float, float]) -> float | tuple[float, float]:
            v = d.get(key)
            if v is None:
                return default
            if isinstance(v, (list, tuple)) and len(v) == 2:
                return (float(v[0]), float(v[1]))
            return float(v)

        raw_target = d.get("target")
        target: str | tuple[float, float, float] | None
        if raw_target is None:
            target = None
        elif isinstance(raw_target, (list, tuple)):
            a = _as_vec3(raw_target)
            target = (float(a[0]), float(a[1]), float(a[2]))
        else:
            target = str(raw_target).strip()

        mode = str(d.get("mode") or "static").strip().lower()
        name = str(d.get("name") or f"shot_{index + 1:02d}").strip()
        speed = float(d.get("speed", d.get("time_scale", 1.0)) or 1.0)
        if speed <= 0.0:
            raise ValueError(f"Shot {name!r}: speed must be > 0, got {speed}")

        return cls(
            name=name,
            mode=mode,
            trigger=TriggerSpec.from_any(d.get("trigger")),
            transition=TransitionSpec.from_any(d.get("transition")),
            label=str(d.get("label") or ""),
            focal_length=float(d.get("focal_length", 24.0) or 24.0),
            f_stop=(float(d["f_stop"]) if d.get("f_stop") is not None else None),
            speed=speed,
            eye=_opt_vec3("eye"),
            look_at=_opt_vec3("look_at"),
            eye_from=_opt_vec3("eye_from"),
            eye_to=_opt_vec3("eye_to"),
            look_from=_opt_vec3("look_from"),
            look_to=_opt_vec3("look_to"),
            target=target,
            offset=_opt_vec3("offset") or (0.0, 0.0, 0.0),
            look_offset=_opt_vec3("look_offset") or (0.0, 0.0, 0.0),
            follow_frame=str(d.get("follow_frame") or "world").strip().lower(),
            smooth_tau_s=max(0.0, float(d.get("smooth_tau_s", 0.25) or 0.0)),
            radius=_scalar_or_pair("radius", 2.0),
            azim_deg=_scalar_or_pair("azim_deg", (-30.0, 20.0)),
            elev_deg=_scalar_or_pair("elev_deg", 22.0),
            azim_vel_deg_s=(
                float(d["azim_vel_deg_s"]) if d.get("azim_vel_deg_s") is not None else None
            ),
            duration_sim_s=max(0.05, float(d.get("duration_sim_s", 6.0) or 6.0)),
            easing=str(d.get("easing") or "smoothstep").strip().lower(),
            camera_prim=str(d.get("camera_prim") or "").strip(),
        )


@dataclass(frozen=True)
class PipSpec:
    enabled: bool = False
    camera_prim: str = ""
    corner: str = "top_right"  # top_right | top_left | bottom_right | bottom_left
    scale: float = 0.26
    margin_px: int = 20
    label: str = "Robot View"
    border_px: int = 2

    @classmethod
    def from_any(cls, raw: Any) -> "PipSpec":
        if not raw or not isinstance(raw, Mapping):
            return cls(enabled=False)
        cam = str(raw.get("camera_prim") or raw.get("prim") or "").strip()
        en = bool(raw.get("enabled", bool(cam)))
        return cls(
            enabled=en and bool(cam),
            camera_prim=cam,
            corner=str(raw.get("corner") or "top_right").strip().lower(),
            scale=float(np.clip(float(raw.get("scale", 0.26) or 0.26), 0.1, 0.5)),
            margin_px=max(0, int(raw.get("margin_px", 20))),
            label=str(raw.get("label") or "Robot View"),
            border_px=max(0, int(raw.get("border_px", 2))),
        )


@dataclass(frozen=True)
class SubtitleSpec:
    enabled: bool = True
    show_sim_time: bool = True
    show_speed_badge: bool = True
    position: str = "bottom_left"  # bottom_left | bottom_center | top_left
    font_size: int = 24

    @classmethod
    def from_any(cls, raw: Any) -> "SubtitleSpec":
        if raw is None:
            return cls(enabled=True)
        if isinstance(raw, bool):
            return cls(enabled=raw)
        if isinstance(raw, Mapping):
            return cls(
                enabled=bool(raw.get("enabled", True)),
                show_sim_time=bool(raw.get("show_sim_time", True)),
                show_speed_badge=bool(raw.get("show_speed_badge", True)),
                position=str(raw.get("position") or "bottom_left").strip().lower(),
                font_size=max(12, int(raw.get("font_size", 24))),
            )
        return cls(enabled=True)


@dataclass(frozen=True)
class PostProcessingSpec:
    """Declarative cinematic optical post-processing for Pass 2 offline renders."""

    enabled: bool = False
    tonemap: str = "aces"  # aces | iray | hable | reinhard | linear | clamp
    dof_enabled: bool = True
    f_stop: float = 5.6  # Real full-frame f-number (auto-scaled by stage metersPerUnit)
    focus_offset_m: float = 0.0
    min_focus_m: float = 0.35
    bloom_enabled: bool = True
    bloom_scale: float = 0.003
    bloom_cutoff: float = 12.0
    vignette_enabled: bool = True
    vignette_strength: float = 0.14

    @classmethod
    def from_any(cls, raw: Any) -> "PostProcessingSpec":
        if not raw:
            return cls(enabled=False)
        if isinstance(raw, bool):
            return cls(enabled=raw)
        if not isinstance(raw, Mapping):
            return cls(enabled=False)
        enabled = bool(raw.get("enabled", True))
        tonemap = str(raw.get("tonemap") or "aces").strip().lower()

        dof_raw = raw.get("dof")
        if isinstance(dof_raw, bool):
            dof_enabled = dof_raw
            f_stop, focus_offset_m, min_focus_m = 5.6, 0.0, 0.35
        elif isinstance(dof_raw, Mapping):
            dof_enabled = bool(dof_raw.get("enabled", True))
            f_stop = float(dof_raw.get("f_stop", 5.6) or 5.6)
            focus_offset_m = float(dof_raw.get("focus_offset_m", 0.0) or 0.0)
            min_focus_m = max(0.05, float(dof_raw.get("min_focus_m", 0.35) or 0.35))
        else:
            dof_enabled = bool(raw.get("dof_enabled", True))
            f_stop = float(raw.get("f_stop", 5.6) or 5.6)
            focus_offset_m = float(raw.get("focus_offset_m", 0.0) or 0.0)
            min_focus_m = max(0.05, float(raw.get("min_focus_m", 0.35) or 0.35))

        bloom_raw = raw.get("bloom")
        if isinstance(bloom_raw, bool):
            bloom_enabled, bloom_scale, bloom_cutoff = bloom_raw, 0.003, 12.0
        elif isinstance(bloom_raw, Mapping):
            bloom_enabled = bool(bloom_raw.get("enabled", True))
            bloom_scale = max(0.0, float(bloom_raw.get("scale", 0.003) or 0.0))
            bloom_cutoff = max(0.0, float(bloom_raw.get("cutoff", 12.0) or 0.0))
        else:
            bloom_enabled = bool(raw.get("bloom_enabled", True))
            bloom_scale = max(0.0, float(raw.get("bloom_scale", 0.003) or 0.0))
            bloom_cutoff = max(0.0, float(raw.get("bloom_cutoff", 12.0) or 0.0))

        vig_raw = raw.get("vignette")
        if isinstance(vig_raw, bool):
            vig_enabled, vig_strength = vig_raw, 0.14
        elif isinstance(vig_raw, Mapping):
            vig_enabled = bool(vig_raw.get("enabled", True))
            vig_strength = float(np.clip(float(vig_raw.get("strength", 0.14) or 0.0), 0.0, 0.85))
        else:
            vig_enabled = bool(raw.get("vignette_enabled", True))
            vig_strength = float(np.clip(float(raw.get("vignette_strength", 0.14) or 0.0), 0.0, 0.85))

        return cls(
            enabled=enabled,
            tonemap=tonemap,
            dof_enabled=dof_enabled and f_stop > 0.0,
            f_stop=max(0.0, f_stop),
            focus_offset_m=focus_offset_m,
            min_focus_m=min_focus_m,
            bloom_enabled=bloom_enabled and bloom_scale > 0.0,
            bloom_scale=bloom_scale,
            bloom_cutoff=bloom_cutoff,
            vignette_enabled=vig_enabled and vig_strength > 0.0,
            vignette_strength=vig_strength,
        )


@dataclass(frozen=True)
class CinemaScript:
    fps: int = 30
    sample_fps: int = 30
    resolution: tuple[int, int] = (1280, 720)
    camera_prim: str = "/World/_CinemaCam"
    quality: str = "hd"  # fast | hd | balanced | high | ultra
    rendermode: str | None = None  # optional explicit override: RealTimePathTracing | RaytracedLighting | PathTracing
    subframes: int | None = None
    horizontal_aperture: float = 36.0
    clipping_range: tuple[float, float] = (0.05, 1000.0)
    default_eye: tuple[float, float, float] = (-1.6, -2.6, 2.0)
    default_look_at: tuple[float, float, float] = (0.4, 0.2, 1.05)
    default_focal_length: float = 24.0
    pip: PipSpec = field(default_factory=PipSpec)
    subtitles: SubtitleSpec = field(default_factory=SubtitleSpec)
    post_processing: PostProcessingSpec = field(default_factory=PostProcessingSpec)
    variants: dict[str, dict[str, str]] = field(default_factory=dict)
    aliases: dict[str, str] = field(default_factory=dict)
    shots: tuple[ShotSpec, ...] = ()
    extra_prims: tuple[str, ...] = ()

    @classmethod
    def from_dict(cls, raw: Mapping[str, Any] | None) -> "CinemaScript":
        if not raw:
            return cls()
        d = raw.get("cinematography") if isinstance(raw.get("cinematography"), Mapping) else raw
        res_raw = d.get("resolution") or (1280, 720)
        res = (int(res_raw[0]), int(res_raw[1]))
        clip_raw = d.get("clipping_range") or (0.05, 1000.0)
        clip = (float(clip_raw[0]), float(clip_raw[1]))
        fps = max(1, int(d.get("fps", 30) or 30))
        sample_fps = max(1, int(d.get("sample_fps", fps) or fps))

        def_eye = _as_vec3(d.get("default_eye"), (-1.6, -2.6, 2.0))
        def_look = _as_vec3(d.get("default_look_at"), (0.4, 0.2, 1.05))
        aliases_raw = d.get("aliases") or {}
        aliases = {str(k): str(v) for k, v in aliases_raw.items()} if isinstance(aliases_raw, Mapping) else {}
        variants_raw = d.get("variants") or {}
        variants: dict[str, dict[str, str]] = {}
        if isinstance(variants_raw, Mapping):
            for ppath, vmap in variants_raw.items():
                if isinstance(vmap, Mapping):
                    variants[str(ppath).strip()] = {str(vk).strip(): str(vv).strip() for vk, vv in vmap.items()}
        shots_raw = d.get("shots") or []
        shots = tuple(ShotSpec.from_dict(s, i) for i, s in enumerate(shots_raw) if isinstance(s, Mapping))
        extra_prims = tuple(str(p).strip() for p in (d.get("extra_prims") or ()) if str(p).strip())
        rendermode = str(d["rendermode"]).strip() if d.get("rendermode") else None
        subframes = int(d["subframes"]) if d.get("subframes") is not None else None
        return cls(
            fps=fps,
            sample_fps=sample_fps,
            resolution=res,
            camera_prim=str(d.get("camera_prim") or "/World/_CinemaCam").strip(),
            quality=str(d.get("quality") or "hd").strip().lower(),
            rendermode=rendermode,
            subframes=subframes,
            horizontal_aperture=float(d.get("horizontal_aperture", 36.0) or 36.0),
            clipping_range=clip,
            default_eye=(float(def_eye[0]), float(def_eye[1]), float(def_eye[2])),
            default_look_at=(float(def_look[0]), float(def_look[1]), float(def_look[2])),
            default_focal_length=float(d.get("default_focal_length", 24.0) or 24.0),
            pip=PipSpec.from_any(d.get("pip")),
            subtitles=SubtitleSpec.from_any(d.get("subtitles")),
            post_processing=PostProcessingSpec.from_any(d.get("post_processing")),
            variants=variants,
            aliases=aliases,
            shots=shots,
            extra_prims=extra_prims,
        )


def load_cinema_script(source: str | Path | Mapping[str, Any] | CinemaScript | None) -> CinemaScript:
    if source is None:
        return CinemaScript()
    if isinstance(source, CinemaScript):
        return source
    if isinstance(source, Mapping):
        return CinemaScript.from_dict(source)
    path = Path(source).expanduser().resolve()
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(data, Mapping):
        raise ValueError(f"Camera script YAML must be a mapping: {path}")
    return CinemaScript.from_dict(data)


# ---------------------------------------------------------------------------
# StageTrack (recorded Pass 1 trajectories)
# ---------------------------------------------------------------------------


class StageTrack:
    """Recorded constant-sim-time world transforms for all scene rigid bodies."""

    def __init__(
        self,
        paths: Sequence[str],
        sim_times: np.ndarray,
        transforms: np.ndarray,
    ) -> None:
        self.paths: tuple[str, ...] = tuple(str(p) for p in paths)
        self.sim_times: np.ndarray = np.asarray(sim_times, dtype=np.float64).reshape(-1)
        self.transforms: np.ndarray = np.asarray(transforms, dtype=np.float32)
        if self.transforms.ndim != 3 or self.transforms.shape[2] != 7:
            raise ValueError(f"Expected transforms shape (T, M, 7), got {self.transforms.shape}")
        if self.sim_times.shape[0] != self.transforms.shape[0]:
            raise ValueError(
                f"sim_times len ({self.sim_times.shape[0]}) != transforms T ({self.transforms.shape[0]})"
            )
        if len(self.paths) != self.transforms.shape[1]:
            raise ValueError(
                f"paths len ({len(self.paths)}) != transforms M ({self.transforms.shape[1]})"
            )
        self._path_to_idx: dict[str, int] = {p: i for i, p in enumerate(self.paths)}

    @classmethod
    def load(cls, npz_path: str | Path) -> "StageTrack":
        with np.load(Path(npz_path), allow_pickle=True) as z:
            paths = [str(p) for p in z["paths"]]
            sim_times = np.asarray(z["sim_times"], dtype=np.float64)
            transforms = np.asarray(z["transforms"], dtype=np.float32)
        return cls(paths=paths, sim_times=sim_times, transforms=transforms)

    def __len__(self) -> int:
        return int(self.sim_times.shape[0])

    @property
    def duration_sim_s(self) -> float:
        if len(self) < 2:
            return 0.0
        return float(self.sim_times[-1] - self.sim_times[0])

    @property
    def start_sim_t(self) -> float:
        return float(self.sim_times[0]) if len(self) else 0.0

    @property
    def end_sim_t(self) -> float:
        return float(self.sim_times[-1]) if len(self) else 0.0

    def resolve_index(self, prim_path: str) -> int | None:
        idx = self._path_to_idx.get(prim_path)
        if idx is not None:
            return idx
        # Fallback: match longest recorded ancestor or descendant when target is a visual child
        best_idx = None
        best_len = -1
        for p, i in self._path_to_idx.items():
            if prim_path.startswith(p + "/") and len(p) > best_len:
                best_idx = i
                best_len = len(p)
        if best_idx is not None:
            return best_idx
        for p, i in self._path_to_idx.items():
            if p.startswith(prim_path + "/"):
                return i
        return None

    def _bracket(self, sim_t: float) -> tuple[int, int, float]:
        n = len(self)
        if n == 0:
            raise ValueError("Empty StageTrack")
        if n == 1 or sim_t <= self.sim_times[0]:
            return 0, 0, 0.0
        if sim_t >= self.sim_times[-1]:
            return n - 1, n - 1, 0.0
        hi = int(np.searchsorted(self.sim_times, sim_t, side="right"))
        lo = max(0, hi - 1)
        hi = min(n - 1, hi)
        dt = float(self.sim_times[hi] - self.sim_times[lo])
        alpha = (sim_t - float(self.sim_times[lo])) / dt if dt > 1e-12 else 0.0
        return lo, hi, float(np.clip(alpha, 0.0, 1.0))

    def sample_all(self, sim_t: float) -> np.ndarray:
        """Interpolate all ``(M, 7)`` transforms ``[x, y, z, qx, qy, qz, qw]`` at ``sim_t``."""
        lo, hi, alpha = self._bracket(sim_t)
        if lo == hi or alpha <= 1e-6:
            return self.transforms[lo].astype(np.float64, copy=True)
        if alpha >= 1.0 - 1e-6:
            return self.transforms[hi].astype(np.float64, copy=True)
        tf0 = self.transforms[lo].astype(np.float64)
        tf1 = self.transforms[hi].astype(np.float64)
        out = np.empty_like(tf0)
        out[:, :3] = (1.0 - alpha) * tf0[:, :3] + alpha * tf1[:, :3]
        # Vectorized hemisphere-aligned nlerp/slerp for quaternions
        q0 = tf0[:, 3:7]
        q1 = tf1[:, 3:7]
        dots = np.sum(q0 * q1, axis=1)
        neg = dots < 0.0
        q1_aligned = np.where(neg[:, None], -q1, q1)
        dots = np.abs(dots)
        for i in range(out.shape[0]):
            if dots[i] > 0.9995:
                q = (1.0 - alpha) * q0[i] + alpha * q1_aligned[i]
                n = float(np.linalg.norm(q))
                out[i, 3:7] = q / n if n > 1e-12 else np.array([0.0, 0.0, 0.0, 1.0])
            else:
                out[i, 3:7] = quat_slerp_xyzw(q0[i], q1_aligned[i], alpha)
        return out

    def sample_prim_pose(self, prim_path: str, sim_t: float) -> tuple[np.ndarray, np.ndarray] | None:
        idx = self.resolve_index(prim_path)
        if idx is None:
            return None
        lo, hi, alpha = self._bracket(sim_t)
        if lo == hi or alpha <= 1e-6:
            row = self.transforms[lo, idx].astype(np.float64)
            return row[:3].copy(), _quat_normalize_xyzw(row[3:7])
        if alpha >= 1.0 - 1e-6:
            row = self.transforms[hi, idx].astype(np.float64)
            return row[:3].copy(), _quat_normalize_xyzw(row[3:7])
        r0 = self.transforms[lo, idx].astype(np.float64)
        r1 = self.transforms[hi, idx].astype(np.float64)
        pos = (1.0 - alpha) * r0[:3] + alpha * r1[:3]
        quat = quat_slerp_xyzw(r0[3:7], r1[3:7], alpha)
        return pos, quat


# ---------------------------------------------------------------------------
# Shot timeline scheduling
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ScheduledShot:
    shot: ShotSpec
    start_sim_t: float
    end_sim_t: float
    matched_cue: CueEvent | None = None


@dataclass(frozen=True)
class RenderFramePlan:
    frame_idx: int
    video_t: float
    sim_t: float
    active: ScheduledShot
    prev: ScheduledShot | None
    blend_alpha: float  # 1.0 = fully on active; < 1.0 = blending from prev -> active
    current_block_id: str
    speed: float


def _match_trigger(trigger: TriggerSpec, cues: Sequence[CueEvent], start_sim_t: float) -> tuple[float, CueEvent | None] | None:
    if trigger.at_sim_time is not None and not trigger.block and not trigger.skill:
        return (start_sim_t + trigger.at_sim_time + trigger.delay_sim_s, None)
    for cue in cues:
        if trigger.block and cue.block_id != trigger.block:
            continue
        if trigger.skill and cue.skill != trigger.skill:
            continue
        if trigger.on and cue.phase != trigger.on:
            continue
        if trigger.segment is not None and cue.segment != trigger.segment:
            continue
        return (cue.sim_time + trigger.delay_sim_s, cue)
    return None


def schedule_shots(
    script: CinemaScript,
    cues: Sequence[CueEvent],
    *,
    start_sim_t: float,
    end_sim_t: float,
) -> list[ScheduledShot]:
    """Resolve declarative shot triggers against recorded cues into ordered sim-time intervals."""
    default_shot = ShotSpec(
        name="default_overview",
        mode="static",
        eye=script.default_eye,
        look_at=script.default_look_at,
        focal_length=script.default_focal_length,
        transition=TransitionSpec(kind="cut", duration_sim_s=0.0),
    )

    events: list[tuple[float, int, ShotSpec, CueEvent | None]] = []
    for idx, shot in enumerate(script.shots):
        matched = _match_trigger(shot.trigger, cues, start_sim_t)
        if matched is None:
            continue
        t_fire, cue = matched
        if t_fire > end_sim_t + 1e-6:
            # Shot triggers strictly after the requested render window; ignore it.
            continue
        events.append((t_fire, idx, shot, cue))

    events.sort(key=lambda item: (item[0], item[1]))

    # Keep at most one shot that started at/before start_sim_t (the most recent one active at start_sim_t)
    pre_start = [e for e in events if e[0] <= start_sim_t + 1e-6]
    in_window = [e for e in events if e[0] > start_sim_t + 1e-6]
    filtered = ([pre_start[-1]] if pre_start else []) + in_window

    # Deduplicate identical start times (later shot in YAML wins at exact same trigger time)
    dedup: list[tuple[float, ShotSpec, CueEvent | None]] = []
    for t_fire, _idx, shot, cue in filtered:
        t_clamped = max(start_sim_t, t_fire)
        if dedup and abs(t_clamped - dedup[-1][0]) < 1e-6:
            dedup[-1] = (t_clamped, shot, cue)
        else:
            dedup.append((t_clamped, shot, cue))

    if not dedup:
        dedup.insert(0, (start_sim_t, default_shot, None))
    elif dedup[0][0] <= start_sim_t + 0.25:
        # First block cue typically arrives 1-2 physics ticks after recording starts;
        # snap it cleanly to start_sim_t to avoid a 1-frame flash of default_overview.
        dedup[0] = (start_sim_t, dedup[0][1], dedup[0][2])
    else:
        dedup.insert(0, (start_sim_t, default_shot, None))

    scheduled: list[ScheduledShot] = []
    for i, (t0, shot, cue) in enumerate(dedup):
        t1 = dedup[i + 1][0] if i + 1 < len(dedup) else end_sim_t
        if t1 < t0:
            t1 = t0
        scheduled.append(ScheduledShot(shot=shot, start_sim_t=t0, end_sim_t=t1, matched_cue=cue))
    return scheduled


def build_render_timeline(
    script: CinemaScript,
    cues: Sequence[CueEvent],
    *,
    start_sim_t: float,
    end_sim_t: float,
    fps: int | None = None,
) -> tuple[list[ScheduledShot], list[RenderFramePlan]]:
    """Map constant output-video timestamps ``k / fps`` onto exact simulation times.

    When all shots use ``speed: 1.0``, ``sim_t`` advances strictly linearly at
    ``1.0 / fps`` seconds per frame — guaranteeing 100% simulation-time-accurate
    motion regardless of how fast or slow Isaac Sim ran during Pass 1.
    """
    eff_fps = max(1, int(fps or script.fps or 30))
    dt_video = 1.0 / float(eff_fps)
    scheduled = schedule_shots(script, cues, start_sim_t=start_sim_t, end_sim_t=end_sim_t)

    # Pre-sort block pre-cues for subtitle/OSD block tracking
    block_cues = [c for c in sorted(cues, key=lambda x: x.sim_time) if c.phase == "pre" and c.block_id]

    def _current_block(sim_t: float) -> str:
        cur = ""
        for c in block_cues:
            if c.sim_time <= sim_t + 1e-6:
                cur = c.block_id
            else:
                break
        return cur

    # Piecewise-linear mapping video_t -> sim_t across shots (each shot may have speed != 1.0)
    frames: list[RenderFramePlan] = []
    sim_t = float(start_sim_t)
    video_t = 0.0
    frame_idx = 0
    shot_idx = 0

    while sim_t <= end_sim_t + 1e-9:
        while shot_idx + 1 < len(scheduled) and sim_t >= scheduled[shot_idx + 1].start_sim_t - 1e-9:
            shot_idx += 1
        cur = scheduled[shot_idx]
        prev = scheduled[shot_idx - 1] if shot_idx > 0 else None

        blend_alpha = 1.0
        if (
            prev is not None
            and cur.shot.transition.kind == "blend"
            and cur.shot.transition.duration_sim_s > 1e-6
        ):
            u = (sim_t - cur.start_sim_t) / cur.shot.transition.duration_sim_s
            if u < 1.0:
                blend_alpha = apply_easing(u, cur.shot.transition.easing)

        frames.append(
            RenderFramePlan(
                frame_idx=frame_idx,
                video_t=video_t,
                sim_t=min(sim_t, end_sim_t),
                active=cur,
                prev=prev if blend_alpha < 1.0 else None,
                blend_alpha=blend_alpha,
                current_block_id=_current_block(sim_t),
                speed=cur.shot.speed,
            )
        )

        # Advance sim_t by dt_video * shot.speed (splitting across shot boundary if speed changes)
        remaining_video = dt_video
        while remaining_video > 1e-12 and sim_t < end_sim_t:
            while shot_idx + 1 < len(scheduled) and sim_t >= scheduled[shot_idx + 1].start_sim_t - 1e-9:
                shot_idx += 1
            seg = scheduled[shot_idx]
            step_sim = remaining_video * seg.shot.speed
            if shot_idx + 1 < len(scheduled):
                dist_to_next = scheduled[shot_idx + 1].start_sim_t - sim_t
                if step_sim > dist_to_next + 1e-12:
                    sim_t = scheduled[shot_idx + 1].start_sim_t
                    remaining_video -= dist_to_next / seg.shot.speed
                    shot_idx += 1
                    continue
            sim_t += step_sim
            remaining_video = 0.0
        else:
            if sim_t >= end_sim_t - 1e-9 and len(frames) > 0:
                if abs(frames[-1].sim_t - end_sim_t) < 1e-6:
                    break
                sim_t = end_sim_t + 1.0  # exit after final frame

        frame_idx += 1
        video_t = frame_idx * dt_video
        if frame_idx > 200_000:
            break

    return scheduled, frames


# ---------------------------------------------------------------------------
# CameraDirector (evaluates shot poses in sim time)
# ---------------------------------------------------------------------------


PoseLookupFn = Callable[[str, float], tuple[np.ndarray, np.ndarray] | None]


@dataclass(frozen=True)
class CameraEvalResult:
    eye: np.ndarray
    look_at: np.ndarray
    focal_length: float
    world_matrix: np.ndarray
    camera_prim_override: str = ""
    focus_distance: float = 2.0
    f_stop: float | None = None


class CameraDirector:
    """Evaluates ``CinemaScript`` shots cleanly in simulation time."""

    def __init__(
        self,
        script: CinemaScript,
        *,
        objects_map: Mapping[str, str] | None = None,
        active_object_prim: str = "",
        base_link_prim: str = "",
    ) -> None:
        self.script = script
        self.objects_map: dict[str, str] = {str(k): str(v) for k, v in (objects_map or {}).items()}
        self.active_object_prim = str(active_object_prim or "")
        self.base_link_prim = str(base_link_prim or "")
        # Per-shot exponential low-pass filter state keyed by shot name
        self._smooth_state: dict[str, tuple[float, np.ndarray, np.ndarray]] = {}

    def reset_filters(self) -> None:
        self._smooth_state.clear()

    def resolve_target_ref(self, ref: str, cue: CueEvent | None = None) -> str:
        s = str(ref or "").strip()
        if not s:
            return ""
        if s == "{active_object}":
            if cue and cue.active_object_prim:
                return cue.active_object_prim
            return self.active_object_prim
        if s == "{base_link}":
            return self.base_link_prim
        if s in self.script.aliases:
            return self.script.aliases[s]
        if s.startswith("obj:"):
            key = s[4:].strip()
            if cue and key in cue.objects:
                return cue.objects[key]
            if key in self.objects_map:
                return self.objects_map[key]
        if s in self.objects_map:
            return self.objects_map[s]
        return s

    def _resolve_target_pose(
        self,
        target: str | tuple[float, float, float] | None,
        sim_t: float,
        pose_lookup: PoseLookupFn,
        cue: CueEvent | None,
    ) -> tuple[np.ndarray, np.ndarray]:
        ident_q = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
        if target is None:
            return _as_vec3(self.script.default_look_at), ident_q
        if isinstance(target, tuple):
            return np.asarray(target, dtype=np.float64), ident_q
        prim_path = self.resolve_target_ref(target, cue)
        if prim_path:
            got = pose_lookup(prim_path, sim_t)
            if got is not None:
                return np.asarray(got[0], dtype=np.float64), _quat_normalize_xyzw(got[1])
        return _as_vec3(self.script.default_look_at), ident_q

    def _interp_range(self, val: float | tuple[float, float], u: float) -> float:
        if isinstance(val, tuple):
            return float(val[0]) + u * (float(val[1]) - float(val[0]))
        return float(val)

    def _eval_shot_raw(
        self,
        sched: ScheduledShot,
        sim_t: float,
        pose_lookup: PoseLookupFn,
    ) -> tuple[np.ndarray, np.ndarray, float, str]:
        shot = sched.shot
        elapsed = max(0.0, sim_t - sched.start_sim_t)
        dur = max(shot.duration_sim_s, 1e-6)
        u_raw = min(1.0, elapsed / dur)
        u = apply_easing(u_raw, shot.easing)

        if shot.mode == "camera_prim":
            cam_path = self.resolve_target_ref(shot.camera_prim, sched.matched_cue)
            eye = _as_vec3(shot.eye, self.script.default_eye)
            look = _as_vec3(shot.look_at, self.script.default_look_at)
            return eye, look, shot.focal_length, cam_path

        if shot.mode == "static":
            eye = _as_vec3(shot.eye, self.script.default_eye)
            if shot.look_at is not None:
                look = _as_vec3(shot.look_at)
            elif shot.target is not None:
                tpos, _ = self._resolve_target_pose(shot.target, sim_t, pose_lookup, sched.matched_cue)
                look = tpos + _as_vec3(shot.look_offset)
            else:
                look = _as_vec3(self.script.default_look_at)
            return eye, look, shot.focal_length, ""

        if shot.mode == "track":
            tpos, tquat = self._resolve_target_pose(shot.target, sim_t, pose_lookup, sched.matched_cue)
            look = tpos + _as_vec3(shot.look_offset)
            if shot.eye is not None:
                eye = _as_vec3(shot.eye)
            else:
                eye = tpos + _as_vec3(shot.offset)
            return eye, look, shot.focal_length, ""

        if shot.mode == "follow":
            tpos, tquat = self._resolve_target_pose(shot.target, sim_t, pose_lookup, sched.matched_cue)
            off = _as_vec3(shot.offset)
            loff = _as_vec3(shot.look_offset)
            if shot.follow_frame == "target_local":
                eye = tpos + quat_rotate_xyzw(tquat, off)
                look = tpos + quat_rotate_xyzw(tquat, loff)
            elif shot.follow_frame == "target_yaw":
                yaw = quat_yaw_xyzw(tquat)
                eye = tpos + rotate_z(off, yaw)
                look = tpos + rotate_z(loff, yaw)
            else:
                eye = tpos + off
                look = tpos + loff
            return eye, look, shot.focal_length, ""

        if shot.mode == "orbit":
            tpos, _ = self._resolve_target_pose(shot.target, sim_t, pose_lookup, sched.matched_cue)
            center = tpos + _as_vec3(shot.look_offset)
            radius = self._interp_range(shot.radius, u)
            elev = math.radians(self._interp_range(shot.elev_deg, u))
            if shot.azim_vel_deg_s is not None:
                a0 = float(shot.azim_deg[0]) if isinstance(shot.azim_deg, tuple) else float(shot.azim_deg)
                azim = math.radians(a0 + shot.azim_vel_deg_s * elapsed)
            else:
                azim = math.radians(self._interp_range(shot.azim_deg, u))
            horiz = radius * math.cos(elev)
            eye = center + np.array(
                [horiz * math.cos(azim), horiz * math.sin(azim), radius * math.sin(elev)],
                dtype=np.float64,
            )
            return eye, center, shot.focal_length, ""

        if shot.mode == "dolly":
            e0 = _as_vec3(shot.eye_from or shot.eye, self.script.default_eye)
            e1 = _as_vec3(shot.eye_to or shot.eye, e0)
            eye = e0 + u * (e1 - e0)
            if shot.target is not None:
                tpos, _ = self._resolve_target_pose(shot.target, sim_t, pose_lookup, sched.matched_cue)
                look = tpos + _as_vec3(shot.look_offset)
            else:
                l0 = _as_vec3(shot.look_from or shot.look_at, self.script.default_look_at)
                l1 = _as_vec3(shot.look_to or shot.look_at, l0)
                look = l0 + u * (l1 - l0)
            return eye, look, shot.focal_length, ""

        raise ValueError(f"Unsupported shot mode {shot.mode!r} in shot {shot.name!r}")

    def _eval_shot_smoothed(
        self,
        sched: ScheduledShot,
        sim_t: float,
        pose_lookup: PoseLookupFn,
        *,
        use_filter: bool = True,
    ) -> tuple[np.ndarray, np.ndarray, float, str]:
        eye, look, focal, cam_override = self._eval_shot_raw(sched, sim_t, pose_lookup)
        tau = sched.shot.smooth_tau_s
        if not use_filter or tau <= 1e-6 or sched.shot.mode in ("static", "dolly", "camera_prim"):
            return eye, look, focal, cam_override
        key = f"{sched.shot.name}@{sched.start_sim_t:.4f}"
        prev = self._smooth_state.get(key)
        if prev is None or sim_t <= prev[0]:
            self._smooth_state[key] = (sim_t, eye.copy(), look.copy())
            return eye, look, focal, cam_override
        dt = sim_t - prev[0]
        alpha = 1.0 - math.exp(-dt / tau)
        eye_f = prev[1] + alpha * (eye - prev[1])
        look_f = prev[2] + alpha * (look - prev[2])
        self._smooth_state[key] = (sim_t, eye_f, look_f)
        return eye_f, look_f, focal, cam_override

    def evaluate_frame(
        self,
        plan: RenderFramePlan,
        pose_lookup: PoseLookupFn,
        *,
        use_filter: bool = True,
    ) -> CameraEvalResult:
        eye_a, look_a, focal_a, cam_a = self._eval_shot_smoothed(
            plan.active, plan.sim_t, pose_lookup, use_filter=use_filter
        )
        default_fstop = (
            self.script.post_processing.f_stop
            if (self.script.post_processing.enabled and self.script.post_processing.dof_enabled)
            else None
        )
        fstop_a = plan.active.shot.f_stop if plan.active.shot.f_stop is not None else default_fstop

        if plan.prev is not None and plan.blend_alpha < 1.0 - 1e-6 and not cam_a:
            eye_p, look_p, focal_p, cam_p = self._eval_shot_smoothed(
                plan.prev, plan.sim_t, pose_lookup, use_filter=use_filter
            )
            if not cam_p:
                w = plan.blend_alpha
                trans = plan.active.shot.transition
                look = (1.0 - w) * look_p + w * look_a
                focal = (1.0 - w) * focal_p + w * focal_a
                fstop_p = plan.prev.shot.f_stop if plan.prev.shot.f_stop is not None else default_fstop
                if fstop_p is not None and fstop_a is not None:
                    fstop = (1.0 - w) * fstop_p + w * fstop_a
                else:
                    fstop = fstop_a if fstop_a is not None else fstop_p
                bump = math.sin(math.pi * w) ** 2
                if trans.path == "arc":
                    if trans.arc_center is not None:
                        piv_p = _as_vec3(trans.arc_center)
                        piv_a = piv_p
                        piv = piv_p
                    else:
                        piv_p = look_p
                        piv_a = look_a
                        piv = look
                    vp = eye_p - piv_p
                    va = eye_a - piv_a
                    rp = math.hypot(float(vp[0]), float(vp[1]))
                    ra = math.hypot(float(va[0]), float(va[1]))
                    if rp > 1e-4 and ra > 1e-4:
                        az_p = math.atan2(float(vp[1]), float(vp[0]))
                        az_a = math.atan2(float(va[1]), float(va[0]))
                        d_az = (az_a - az_p + math.pi) % (2.0 * math.pi) - math.pi
                        if trans.arc_direction == "ccw" and d_az < 0.0:
                            d_az += 2.0 * math.pi
                        elif trans.arc_direction == "cw" and d_az > 0.0:
                            d_az -= 2.0 * math.pi
                        r = (1.0 - w) * rp + w * ra + trans.arc_radius_boost * bump
                        az = az_p + w * d_az
                        dz = (1.0 - w) * float(vp[2]) + w * float(va[2]) + trans.arc_lift_z * bump
                        eye = piv + np.array([r * math.cos(az), r * math.sin(az), dz], dtype=np.float64)
                    else:
                        eye = (1.0 - w) * eye_p + w * eye_a
                        eye[2] += trans.arc_lift_z * bump
                else:
                    eye = (1.0 - w) * eye_p + w * eye_a
                    if abs(trans.arc_lift_z) > 1e-9:
                        eye[2] += trans.arc_lift_z * bump
                focus_dist = max(
                    self.script.post_processing.min_focus_m,
                    float(np.linalg.norm(look - eye)) + self.script.post_processing.focus_offset_m,
                )
                return CameraEvalResult(
                    eye=eye,
                    look_at=look,
                    focal_length=focal,
                    world_matrix=look_at_to_usd_matrix(eye, look),
                    camera_prim_override="",
                    focus_distance=focus_dist,
                    f_stop=fstop,
                )
        focus_dist_a = max(
            self.script.post_processing.min_focus_m,
            float(np.linalg.norm(look_a - eye_a)) + self.script.post_processing.focus_offset_m,
        )
        return CameraEvalResult(
            eye=eye_a,
            look_at=look_a,
            focal_length=focal_a,
            world_matrix=look_at_to_usd_matrix(eye_a, look_a),
            camera_prim_override=cam_a,
            focus_distance=focus_dist_a,
            f_stop=fstop_a,
        )


def usd_camera_lens_scale(meters_per_unit: float) -> float:
    """Convert script lens dimensions in millimeters to USD ``Camera`` units.

    Per the ``UsdGeomCamera`` spec, ``focalLength`` and ``horizontalAperture``
    are authored in *tenths of a scene unit* (i.e. ``0.1 * metersPerUnit`` m),
    so on a standard ``cm`` stage (``metersPerUnit = 0.01``) the unit is 1 mm
    (scale = ``1.0``), while on a meter stage (``metersPerUnit = 1.0``) the unit
    is 100 mm (scale = ``0.01``).

    Scaling both ``focalLength`` and ``horizontalAperture`` by ``0.01 / mpu``
    keeps FOV identical and preserves true physical thin-lens optics (so
    ``fStop`` stays at its real physical value and ``focusDistance`` never hits
    an artificial ``s_o == 2.4 m`` thin-lens singularity).
    """
    mpu = float(meters_per_unit) if meters_per_unit and meters_per_unit > 0.0 else 1.0
    return 0.01 / mpu


def load_cues_json(path: str | Path) -> tuple[dict[str, Any], list[CueEvent]]:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    meta = dict(data.get("meta") or {})
    cues = [CueEvent.from_dict(c) for c in (data.get("cues") or []) if isinstance(c, Mapping)]
    cues.sort(key=lambda c: c.sim_time)
    return meta, cues
