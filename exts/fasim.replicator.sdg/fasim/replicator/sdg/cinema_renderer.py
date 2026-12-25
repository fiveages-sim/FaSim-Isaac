"""Pass 2 offline pure-visual cinematography renderer (constant sim-time MP4).

Runs under Isaac Sim's Python (``${ISAACSIM_DIR}/python.sh``) via
``scripts/cinema_render.sh`` or ``sdg.sh cinema-render``.

Why this produces 100% physically faithful, studio-quality demo videos:
  1. Loads the exact USD scene recorded in Pass 1 with physics NEVER playing
     (no PhysX, no ROS 2, no Nav2, no contact/grasp drift).
  2. Uses ``--/app/useFabricSceneDelegate=false`` so per-frame USD
     ``xformOp:transform`` updates propagate instantaneously to Hydra/RTX across
     all articulated robot links, doors, drawers, and workpieces.
  3. Evaluates ``CameraDirector`` deterministically on the exact simulation-time
     grid (``k / fps``), guaranteeing constant-speed, stutter-free motion even
     when Pass 1 ran at variable RTF.
  4. Supports ``RaytracedLighting`` (fast preview) and ``PathTracing``
     (photorealistic frosted glass, reflections, studio lighting), optional
     first-person PiP overlay, optional CJK stage + sim-time HUD, and
     ``--preview-keyframes`` for 10-second shot-framing checks before full render.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from typing import Any

import numpy as np

from .cinema_director import (
    CameraDirector,
    CinemaScript,
    RenderFramePlan,
    ScheduledShot,
    StageTrack,
    build_render_timeline,
    load_cinema_script,
    load_cues_json,
    usd_camera_lens_scale,
)

TONEMAP_OPS: dict[str, int] = {
    "clamp": 0,
    "linear": 1,
    "reinhard": 2,
    "modified_reinhard": 3,
    "hejl": 4,
    "hable": 5,
    "aces": 6,
    "iray": 7,
}

QUALITY_PRESETS: dict[str, dict[str, Any]] = {
    "fast": {
        "rendermode": "RealTimePathTracing",
        "subframes": 2,
        "cut_subframes": 4,
        "aa_op": 3,       # DLSS Quality
        "dlss_mode": 2,
        "pt_spp": 1,
        "max_bounces": 4,
        "indirect_diffuse": True,
    },
    "hd": {
        "rendermode": "RealTimePathTracing",
        "subframes": 6,   # 6 converged subframes eliminate temporal denoiser / DLAA jitter on moving objects
        "cut_subframes": 8,
        "aa_op": 4,       # Native DLAA (full resolution, sharp edges & fine textures)
        "dlss_mode": 3,
        "pt_spp": 1,
        "max_bounces": 6,
        "indirect_diffuse": True,
    },
    "balanced": {
        "rendermode": "PathTracing",
        "subframes": 2,
        "cut_subframes": 2,
        "aa_op": 4,
        "dlss_mode": 3,
        "pt_spp": 4,      # 8 spp total
        "max_bounces": 6,
        "denoiser_blend": 0.0,
    },
    "high": {
        "rendermode": "PathTracing",
        "subframes": 4,
        "cut_subframes": 4,
        "aa_op": 4,
        "dlss_mode": 3,
        "pt_spp": 8,      # 32 spp total
        "max_bounces": 8,
        "denoiser_blend": 0.0,
    },
    "ultra": {
        "rendermode": "PathTracing",
        "subframes": 8,
        "cut_subframes": 8,
        "aa_op": 4,
        "dlss_mode": 3,
        "pt_spp": 8,      # 64 spp total
        "max_bounces": 8,
        "denoiser_blend": 0.0,
    },
}

_CJK_FONT_CANDIDATES = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
)


def _log(msg: str) -> None:
    print(f"[cinema:render] {msg}", flush=True)


def _find_font(size: int) -> Any:
    try:
        from PIL import ImageFont
    except ImportError:
        return None
    for cand in _CJK_FONT_CANDIDATES:
        if Path(cand).is_file():
            try:
                return ImageFont.truetype(cand, size=size)
            except Exception:  # noqa: BLE001
                continue
    try:
        return ImageFont.load_default()
    except Exception:  # noqa: BLE001
        return None


def _composite_pip(
    main_rgb: np.ndarray,
    pip_rgb: np.ndarray,
    *,
    corner: str = "top_right",
    margin_px: int = 20,
    border_px: int = 2,
    label: str = "",
) -> np.ndarray:
    """Alpha-blend a framed PiP camera view into a corner of ``main_rgb``."""
    out = main_rgb.copy()
    mh, mw = out.shape[:2]
    ph, pw = pip_rgb.shape[:2]
    if ph + 2 * margin_px >= mh or pw + 2 * margin_px >= mw:
        return out

    if corner == "top_left":
        x0, y0 = margin_px, margin_px
    elif corner == "bottom_left":
        x0, y0 = margin_px, mh - margin_px - ph
    elif corner == "bottom_right":
        x0, y0 = mw - margin_px - pw, mh - margin_px - ph
    else:  # top_right
        x0, y0 = mw - margin_px - pw, margin_px

    b = max(0, int(border_px))
    bx0, by0 = max(0, x0 - b), max(0, y0 - b)
    bx1, by1 = min(mw, x0 + pw + b), min(mh, y0 + ph + b)
    if b > 0:
        out[by0:by1, bx0:bx1] = np.array([235, 240, 248], dtype=np.uint8)
    out[y0 : y0 + ph, x0 : x0 + pw] = pip_rgb[..., :3]

    if label:
        try:
            from PIL import Image, ImageDraw

            img = Image.fromarray(out)
            draw = ImageDraw.Draw(img, "RGBA")
            font = _find_font(max(13, int(ph * 0.08)))
            bbox = draw.textbbox((0, 0), label, font=font) if font else (0, 0, len(label) * 8, 14)
            tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
            pad_x, pad_y = 8, 4
            lx0, ly0 = x0 + 6, y0 + 6
            draw.rounded_rectangle(
                [lx0, ly0, lx0 + tw + 2 * pad_x, ly0 + th + 2 * pad_y],
                radius=5,
                fill=(15, 18, 26, 175),
            )
            draw.text((lx0 + pad_x, ly0 + pad_y - bbox[1]), label, fill=(245, 248, 255, 255), font=font)
            out = np.asarray(img)
        except Exception:  # noqa: BLE001
            pass
    return out


def _draw_subtitle_hud(
    rgb: np.ndarray,
    *,
    label: str,
    sim_t: float,
    speed: float = 1.0,
    show_sim_time: bool = True,
    show_speed_badge: bool = True,
    position: str = "bottom_left",
    font_size: int = 24,
) -> np.ndarray:
    """Draw a clean semi-transparent stage title + sim-time HUD bar."""
    parts: list[str] = []
    if label:
        parts.append(label)
    if show_sim_time:
        parts.append(f"Sim {sim_t:05.1f}s")
    if show_speed_badge and abs(speed - 1.0) > 0.05:
        parts.append(f"{speed:g}x")
    if not parts:
        return rgb

    text = "  |  ".join(parts)
    try:
        from PIL import Image, ImageDraw

        img = Image.fromarray(rgb)
        draw = ImageDraw.Draw(img, "RGBA")
        font = _find_font(font_size)
        bbox = draw.textbbox((0, 0), text, font=font) if font else (0, 0, len(text) * 12, font_size)
        tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
        h, w = rgb.shape[:2]
        ui_scale = max(0.75, h / 720.0)
        pad_x, pad_y = int(round(16 * ui_scale)), int(round(10 * ui_scale))
        bw, bh = tw + 2 * pad_x, th + 2 * pad_y
        margin = int(round(24 * ui_scale))
        radius = int(round(10 * ui_scale))

        if position == "bottom_center":
            x0, y0 = (w - bw) // 2, h - margin - bh
        elif position == "top_left":
            x0, y0 = margin, margin
        else:  # bottom_left
            x0, y0 = margin, h - margin - bh

        draw.rounded_rectangle(
            [x0, y0, x0 + bw, y0 + bh],
            radius=radius,
            fill=(14, 18, 26, 185),
            outline=(255, 255, 255, 55),
            width=max(1, int(round(ui_scale))),
        )
        draw.text((x0 + pad_x - bbox[0], y0 + pad_y - bbox[1]), text, fill=(246, 249, 255, 255), font=font)
        return np.asarray(img)
    except Exception:  # noqa: BLE001
        return rgb


class _StagePoseApplier:
    """Topological O(N) pure-USD rigid-body pose applier (zero physics, exact nesting)."""

    def __init__(self, stage: Any, paths: tuple[str, ...]) -> None:
        from pxr import Gf, Usd, UsdGeom

        self.stage = stage
        self.paths = paths
        self.order = sorted(range(len(paths)), key=lambda i: (paths[i].count("/"), paths[i]))
        recorded_set = set(paths)

        cache0 = UsdGeom.XformCache(Usd.TimeCode.Default())
        self._scale_shear: dict[str, Any] = {}
        self._ancestor: dict[str, str | None] = {}
        self._rel_from_ancestor: dict[str, Any] = {}
        self._static_parent_world: dict[str, Any] = {}

        # Snapshot initial world transforms for all valid recorded prims & ancestors
        world0: dict[str, Any] = {}
        for idx in self.order:
            p = paths[idx]
            prim = stage.GetPrimAtPath(p)
            if not prim or not prim.IsValid():
                continue
            m0 = cache0.GetLocalToWorldTransform(prim)
            world0[p] = m0
            m0_rt = m0.RemoveScaleShear()
            self._scale_shear[p] = m0 * m0_rt.GetInverse()

            parent = prim.GetParent()
            if not parent or not parent.IsValid() or str(parent.GetPath()) == "/":
                self._ancestor[p] = None
                self._static_parent_world[p] = Gf.Matrix4d(1.0)
                continue

            m_parent0 = cache0.GetLocalToWorldTransform(parent)
            # Walk up parent chain to find nearest recorded ancestor (if any)
            anc = parent
            anc_path: str | None = None
            while anc and anc.IsValid():
                ap = str(anc.GetPath())
                if ap == "/":
                    break
                if ap in recorded_set and ap in world0:
                    anc_path = ap
                    break
                anc = anc.GetParent()

            if anc_path is not None:
                self._ancestor[p] = anc_path
                # Row-vector USD convention: M_parent0 = M_rel * M_anc0
                self._rel_from_ancestor[p] = m_parent0 * world0[anc_path].GetInverse()
            else:
                self._ancestor[p] = None
                self._static_parent_world[p] = m_parent0

        self.valid_count = len(self._scale_shear)
        self._ops_prepared = False

    def prepare_ops(self) -> None:
        """Ensure every managed prim has a single double-precision ``xformOp:transform``
        (must run outside ``Sdf.ChangeBlock`` before batched per-frame updates)."""
        from pxr import Gf, UsdGeom

        for idx in self.order:
            p = self.paths[idx]
            if p not in self._scale_shear:
                continue
            prim = self.stage.GetPrimAtPath(p)
            if not prim or not prim.IsValid():
                continue
            xf = UsdGeom.Xformable(prim)
            ops = xf.GetOrderedXformOps()
            if not (len(ops) == 1 and ops[0].GetOpName() == "xformOp:transform"):
                xf.ClearXformOpOrder()
                xf.AddTransformOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Matrix4d(1.0))
        self._ops_prepared = True

    def apply(self, tfs_arr: np.ndarray) -> None:
        from pxr import Gf, UsdGeom

        world_written: dict[str, Any] = {}
        for idx in self.order:
            p = self.paths[idx]
            ss = self._scale_shear.get(p)
            if ss is None:
                continue
            prim = self.stage.GetPrimAtPath(p)
            if not prim or not prim.IsValid():
                continue

            row = tfs_arr[idx]
            px, py, pz = float(row[0]), float(row[1]), float(row[2])
            qx, qy, qz, qw = float(row[3]), float(row[4]), float(row[5]), float(row[6])
            if not (np.isfinite(px) and np.isfinite(py) and np.isfinite(pz) and np.isfinite(qw)):
                continue

            rot = Gf.Rotation(Gf.Quatd(qw, Gf.Vec3d(qx, qy, qz)))
            m_rt = Gf.Matrix4d(rot, Gf.Vec3d(px, py, pz))
            m_world = ss * m_rt

            anc_path = self._ancestor[p]
            if anc_path is not None and anc_path in world_written:
                m_parent = self._rel_from_ancestor[p] * world_written[anc_path]
            else:
                m_parent = self._static_parent_world.get(p, Gf.Matrix4d(1.0))

            m_local = m_world * m_parent.GetInverse()
            xf = UsdGeom.Xformable(prim)
            ops = xf.GetOrderedXformOps()
            if len(ops) == 1 and ops[0].GetOpName() == "xformOp:transform":
                ops[0].Set(m_local)
            else:
                xf.ClearXformOpOrder()
                xf.AddTransformOp(UsdGeom.XformOp.PrecisionDouble).Set(m_local)
            world_written[p] = m_world


def _annot_to_rgb(data: Any) -> np.ndarray:
    arr = data.numpy() if hasattr(data, "numpy") else np.asarray(data)
    return np.ascontiguousarray(arr[..., :3], dtype=np.uint8)


def _build_vignette_mask(height: int, width: int, strength: float) -> np.ndarray | None:
    """Precompute a smooth radial cosine-like optical vignette gain mask in ``[1-strength, 1]``."""
    s = float(np.clip(strength, 0.0, 0.85))
    if s <= 1e-6 or height <= 0 or width <= 0:
        return None
    yy, xx = np.ogrid[:height, :width]
    nx = (xx - 0.5 * (width - 1)) / max(0.5 * width, 1.0)
    ny = (yy - 0.5 * (height - 1)) / max(0.5 * height, 1.0)
    r2 = np.clip(0.5 * (nx * nx + ny * ny), 0.0, 1.0)
    # Smooth quartic falloff: flat in center, gentle optical roll-off at frame corners
    gain = 1.0 - s * (r2 * r2)
    return gain.astype(np.float32)[..., None]


def _set_usd_camera(
    stage: Any,
    cam_path: str,
    mat_np: np.ndarray,
    focal_length: float,
    *,
    focus_distance: float | None = None,
    f_stop_usd: float | None = None,
) -> None:
    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(cam_path)
    if not prim or not prim.IsValid():
        return
    cam = UsdGeom.Camera(prim)
    cam.GetFocalLengthAttr().Set(float(focal_length))
    if focus_distance is not None:
        cam.GetFocusDistanceAttr().Set(float(focus_distance))
    if f_stop_usd is not None:
        cam.GetFStopAttr().Set(float(f_stop_usd))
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


def _save_contact_sheet(images: list[tuple[str, Path]], out_path: Path) -> None:
    if not images:
        return
    from PIL import Image, ImageDraw

    cols = min(3, len(images))
    rows = (len(images) + cols - 1) // cols
    tw, th = 640, 360
    sheet = Image.new("RGB", (cols * tw, rows * th), (18, 22, 30))
    draw = ImageDraw.Draw(sheet)
    font = _find_font(18)
    for i, (caption, img_path) in enumerate(images):
        r, c = divmod(i, cols)
        im = Image.open(img_path).convert("RGB").resize((tw, th), Image.Resampling.LANCZOS)
        sheet.paste(im, (c * tw, r * th))
        draw.rectangle([c * tw, r * th, c * tw + tw, r * th + 30], fill=(12, 15, 22))
        draw.text((c * tw + 10, r * th + 5), caption, fill=(240, 246, 255), font=font)
    sheet.save(out_path)


def _parse_variant_specs(specs: list[str] | None) -> dict[str, dict[str, str]]:
    """Parse repeatable CLI ``/Prim/Path:VariantSet=Selection`` arguments."""
    out: dict[str, dict[str, str]] = {}
    for raw in specs or ():
        s = str(raw).strip()
        if not s:
            continue
        if ":" not in s or "=" not in s:
            raise ValueError(
                f"Invalid --variant {raw!r}; expected /Prim/Path:VariantSet=Selection "
                "(e.g. /World/scene:background=warehouse)"
            )
        prim_path, rhs = s.split(":", 1)
        vset, vsel = rhs.split("=", 1)
        prim_path, vset, vsel = prim_path.strip(), vset.strip(), vsel.strip()
        if not (prim_path and vset and vsel):
            raise ValueError(f"Invalid --variant {raw!r}: empty component")
        out.setdefault(prim_path, {})[vset] = vsel
    return out


def _mount_fasim_asset_root_payloads(stage: Any, app: Any, usd_ctx: Any) -> int:
    """Resolve ``customData['fasim_asset_root_rel_path']`` payloads (e.g. warehouse background)
    in headless Pass 2 where BehaviorScript extensions may not auto-fire on variant switches."""
    from pxr import Sdf, Usd

    to_mount: list[tuple[Any, str]] = []
    for prim in stage.Traverse():
        rel = prim.GetCustomDataByKey("fasim_asset_root_rel_path")
        if isinstance(rel, str) and rel.strip():
            to_mount.append((prim, rel.strip()))
    if not to_mount:
        return 0

    try:
        from isaacsim.storage.native import get_assets_root_path

        root = str(get_assets_root_path() or "").strip()
    except Exception as exc:  # noqa: BLE001
        _log(f"WARN get_assets_root_path() failed: {exc}")
        return 0
    if not root:
        _log("WARN get_assets_root_path() returned empty; cannot mount asset-root payloads")
        return 0

    mounted = 0
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for prim, rel in to_mount:
            full = f"{root.rstrip('/')}/{rel.lstrip('/')}"
            payloads = prim.GetPayloads()
            payloads.ClearPayloads()
            payloads.AddPayload(Sdf.Payload(full))
            _log(f"Mounted asset-root payload: {prim.GetPath()} -> {full}")
            mounted += 1

    # Wait for newly mounted remote/local USD payloads & textures to finish loading
    for _ in range(240):
        app.update()
        _, _, loading = usd_ctx.get_stage_loading_status()
        if loading == 0:
            break
    for _ in range(12):
        app.update()
    return mounted


def render_take(
    take_dir: str | Path,
    *,
    camera_script: str | Path | dict[str, Any] | None = None,
    output_mp4: str | Path | None = None,
    scene_usd_override: str | Path | None = None,
    quality: str | None = None,
    rendermode: str | None = None,
    subframes: int | None = None,
    fps: int | None = None,
    width: int | None = None,
    height: int | None = None,
    start_sim_t: float | None = None,
    end_sim_t: float | None = None,
    only_shot: str | None = None,
    no_pip: bool = False,
    no_subtitles: bool = False,
    no_post: bool = False,
    variant_overrides: dict[str, dict[str, str]] | None = None,
    preview_keyframes: str | Path | None = None,
    crf: int = 16,
    backend: str = "isaac",
    gpu: str | None = None,
    cache_root: str | Path | None = None,
    start_frame: int = 0,
) -> dict[str, Any]:
    """Offline Pass 2 renderer: ``take_dir`` -> constant-sim-time MP4 or keyframe previews."""
    eff_backend = str(backend or "isaac").strip().lower()
    if eff_backend == "ovrtx":
        from .cinema_ovrtx_backend import render_take_ovrtx

        return render_take_ovrtx(
            take_dir,
            camera_script=camera_script,
            output_mp4=output_mp4,
            scene_usd_override=scene_usd_override,
            quality=quality,
            rendermode=rendermode,
            subframes=subframes,
            fps=fps,
            width=width,
            height=height,
            start_sim_t=start_sim_t,
            end_sim_t=end_sim_t,
            only_shot=only_shot,
            no_pip=no_pip,
            no_subtitles=no_subtitles,
            no_post=no_post,
            variant_overrides=variant_overrides,
            preview_keyframes=preview_keyframes,
            crf=crf,
            gpu=gpu,
            cache_root=cache_root,
            start_frame=start_frame,
        )
    if eff_backend != "isaac":
        raise ValueError(f"Unsupported cinema render backend: {backend!r} (expected 'isaac' or 'ovrtx')")
    take = Path(take_dir).expanduser().resolve()
    track_path = take / "stage_track.npz"
    cues_path = take / "cues.json"
    if not track_path.is_file():
        raise FileNotFoundError(f"Missing stage_track.npz in take dir: {take}")
    if not cues_path.is_file():
        raise FileNotFoundError(f"Missing cues.json in take dir: {take}")

    meta, cues = load_cues_json(cues_path)
    track = StageTrack.load(track_path)

    # Resolve camera script: explicit arg > take/camera_script.yaml > default overview
    if camera_script is not None:
        script = load_cinema_script(camera_script)
    elif (take / "camera_script.yaml").is_file():
        script = load_cinema_script(take / "camera_script.yaml")
    else:
        script = CinemaScript()

    eff_quality = str(quality or script.quality or "hd").strip().lower()
    preset = QUALITY_PRESETS.get(eff_quality, QUALITY_PRESETS["hd"])
    eff_rendermode = str(rendermode or script.rendermode or preset["rendermode"])
    eff_subframes = int(subframes if subframes is not None else (script.subframes if script.subframes is not None else preset["subframes"]))
    eff_cut_subframes = max(eff_subframes, int(preset.get("cut_subframes", max(eff_subframes, 3))))
    eff_aa_op = int(preset.get("aa_op", 4))
    eff_dlss = int(preset.get("dlss_mode", 3))
    eff_pt_spp = int(preset.get("pt_spp", 1))
    eff_max_bounces = int(preset.get("max_bounces", 6))
    eff_indirect_diffuse = bool(preset.get("indirect_diffuse", True))
    eff_denoiser_blend = float(preset.get("denoiser_blend", 0.0))
    post_cfg = script.post_processing
    post_active = bool(post_cfg.enabled and not no_post)

    eff_fps = max(1, int(fps or script.fps or 30))
    eff_w = int(width or script.resolution[0])
    eff_h = int(height or script.resolution[1])

    scene_usd = Path(scene_usd_override or meta.get("scene_usd") or "").expanduser().resolve()
    if not scene_usd.is_file():
        raise FileNotFoundError(f"Scene USD not found: {scene_usd} (pass --usd to override)")

    t0_sim = track.start_sim_t if start_sim_t is None else max(track.start_sim_t, float(start_sim_t))
    t1_sim = track.end_sim_t if end_sim_t is None else min(track.end_sim_t, float(end_sim_t))
    if t1_sim < t0_sim:
        raise ValueError(f"Invalid sim time range: [{t0_sim}, {t1_sim}]")

    scheduled, plans = build_render_timeline(
        script,
        cues,
        start_sim_t=t0_sim,
        end_sim_t=t1_sim,
        fps=eff_fps,
    )
    if only_shot:
        plans = [p for p in plans if p.active.shot.name == only_shot]
        if not plans:
            avail = [s.shot.name for s in scheduled]
            raise ValueError(f"Shot {only_shot!r} not in scheduled timeline (available: {avail})")

    _log("=" * 68)
    _log(f"Take      : {take} ({len(track)} samples, {len(track.paths)} rigid bodies, sim={track.duration_sim_s:.2f}s)")
    _log(f"Scene USD : {scene_usd}")
    _log(f"Render    : {eff_w}x{eff_h} @ {eff_fps}fps | {eff_rendermode} ({eff_subframes} subframes, quality={eff_quality})")
    _log(f"Shots ({len(scheduled)}):")
    for s in scheduled:
        _log(
            f"  [{s.start_sim_t:6.2f}s -> {s.end_sim_t:6.2f}s] {s.shot.name:24s} "
            f"mode={s.shot.mode:8s} speed={s.shot.speed:g}x  label={s.shot.label!r}"
        )
    _log("=" * 68)

    # Launch headless SimulationApp (with FabricSceneDelegate disabled for instant USD xform updates)
    ext_args = [
        "--/app/scripting/ignoreWarningDialog=true",
        "--/app/useFabricSceneDelegate=false",
    ]
    repo_exts = Path(__file__).resolve().parents[4]
    if repo_exts.is_dir():
        ext_args.extend(["--ext-folder", str(repo_exts)])
    isaac_path = os.environ.get("ISAAC_PATH", "").strip()
    if isaac_path:
        for sub in ("extscache", "extsUser", "extsDeprecated"):
            cand = Path(isaac_path) / sub
            if cand.is_dir():
                ext_args.extend(["--ext-folder", str(cand)])

    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": True,
            "width": eff_w,
            "height": eff_h,
            "sync_loads": True,
            "fast_shutdown": True,
            "extra_args": ext_args,
        }
    )

    wall_t0 = time.monotonic()
    ffmpeg_proc: subprocess.Popen | None = None
    try:
        import carb
        import omni.kit.app
        import omni.replicator.core as rep
        import omni.usd
        from pxr import Gf, Sdf, UsdGeom

        # Match Pass 1 Physics variants (so identical robot prims exist) without ever playing physics
        ext_mgr = omni.kit.app.get_app().get_extension_manager()
        try:
            ext_mgr.set_extension_enabled_immediate("omni.physics.isaacsimready", True)
            from omni.physics.isaacsimready import get_variant_switcher

            sw = get_variant_switcher()
            if sw is not None:
                sw.register_simulator_variant("PhysX", "physx")
                sw.register_simulator_variant("Newton", "mujoco")
        except Exception as exc:  # noqa: BLE001
            _log(f"WARN VariantSwitcher setup skipped: {exc}")

        for _ in range(4):
            app.update()

        usd_ctx = omni.usd.get_context()
        if not usd_ctx.open_stage(str(scene_usd)):
            raise RuntimeError(f"Failed to open USD stage: {scene_usd}")
        for _ in range(120):
            app.update()
            st = usd_ctx.get_stage_state()
            _, _, loading = usd_ctx.get_stage_loading_status()
            if st == omni.usd.StageState.OPENED and loading == 0:
                break
        for _ in range(10):
            app.update()

        stage = usd_ctx.get_stage()
        if stage is None:
            raise RuntimeError("Stage is None after open_stage")

        # Merge variant selections: Pass 1 recorded < camera script YAML < CLI --variant overrides
        merged_variants: dict[str, dict[str, str]] = {}
        for src in (meta.get("variants") or {}, script.variants or {}, variant_overrides or {}):
            if not isinstance(src, dict):
                continue
            for prim_path, vdict in src.items():
                if isinstance(vdict, dict):
                    merged_variants.setdefault(str(prim_path), {}).update(
                        {str(k): str(v) for k, v in vdict.items()}
                    )
        for prim_path, vdict in merged_variants.items():
            prim = stage.GetPrimAtPath(prim_path)
            if not prim or not prim.IsValid():
                _log(f"WARN Variant target prim not found: {prim_path}")
                continue
            vsets = prim.GetVariantSets()
            for vname, vval in vdict.items():
                if vsets.HasVariantSet(vname):
                    vsets.GetVariantSet(vname).SetVariantSelection(str(vval))
                    _log(f"Variant applied: {prim_path}:{vname} = {vval}")
                else:
                    _log(f"WARN VariantSet {vname!r} not found on {prim_path}")
        for _ in range(10):
            app.update()
        for _ in range(120):
            app.update()
            _, _, loading = usd_ctx.get_stage_loading_status()
            if loading == 0:
                break
        _mount_fasim_asset_root_payloads(stage, app, usd_ctx)

        # Disable unused default Kit viewport so GPU only renders our cinema + PiP products
        try:
            from omni.kit.viewport.utility import get_active_viewport

            vp = get_active_viewport()
            if vp is not None:
                vp.updates_enabled = False
                _log(f"Disabled unused default viewport ({vp.id})")
        except Exception:  # noqa: BLE001
            pass

        # Configure RTX render settings BEFORE first render step (avoids mid-run shader recompile!)
        # Explicitly override AA/DLSS so USD-baked "performance" DLSS never downscales HD output.
        settings = carb.settings.get_settings()
        settings.set("/rtx/rendermode", eff_rendermode)
        settings.set("/rtx/post/aa/op", eff_aa_op)
        settings.set("/rtx/post/dlss/execMode", eff_dlss)
        if eff_rendermode == "PathTracing":
            settings.set("/rtx/pathtracing/spp", max(eff_pt_spp, 1))
            settings.set("/rtx/pathtracing/totalSpp", max(eff_pt_spp * eff_subframes, 1))
            settings.set("/rtx/pathtracing/maxBounces", eff_max_bounces)
            settings.set("/rtx/pathtracing/maxSpecularAndTransmissionBounces", eff_max_bounces)
            settings.set("/rtx/pathtracing/fireflyFilter/enabled", True)
            settings.set("/rtx/pathtracing/optixDenoiser/enabled", True)
            settings.set("/rtx/pathtracing/optixDenoiser/blendFactor", eff_denoiser_blend)
        elif eff_rendermode == "RealTimePathTracing":
            settings.set("/rtx/indirectDiffuse/enabled", eff_indirect_diffuse)
            settings.set("/rtx/rtpt/maxBounces", eff_max_bounces)
            settings.set("/rtx/rtpt/maxSpecularAndTransmissionBounces", eff_max_bounces)

        # Configure optional cinematic optical post-processing (Tonemap, USD-Camera Auto-Focus DoF, FFT Bloom)
        stage_mpu = float(UsdGeom.GetStageMetersPerUnit(stage) or 1.0)
        # Convert script mm focalLength/horizontalAperture to USD tenths-of-scene-unit (keeps physical fStop & avoids s_o == f pole)
        lens_scale = usd_camera_lens_scale(stage_mpu)
        dof_active = bool(post_active and post_cfg.dof_enabled)
        vignette_mask = (
            _build_vignette_mask(eff_h, eff_w, post_cfg.vignette_strength)
            if (post_active and post_cfg.vignette_enabled)
            else None
        )
        if post_active:
            tm_op = TONEMAP_OPS.get(post_cfg.tonemap, 6)
            settings.set("/rtx/post/tonemap/op", tm_op)
            # PathTracing traces native physical thin-lens DoF directly from UsdGeom.Camera (zero Z-buffer halos);
            # screen-space /rtx/post/dof/enabled is only needed for RealTimePathTracing / RaytracedLighting.
            is_pt = eff_rendermode == "PathTracing"
            settings.set("/rtx/post/dof/overrideEnabled", False)
            settings.set("/rtx/post/dof/enabled", bool(dof_active and not is_pt))
            # Kit 6.2 physical FFT lensFlares corrupts PathTracing HDR buffers into full-frame blur on high-nit scenes.
            bloom_active = bool(post_cfg.bloom_enabled and not is_pt)
            if bloom_active:
                settings.set("/rtx/post/lensFlares/enabled", True)
                settings.set("/rtx/post/lensFlares/physicalSettings", True)
                settings.set("/rtx/post/lensFlares/energyConstrainingBlend", True)
                settings.set("/rtx/post/lensFlares/flareScale", float(post_cfg.bloom_scale))
                c_pt = float(post_cfg.bloom_cutoff)
                settings.set("/rtx/post/lensFlares/cutoffPoint", (c_pt, c_pt, c_pt))
            else:
                settings.set("/rtx/post/lensFlares/enabled", False)
            dof_mode = "raytraced" if is_pt else "post"
            bloom_desc = (
                f"{post_cfg.bloom_scale}"
                if bloom_active
                else ("off(pt-guard)" if post_cfg.bloom_enabled and is_pt else "off")
            )
            _log(
                f"Post-FX enabled: tonemap={post_cfg.tonemap} "
                f"dof={'f/' + f'{post_cfg.f_stop:g}({dof_mode})' if dof_active else 'off'} (mpu={stage_mpu:g}) "
                f"bloom={bloom_desc} "
                f"vignette={post_cfg.vignette_strength if vignette_mask is not None else 'off'}"
            )
        else:
            settings.set("/rtx/post/dof/overrideEnabled", False)
            settings.set("/rtx/post/dof/enabled", False)
            settings.set("/rtx/post/lensFlares/enabled", False)

        # Build pose applier BEFORE touching any xforms
        applier = _StagePoseApplier(stage, track.paths)
        applier.prepare_ops()
        _log(f"Pose applier initialized: {applier.valid_count}/{len(track.paths)} prims bound")

        # Define cinematic camera prim (ensure transform & DoF attrs exist outside ChangeBlock)
        cam_path = script.camera_prim
        cam_prim = UsdGeom.Camera.Define(stage, cam_path)
        cam_prim.GetHorizontalApertureAttr().Set(float(script.horizontal_aperture * lens_scale))
        cam_prim.GetFocalLengthAttr().Set(float(script.default_focal_length * lens_scale))
        cam_prim.GetClippingRangeAttr().Set(Gf.Vec2f(*script.clipping_range))
        cam_prim.GetFocusDistanceAttr().Set(2.0)
        cam_prim.GetFStopAttr().Set(float(post_cfg.f_stop) if dof_active else 0.0)
        cam_xf = UsdGeom.Xformable(cam_prim)
        cam_xf.ClearXformOpOrder()
        cam_xf.AddTransformOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Matrix4d(1.0))

        # Main render product + CUDA-backed RGB annotator (avoids slow direct texture->host sync)
        rep.orchestrator.set_capture_on_play(False)
        main_rp = rep.create.render_product(cam_path, (eff_w, eff_h))
        main_rgb = rep.annotators.get("rgb", device="cuda")
        main_rgb.attach(main_rp)

        # Optional secondary camera render products (for mode=camera_prim shots)
        override_cams: dict[str, tuple[Any, Any]] = {}

        def _get_override_cam(override_path: str) -> tuple[Any | None, bool]:
            if not override_path:
                return None, False
            if override_path not in override_cams:
                p = stage.GetPrimAtPath(override_path)
                if not p or not p.IsValid():
                    return None, False
                orp = rep.create.render_product(override_path, (eff_w, eff_h))
                orgb = rep.annotators.get("rgb", device="cuda")
                orgb.attach(orp)
                override_cams[override_path] = (orp, orgb)
                return orgb, True
            return override_cams[override_path][1], False

        # Optional PiP camera render product
        pip_rgb = None
        pip_size = (0, 0)
        if script.pip.enabled and not no_pip:
            p = stage.GetPrimAtPath(script.pip.camera_prim)
            if p and p.IsValid():
                pw = max(64, int(round(eff_w * script.pip.scale / 2.0)) * 2)
                ph = max(64, int(round(eff_h * script.pip.scale / 2.0)) * 2)
                pip_size = (pw, ph)
                pip_rp = rep.create.render_product(script.pip.camera_prim, pip_size)
                pip_rgb = rep.annotators.get("rgb", device="cuda")
                pip_rgb.attach(pip_rp)
                _log(f"PiP enabled: {script.pip.camera_prim} ({pw}x{ph}, corner={script.pip.corner})")
            else:
                _log(f"WARN PiP camera prim not found: {script.pip.camera_prim}")

        director = CameraDirector(
            script,
            objects_map=meta.get("objects") or {},
            active_object_prim=str(meta.get("active_object_prim") or ""),
            base_link_prim=str(meta.get("base_link_prim") or ""),
        )

        # Warmup RTX shaders & MDL materials (prevents dark/noisy first frame)
        with Sdf.ChangeBlock():
            applier.apply(track.sample_all(t0_sim))
            if plans:
                ev0 = director.evaluate_frame(plans[0], track.sample_prim_pose, use_filter=False)
                fstop0 = float(ev0.f_stop) if (dof_active and ev0.f_stop is not None) else 0.0
                _set_usd_camera(
                    stage,
                    cam_path,
                    ev0.world_matrix,
                    ev0.focal_length * lens_scale,
                    focus_distance=ev0.focus_distance if dof_active else None,
                    f_stop_usd=fstop0 if dof_active else None,
                )
        for _ in range(4):
            rep.orchestrator.step(rt_subframes=max(2, min(eff_cut_subframes, 4)), pause_timeline=True)
        director.reset_filters()

        res_scale = float(eff_h) / float(max(1, script.resolution[1]))
        eff_pip_margin = max(0, int(round(script.pip.margin_px * res_scale)))
        eff_pip_border = max(0, int(round(script.pip.border_px * res_scale)))
        eff_sub_font = max(12, int(round(script.subtitles.font_size * res_scale)))

        use_fast_app_update = eff_rendermode != "PathTracing" and preview_keyframes is None

        def _render_one(
            plan: RenderFramePlan,
            *,
            use_filter: bool = True,
            is_cut: bool = False,
        ) -> np.ndarray:
            tfs = track.sample_all(plan.sim_t)
            ev = director.evaluate_frame(plan, track.sample_prim_pose, use_filter=use_filter)
            fstop_usd = (
                float(ev.f_stop)
                if (dof_active and ev.f_stop is not None and ev.f_stop > 0.0)
                else (0.0 if dof_active else None)
            )
            with Sdf.ChangeBlock():
                applier.apply(tfs)
                _set_usd_camera(
                    stage,
                    cam_path,
                    ev.world_matrix,
                    ev.focal_length * lens_scale,
                    focus_distance=ev.focus_distance if dof_active else None,
                    f_stop_usd=fstop_usd,
                )

            active_annot = main_rgb
            created_override = False
            if ev.camera_prim_override:
                cand, created_override = _get_override_cam(ev.camera_prim_override)
                if cand is not None:
                    active_annot = cand

            step_sf = eff_cut_subframes if (is_cut or created_override) else eff_subframes
            if use_fast_app_update and not created_override:
                for _ in range(max(1, step_sf)):
                    app.update()
            else:
                rep.orchestrator.step(rt_subframes=max(1, step_sf), pause_timeline=True)

            frame = _annot_to_rgb(active_annot.get_data())

            if vignette_mask is not None and not ev.camera_prim_override:
                frame = np.clip(frame.astype(np.float32) * vignette_mask, 0.0, 255.0).astype(np.uint8)

            if pip_rgb is not None and not ev.camera_prim_override:
                p_rgb = _annot_to_rgb(pip_rgb.get_data())
                if p_rgb.ndim == 3 and p_rgb.shape[:2] == (pip_size[1], pip_size[0]):
                    frame = _composite_pip(
                        frame,
                        p_rgb,
                        corner=script.pip.corner,
                        margin_px=eff_pip_margin,
                        border_px=eff_pip_border,
                        label=script.pip.label,
                    )

            if script.subtitles.enabled and not no_subtitles:
                lbl = plan.active.shot.label or plan.current_block_id or plan.active.shot.name
                frame = _draw_subtitle_hud(
                    frame,
                    label=lbl,
                    sim_t=plan.sim_t - t0_sim,
                    speed=plan.speed,
                    show_sim_time=script.subtitles.show_sim_time,
                    show_speed_badge=script.subtitles.show_speed_badge,
                    position=script.subtitles.position,
                    font_size=eff_sub_font,
                )
            return frame

        # ---- Mode 1: Fast keyframe preview (1 PNG per scheduled shot + contact sheet) ----
        if preview_keyframes is not None:
            from PIL import Image

            kf_dir = Path(preview_keyframes).expanduser().resolve()
            kf_dir.mkdir(parents=True, exist_ok=True)
            saved_kfs: list[tuple[str, Path]] = []
            for idx_s, sched in enumerate(scheduled):
                if only_shot and sched.shot.name != only_shot:
                    continue
                t_mid = 0.5 * (sched.start_sim_t + sched.end_sim_t)
                plan_mid = RenderFramePlan(
                    frame_idx=idx_s,
                    video_t=0.0,
                    sim_t=t_mid,
                    active=sched,
                    prev=None,
                    blend_alpha=1.0,
                    current_block_id=sched.matched_cue.block_id if sched.matched_cue else "",
                    speed=sched.shot.speed,
                )
                frame = _render_one(plan_mid, use_filter=False, is_cut=True)
                out_png = kf_dir / f"{idx_s + 1:02d}_{sched.shot.name}.png"
                Image.fromarray(frame).save(out_png)
                cap = f"{idx_s + 1:02d} {sched.shot.name} ({sched.shot.mode} @ {t_mid:.1f}s)"
                saved_kfs.append((cap, out_png))
                _log(f"  keyframe {idx_s + 1}/{len(scheduled)}: {out_png.name}")

            sheet_path = kf_dir / "contact_sheet.png"
            _save_contact_sheet(saved_kfs, sheet_path)
            wall_s = time.monotonic() - wall_t0
            _log(f"Keyframe preview done ({len(saved_kfs)} shots in {wall_s:.1f}s) -> {sheet_path}")
            return {
                "ok": True,
                "backend": "isaac",
                "mode": "preview_keyframes",
                "keyframes_dir": str(kf_dir),
                "contact_sheet": str(sheet_path),
                "keyframes": [str(p) for _, p in saved_kfs],
                "wall_s": round(wall_s, 2),
            }

        # ---- Mode 2: Full constant-sim-time MP4 render ----
        out_mp4 = (
            Path(output_mp4).expanduser().resolve()
            if output_mp4
            else (take / f"demo_{eff_quality}_{eff_fps}fps.mp4")
        )
        out_mp4.parent.mkdir(parents=True, exist_ok=True)

        ffmpeg_cmd = [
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
            f"{eff_w}x{eff_h}",
            "-r",
            str(eff_fps),
            "-i",
            "-",
            "-an",
            "-vcodec",
            "libx264",
            "-profile:v",
            "high",
            "-preset",
            "medium",
            "-crf",
            str(crf),
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(out_mp4),
        ]
        ffmpeg_proc = subprocess.Popen(ffmpeg_cmd, stdin=subprocess.PIPE)
        assert ffmpeg_proc.stdin is not None

        n_frames = len(plans)
        render_t0 = time.monotonic()
        prev_shot_key: tuple[str, float] | None = None
        for idx, plan in enumerate(plans):
            cur_shot_key = (plan.active.shot.name, plan.active.start_sim_t)
            is_cut = (
                prev_shot_key is None
                or (cur_shot_key != prev_shot_key and plan.prev is None)
            )
            prev_shot_key = cur_shot_key
            frame = _render_one(plan, use_filter=True, is_cut=is_cut)
            ffmpeg_proc.stdin.write(frame.tobytes())

            if (idx + 1) % max(1, eff_fps * 2) == 0 or (idx + 1) == n_frames:
                elapsed = max(1e-6, time.monotonic() - render_t0)
                rfps = (idx + 1) / elapsed
                eta = (n_frames - (idx + 1)) / max(rfps, 1e-6)
                _log(
                    f"  frame {idx + 1:4d}/{n_frames} ({100.0 * (idx + 1) / n_frames:5.1f}%) "
                    f"| sim_t={plan.sim_t:6.2f}s | shot={plan.active.shot.name} "
                    f"| {rfps:.2f} fps | ETA {eta:.0f}s"
                )

        ffmpeg_proc.stdin.close()
        rc = ffmpeg_proc.wait(timeout=60.0)
        ffmpeg_proc = None
        if rc != 0:
            raise RuntimeError(f"ffmpeg exited with code {rc}")

        wall_s = time.monotonic() - wall_t0
        render_s = time.monotonic() - render_t0
        video_dur_s = n_frames / float(eff_fps)
        size_mb = out_mp4.stat().st_size / (1024.0 * 1024.0)

        report = {
            "ok": True,
            "backend": "isaac",
            "output_mp4": str(out_mp4),
            "take_dir": str(take),
            "scene_usd": str(scene_usd),
            "resolution": [eff_w, eff_h],
            "fps": eff_fps,
            "frames": n_frames,
            "video_duration_s": round(video_dur_s, 3),
            "sim_duration_s": round(t1_sim - t0_sim, 3),
            "quality": eff_quality,
            "rendermode": eff_rendermode,
            "subframes": eff_subframes,
            "render_wall_s": round(render_s, 2),
            "total_wall_s": round(wall_s, 2),
            "render_fps": round(n_frames / max(render_s, 1e-6), 2),
            "size_mb": round(size_mb, 2),
            "shots": [
                {
                    "name": s.shot.name,
                    "mode": s.shot.mode,
                    "start_sim_t": round(s.start_sim_t, 3),
                    "end_sim_t": round(s.end_sim_t, 3),
                    "speed": s.shot.speed,
                    "label": s.shot.label,
                }
                for s in scheduled
            ],
        }
        report_path = out_mp4.with_suffix(".render.json")
        report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
        _log(
            f"DONE -> {out_mp4} ({n_frames} frames, {video_dur_s:.2f}s video, "
            f"{size_mb:.2f} MB, rendered in {render_s:.1f}s @ {report['render_fps']:.2f} fps)"
        )
        return report
    finally:
        if ffmpeg_proc is not None:
            try:
                if ffmpeg_proc.stdin:
                    ffmpeg_proc.stdin.close()
                ffmpeg_proc.terminate()
                ffmpeg_proc.wait(timeout=5.0)
            except Exception:  # noqa: BLE001
                pass
        app.close()


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Pass 2 offline cinematography renderer (FaSim-Isaac SDG)"
    )
    p.add_argument("take_dir", help="Path to Pass 1 take directory (containing stage_track.npz & cues.json)")
    p.add_argument("--camera-script", default=None, help="Camera script YAML override (default: take/camera_script.yaml)")
    p.add_argument("-o", "--output", default=None, help="Output MP4 path (default: <take_dir>/demo_<quality>_<fps>fps.mp4)")
    p.add_argument("--usd", default=None, help="Override scene USD path recorded in cues.json")
    p.add_argument(
        "--quality",
        choices=tuple(QUALITY_PRESETS.keys()),
        default=None,
        help="Render preset: fast (RTPT 2sf DLSS), hd (RTPT 6sf native DLAA), balanced (PT 8spp), high (PT 32spp), ultra (PT 64spp)",
    )
    p.add_argument(
        "--rendermode",
        choices=("RealTimePathTracing", "RaytracedLighting", "PathTracing"),
        default=None,
    )
    p.add_argument("--subframes", type=int, default=None, help="Override rt_subframes per frame")
    p.add_argument("--fps", type=int, default=None, help="Output video FPS (default: script fps or 30)")
    p.add_argument("--width", type=int, default=None, help="Output width px")
    p.add_argument("--height", type=int, default=None, help="Output height px")
    p.add_argument("--start-sim-t", type=float, default=None, help="Start sim time (s) to render")
    p.add_argument("--end-sim-t", type=float, default=None, help="End sim time (s) to render")
    p.add_argument("--shot", default=None, help="Render only the named shot")
    p.add_argument("--no-pip", action="store_true", help="Disable Picture-in-Picture overlay")
    p.add_argument("--no-subtitles", action="store_true", help="Disable stage title & sim-time HUD")
    p.add_argument("--no-post", action="store_true", help="Disable cinematic optical post-processing (DoF/Bloom/Vignette)")
    p.add_argument(
        "--variant",
        action="append",
        default=None,
        help="Override USD variant selection in Pass 2: /Prim/Path:VariantSet=Selection (repeatable, e.g. /World/scene:background=warehouse)",
    )
    p.add_argument(
        "--preview-keyframes",
        nargs="?",
        const="__AUTO__",
        default=None,
        help="Render 1 PNG per shot + contact_sheet.png into directory (fast framing check)",
    )
    p.add_argument("--crf", type=int, default=16, help="H.264 CRF quality (lower=better, default 16)")
    p.add_argument(
        "--backend",
        choices=("isaac", "ovrtx"),
        default=os.environ.get("CINEMA_RENDER_BACKEND", "isaac").strip().lower() or "isaac",
        help="Render backend: 'isaac' (headless Isaac Sim) or 'ovrtx' (standalone OVRTX + OVStage)",
    )
    p.add_argument(
        "--gpu",
        default=None,
        help="OVRTX active CUDA GPU index(es), e.g. '0' or '0,1' (ovrtx backend only)",
    )
    p.add_argument(
        "--cache-root",
        default=None,
        help="Persistent OVRTX shader/DDC cache directory (ovrtx backend only)",
    )
    p.add_argument(
        "--start-frame",
        type=int,
        default=0,
        help="Resume rendering from exact 0-based timeline frame index (preserves camera filter & HUD sim-time; ovrtx backend)",
    )
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    kf = args.preview_keyframes
    if kf == "__AUTO__":
        kf = str(Path(args.take_dir).expanduser().resolve() / "keyframes")
    render_take(
        args.take_dir,
        camera_script=args.camera_script,
        output_mp4=args.output,
        scene_usd_override=args.usd,
        quality=args.quality,
        rendermode=args.rendermode,
        subframes=args.subframes,
        fps=args.fps,
        width=args.width,
        height=args.height,
        start_sim_t=args.start_sim_t,
        end_sim_t=args.end_sim_t,
        only_shot=args.shot,
        no_pip=args.no_pip,
        no_subtitles=args.no_subtitles,
        no_post=args.no_post,
        variant_overrides=_parse_variant_specs(args.variant),
        preview_keyframes=kf,
        crf=args.crf,
        backend=args.backend,
        gpu=args.gpu,
        cache_root=args.cache_root,
        start_frame=args.start_frame,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
