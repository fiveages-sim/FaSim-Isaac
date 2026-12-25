"""Standalone OVRTX + OVStage backend for Pass 2 offline cinematography rendering.

Replaces headless Isaac Sim (``SimulationApp`` + ``omni.replicator``) with
NVIDIA's lightweight embedded ``ovrtx`` + ``ovstage`` runtime running in an
isolated Python environment (zero Kit startup, zero ``pxr`` ABI clash,
deterministic per-frame convergence via ``clear_history`` + ``converged``).

All camera-rig math, shot scheduling, PiP/CJK-HUD compositing, and ``ffmpeg``
encoding are shared with :mod:`fasim.replicator.sdg.cinema_renderer`.
"""

from __future__ import annotations

import gc
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile
import time
import tomllib
from typing import Any, Mapping, Sequence
import urllib.error
import urllib.request

import numpy as np

from .cinema_director import (
    CameraDirector,
    CinemaScript,
    RenderFramePlan,
    StageTrack,
    build_render_timeline,
    load_cinema_script,
    load_cues_json,
    usd_camera_lens_scale,
)

# Mapping from cinema_director tonemap names to OmniRtxPostTonemapAPI_1 tokens
OVRTX_TONEMAP_TOKENS: dict[str, str] = {
    "clamp": "raw",
    "linear": "none",
    "reinhard": "reinhard",
    "modified_reinhard": "modifiedReinhard",
    "hejl": "hejiHableAlu",
    "hable": "hableUc2",
    "aces": "acesApproximation",
    "iray": "iray",
}

# Mapping from QUALITY_PRESETS aa_op / dlss_mode ints to OmniRtx USD schema tokens
OVRTX_AA_TOKENS: dict[int, str] = {
    0: "none",
    1: "taa",
    2: "fxaa",
    3: "dlss",
    4: "rtxaa",
}

OVRTX_DLSS_EXEC_TOKENS: dict[int, str] = {
    0: "performance",
    1: "balanced",
    2: "quality",
    3: "rtxaa",
}

_DEFAULT_ASSET_ROOTS: dict[str, str] = {
    "us": "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.2",
    # Alibaba Cloud OSS breaks standard S3 EOF-clamped HTTP Range reads without Kit's S3
    # plugin; the regional CDN endpoint serves standard HTTP Range headers directly.
    "china": "https://assets.simready.cn/Assets/Isaac/6.2",
}

_RENDER_SCOPE = "/_CinemaRender"
_VULKAN_ICD_CANDIDATES = (
    "/etc/vulkan/icd.d/nvidia_icd.json",
    "/usr/share/vulkan/icd.d/nvidia_icd.json",
)


def _log(msg: str) -> None:
    print(f"[cinema:ovrtx] {msg}", flush=True)


def _configure_runtime_env() -> None:
    """Ensure Vulkan NVIDIA ICD and telemetry opt-out are set before loading ovrtx."""
    os.environ.setdefault("NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED", "1")
    if not os.environ.get("VK_ICD_FILENAMES"):
        for cand in _VULKAN_ICD_CANDIDATES:
            if os.path.isfile(cand):
                os.environ["VK_ICD_FILENAMES"] = cand
                break


def _resolve_asset_root(isaac_dir: str | Path | None = None) -> str:
    """Resolve the Isaac Sim asset root URL/path without requiring Kit or ``isaacsim``."""
    for env_key in ("FASIM_OVRTX_ASSET_ROOT", "ISAACSIM_ASSET_ROOT"):
        val = os.environ.get(env_key, "").strip()
        if val:
            return val.rstrip("/")

    profile = (
        os.environ.get("ISAACSIM_ASSET_REGION_PROFILE")
        or os.environ.get("RUN_ASSET_REGION_PROFILE")
        or ""
    ).strip().lower()
    if profile == "none":
        profile = ""

    # Try reading authoritative profile config from local Isaac Sim install if present
    idir_raw = str(isaac_dir or os.environ.get("ISAAC_PATH") or os.environ.get("ISAACSIM_DIR") or "").strip()
    if idir_raw:
        ext_toml = Path(idir_raw).expanduser() / "exts" / "isaacsim.storage.native" / "config" / "extension.toml"
        if ext_toml.is_file():
            try:
                data = tomllib.loads(ext_toml.read_text(encoding="utf-8"))
                settings = data.get("settings") or {}
                if profile:
                    prof_cfg = (
                        settings.get("exts", {})
                        .get("isaacsim.storage.native", {})
                        .get("asset_region_profiles", {})
                        .get(profile, {})
                    )
                    if isinstance(prof_cfg, dict):
                        asset_root = str(prof_cfg.get("asset_root") or "").strip()
                        cdn_url = str(prof_cfg.get("cdn_url") or "").strip()
                        if cdn_url and asset_root and "://" in asset_root:
                            # Extract /Assets/Isaac/<ver> path suffix onto the CDN origin
                            parts = asset_root.split("://", 1)[1]
                            slash = parts.find("/")
                            if slash != -1:
                                return f"{cdn_url.rstrip('/')}{parts[slash:]}".rstrip("/")
                        if asset_root:
                            return asset_root.rstrip("/")
                default_root = (
                    settings.get("persistent", {})
                    .get("isaac", {})
                    .get("asset_root", {})
                    .get("default")
                )
                if isinstance(default_root, str) and default_root.strip():
                    return default_root.strip().rstrip("/")
            except Exception:  # noqa: BLE001
                pass

    if profile in _DEFAULT_ASSET_ROOTS:
        return _DEFAULT_ASSET_ROOTS[profile]
    return _DEFAULT_ASSET_ROOTS["us"]


_ISAAC_VERSION_RE = re.compile(r"(/Assets/Isaac/)(\d+\.\d+)(/|$)")
_ASSET_URL_CACHE: dict[tuple[str, str], str] = {}


def _resolve_asset_url_with_fallbacks(
    asset_root: str,
    rel: str,
    fallbacks: Sequence[str] = ("6.1", "6.0"),
) -> str:
    """Resolve ``asset_root/rel``, falling back across Isaac asset versions on HTTP 404.

    Mirrors ``mount_asset_root.py`` so SimReady assets absent from newer CDN versions
    (e.g. ``Lime_A01`` on China 6.3 -> 6.1) mount identically in Pass 2 OVRTX.
    """
    cache_key = (asset_root, rel)
    if cache_key in _ASSET_URL_CACHE:
        return _ASSET_URL_CACHE[cache_key]

    roots = [asset_root.rstrip("/")]
    for ver in fallbacks:
        m = _ISAAC_VERSION_RE.search(roots[0])
        if m:
            cand = _ISAAC_VERSION_RE.sub(rf"\g<1>{ver}\g<3>", roots[0], count=1)
            if cand not in roots:
                roots.append(cand)

    rel_clean = rel.lstrip("/")
    for r in roots:
        url = f"{r}/{rel_clean}"
        if not url.startswith(("http://", "https://")):
            _ASSET_URL_CACHE[cache_key] = url
            return url
        try:
            req = urllib.request.Request(url, method="HEAD")
            with urllib.request.urlopen(req, timeout=8) as resp:
                if 200 <= int(resp.status) < 400:
                    _ASSET_URL_CACHE[cache_key] = url
                    return url
        except (urllib.error.URLError, urllib.error.HTTPError, TimeoutError, ValueError):
            continue

    fallback_url = f"{roots[0]}/{rel_clean}"
    _ASSET_URL_CACHE[cache_key] = fallback_url
    return fallback_url


def _usda_asset_path(target: str) -> str:
    """Format a filesystem path or URL as a USDA asset path literal."""
    if "@" not in target:
        return f"@{target}@"
    return "@@@" + target.replace("@@@", r"\@@@") + "@@@"


def _usda_quote(text: str) -> str:
    return json.dumps(str(text))


def _build_over_tree_usda(
    prim_variants: Mapping[str, Mapping[str, str]] | None = None,
    prim_payloads: Mapping[str, str] | None = None,
    extra_prim_bodies: Mapping[str, Sequence[str]] | None = None,
) -> str:
    """Render nested USD ``over`` blocks for variants, payloads, and child definitions."""
    root: dict[str, Any] = {"children": {}, "variants": {}, "payload": None, "bodies": []}

    def _ensure_node(prim_path: str) -> dict[str, Any]:
        parts = [p for p in str(prim_path).strip().split("/") if p]
        node = root
        for part in parts:
            node = node["children"].setdefault(
                part, {"children": {}, "variants": {}, "payload": None, "bodies": []}
            )
        return node

    for prim_path, vdict in (prim_variants or {}).items():
        if not vdict:
            continue
        node = _ensure_node(prim_path)
        for k, v in vdict.items():
            node["variants"][str(k)] = str(v)

    for prim_path, payload_url in (prim_payloads or {}).items():
        if not payload_url:
            continue
        node = _ensure_node(prim_path)
        node["payload"] = str(payload_url)

    for prim_path, body_lines in (extra_prim_bodies or {}).items():
        if not body_lines:
            continue
        node = _ensure_node(prim_path)
        node["bodies"].extend(str(line) for line in body_lines)

    lines: list[str] = []

    def _emit(name: str, node: dict[str, Any], depth: int) -> None:
        ind = "    " * depth
        meta_lines: list[str] = []
        if node["payload"]:
            meta_lines.append(f"{ind}    prepend payload = {_usda_asset_path(node['payload'])}")
        if node["variants"]:
            meta_lines.append(f"{ind}    variants = {{")
            for vk, vv in sorted(node["variants"].items()):
                meta_lines.append(f"{ind}        string {vk} = {_usda_quote(vv)}")
            meta_lines.append(f"{ind}    }}")

        if meta_lines:
            lines.append(f'{ind}over "{name}" (')
            lines.extend(meta_lines)
            lines.append(f"{ind})")
        else:
            lines.append(f'{ind}over "{name}"')
        lines.append(f"{ind}{{")
        for bline in node["bodies"]:
            lines.append(f"{ind}    {bline}" if bline else "")
        for cname in sorted(node["children"]):
            _emit(cname, node["children"][cname], depth + 1)
        lines.append(f"{ind}}}")

    for top_name in sorted(root["children"]):
        _emit(top_name, root["children"][top_name], 0)
        lines.append("")

    return "\n".join(lines).rstrip()


def _camera_def_lines(
    cam_leaf: str,
    *,
    horizontal_aperture: float,
    focal_length: float,
    clipping_range: tuple[float, float],
    focus_distance: float,
    f_stop_usd: float,
) -> list[str]:
    return [
        f'def Camera "{cam_leaf}"',
        "{",
        f"    float2 clippingRange = ({float(clipping_range[0]):g}, {float(clipping_range[1]):g})",
        f"    float focalLength = {float(focal_length):g}",
        f"    float horizontalAperture = {float(horizontal_aperture):g}",
        f"    float focusDistance = {float(focus_distance):g}",
        f"    float fStop = {float(f_stop_usd):g}",
        "    matrix4d xformOp:transform = ( (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 2, 1) )",
        '    uniform token[] xformOpOrder = ["xformOp:transform"]',
        "}",
    ]


def _build_render_product_usda(
    prod_name: str,
    *,
    camera_prim: str,
    width: int,
    height: int,
    rendermode: str,
    pt_total_spp: int,
    pt_spp_per_iter: int,
    max_bounces: int,
    denoiser_blend: float,
    indirect_diffuse: bool,
    aa_op: int,
    dlss_mode: int,
    tonemap_name: str,
    post_active: bool,
    dof_post_enabled: bool,
    bloom_active: bool,
    bloom_scale: float,
    bloom_cutoff: float,
) -> str:
    is_pt = rendermode == "PathTracing"
    schemas = [
        "OmniRtxSettingsCommonAPI_1",
        "OmniRtxSettingsCommonAdvancedAPI_1",
        "OmniRtxSettingsPtAPI_1",
        "OmniRtxSettingsPtAdvancedAPI_1",
        "OmniRtxSettingsRtAPI_1",
        "OmniRtxSettingsRtAdvancedAPI_1",
        "OmniRtxPostTonemapAPI_1",
        "OmniRtxPostDofAPI_1",
        "OmniRtxPostBloomPhysicalAPI_1",
        "OmniRtxPostDebugSettingsAPI_1",
    ]
    schema_list = ", ".join(f'"{s}"' for s in schemas)
    tm_tok = OVRTX_TONEMAP_TOKENS.get(tonemap_name, "acesApproximation") if post_active else "acesApproximation"
    aa_tok = OVRTX_AA_TOKENS.get(aa_op, "rtxaa")
    dlss_tok = OVRTX_DLSS_EXEC_TOKENS.get(dlss_mode, "rtxaa")
    var_path = f"{_RENDER_SCOPE}/{prod_name}/LdrColor"

    attrs = [
        f"        rel camera = <{camera_prim}>",
        f"        rel orderedVars = [<{var_path}>]",
        f"        uniform int2 resolution = ({int(width)}, {int(height)})",
        f'        token omni:rtx:rendermode = "{rendermode}"',
        f'        token omni:rtx:post:aa:op = "{aa_tok}"',
        f'        token omni:rtx:post:dlss:execMode = "{dlss_tok}"',
        f'        token omni:rtx:post:tonemap:operator = "{tm_tok}"',
        f"        bool omni:rtx:post:dof:enabled = 0",
        f"        bool omni:rtx:post:lensFlares:enabled = {1 if (post_active and bloom_active and not is_pt) else 0}",
        '        token[] omni:rtx:waitForEvents = ["AllLoadingFinished", "OnlyOnFirstRequest"]',
    ]
    if is_pt:
        attrs.extend(
            [
                f"        uint omni:rtx:pt:samplesPerPixel = {max(1, int(pt_total_spp))}",
                f"        int omni:rtx:pt:samplesPerIteration = {max(1, int(pt_spp_per_iter))}",
                "        bool omni:rtx:pt:denoising:enabled = 1",
                f"        float omni:rtx:pt:denoising:blendFactor = {float(denoiser_blend):g}",
                "        bool omni:rtx:pt:fireflyFilter:enabled = 1",
                "        bool omni:rtx:pt:radianceCache:enabled = 0",
                '        token omni:rtx:pt:pixelFilter:filter = "gaussian"',
                "        float omni:rtx:pt:pixelFilter:radius = 1.5",
                f"        uint omni:rtx:pt:limits:maxBounces = {max(1, int(max_bounces))}",
                f"        uint omni:rtx:pt:limits:extraSpecularAndTransmissiveBounces = {max(1, int(max_bounces))}",
            ]
        )
    else:
        attrs.extend(
            [
                f"        bool omni:rtx:rt:indirectdiffuse:enabled = {1 if indirect_diffuse else 0}",
                f"        uint omni:rtx:rtpt:maxBounces = {max(1, int(max_bounces))}",
                f"        uint omni:rtx:rtpt:extraSpecularAndTransmissiveBounces = {max(1, int(max_bounces))}",
            ]
        )
        if post_active and bloom_active:
            c = float(bloom_cutoff)
            attrs.extend(
                [
                    "        bool omni:rtx:post:lensFlares:physicalSettings = 1",
                    "        bool omni:rtx:post:lensFlares:energyConstrainingBlend = 1",
                    f"        float omni:rtx:post:lensFlares:flareScale = {float(bloom_scale):g}",
                    f"        float3 omni:rtx:post:lensFlares:cutoffPoint = ({c:g}, {c:g}, {c:g})",
                ]
            )

    attr_block = "\n".join(attrs)
    return (
        f'    def RenderProduct "{prod_name}" (\n'
        f"        prepend apiSchemas = [{schema_list}]\n"
        f"    )\n"
        f"    {{\n"
        f"{attr_block}\n\n"
        f'        def RenderVar "LdrColor"\n'
        f"        {{\n"
        f'            uniform string sourceName = "LdrColor"\n'
        f"        }}\n"
        f"    }}"
    )


def build_wrapper_usda(
    scene_usd: Path,
    *,
    meters_per_unit: float = 1.0,
    up_axis: str = "Z",
    prim_variants: Mapping[str, Mapping[str, str]] | None = None,
    prim_payloads: Mapping[str, str] | None = None,
    camera_prim: str | None = None,
    camera_params: Mapping[str, Any] | None = None,
    render_products_usda: Sequence[str] = (),
) -> str:
    """Compose a lightweight in-memory USDA root layer sublayering ``scene_usd``."""
    extra_bodies: dict[str, list[str]] = {}
    if camera_prim and camera_params is not None:
        parts = [p for p in camera_prim.strip().split("/") if p]
        if len(parts) >= 2:
            parent_path = "/" + "/".join(parts[:-1])
            extra_bodies[parent_path] = _camera_def_lines(
                parts[-1],
                horizontal_aperture=float(camera_params["horizontal_aperture"]),
                focal_length=float(camera_params["focal_length"]),
                clipping_range=tuple(camera_params["clipping_range"]),
                focus_distance=float(camera_params["focus_distance"]),
                f_stop_usd=float(camera_params["f_stop_usd"]),
            )
        elif len(parts) == 1:
            # Top-level camera prim
            extra_bodies["__ROOT__"] = _camera_def_lines(
                parts[0],
                horizontal_aperture=float(camera_params["horizontal_aperture"]),
                focal_length=float(camera_params["focal_length"]),
                clipping_range=tuple(camera_params["clipping_range"]),
                focus_distance=float(camera_params["focus_distance"]),
                f_stop_usd=float(camera_params["f_stop_usd"]),
            )

    root_cam_lines = extra_bodies.pop("__ROOT__", [])
    over_tree = _build_over_tree_usda(
        prim_variants=prim_variants,
        prim_payloads=prim_payloads,
        extra_prim_bodies=extra_bodies,
    )

    sections = [
        "#usda 1.0",
        "(",
        f"    metersPerUnit = {float(meters_per_unit):g}",
        f'    upAxis = "{up_axis}"',
        "    subLayers = [",
        f"        {_usda_asset_path(scene_usd.resolve().as_posix())}",
        "    ]",
        ")",
    ]
    if over_tree:
        sections.append("")
        sections.append(over_tree)
    if root_cam_lines:
        sections.append("")
        sections.append("\n".join(root_cam_lines))
    if render_products_usda:
        scope_name = _RENDER_SCOPE.lstrip("/")
        sections.append("")
        sections.append(f'def Scope "{scope_name}"')
        sections.append("{")
        sections.append("\n\n".join(render_products_usda))
        sections.append("}")
    return "\n".join(sections) + "\n"


def quat_pos_to_usd_matrices(tfs: np.ndarray) -> np.ndarray:
    """Convert ``(N, 7)`` ``[px, py, pz, qx, qy, qz, qw]`` rows to ``(N, 4, 4)`` USD row-vector matrices."""
    arr = np.asarray(tfs, dtype=np.float64)
    if arr.ndim == 1:
        arr = arr[None, :]
    n = arr.shape[0]
    m = np.broadcast_to(np.eye(4, dtype=np.float64), (n, 4, 4)).copy()
    if n == 0:
        return m

    finite = np.all(np.isfinite(arr), axis=1)
    if not np.any(finite):
        return m

    px, py, pz = arr[finite, 0], arr[finite, 1], arr[finite, 2]
    q = arr[finite, 3:7]
    q_norm = np.linalg.norm(q, axis=1, keepdims=True)
    valid_q = (q_norm[:, 0] > 1e-12)
    q_unit = np.where(valid_q[:, None], q / np.maximum(q_norm, 1e-12), np.array([0.0, 0.0, 0.0, 1.0]))
    qx, qy, qz, qw = q_unit[:, 0], q_unit[:, 1], q_unit[:, 2], q_unit[:, 3]

    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz

    mf = np.zeros((int(np.sum(finite)), 4, 4), dtype=np.float64)
    mf[:, 3, 3] = 1.0
    mf[:, 3, 0] = px
    mf[:, 3, 1] = py
    mf[:, 3, 2] = pz
    # USD row-vector convention: p_world = p_local @ M => R_row = R_col^T
    mf[:, 0, 0] = 1.0 - 2.0 * (yy + zz)
    mf[:, 0, 1] = 2.0 * (xy + wz)
    mf[:, 0, 2] = 2.0 * (xz - wy)
    mf[:, 1, 0] = 2.0 * (xy - wz)
    mf[:, 1, 1] = 1.0 - 2.0 * (xx + zz)
    mf[:, 1, 2] = 2.0 * (yz + wx)
    mf[:, 2, 0] = 2.0 * (xz + wy)
    mf[:, 2, 1] = 2.0 * (yz - wx)
    mf[:, 2, 2] = 1.0 - 2.0 * (xx + yy)
    m[finite] = mf
    return m


def extract_scale_shear(m0: np.ndarray) -> np.ndarray:
    """Extract USD row-vector scale-shear 4x4 matrix ``ss`` such that ``m0 = ss @ m0_rt``."""
    a = np.asarray(m0[:3, :3], dtype=np.float64)
    if not np.all(np.isfinite(a)):
        return np.eye(4, dtype=np.float64)
    u, _, vt = np.linalg.svd(a)
    r = u @ vt
    if np.linalg.det(r) < 0.0:
        u[:, -1] *= -1.0
        r = u @ vt
    s = a @ r.T
    ss = np.eye(4, dtype=np.float64)
    ss[:3, :3] = s
    return ss


def _decode_ovstage_scalar_string(pdict: Any, col: Any, row_idx: int) -> str:
    import ovstage

    raw = col.array(row_idx) if col.is_array else col.array(0)[row_idx]
    if isinstance(raw, np.ndarray):
        return bytes(raw).decode("utf-8", errors="replace").rstrip("\x00")
    if isinstance(raw, (bytes, bytearray)):
        return bytes(raw).decode("utf-8", errors="replace").rstrip("\x00")
    if isinstance(raw, (int, np.integer)):
        try:
            return str(pdict.token_to_string(ovstage.Token(int(raw))))
        except Exception:  # noqa: BLE001
            return str(raw)
    return str(raw)


def _inspect_scene_via_ovstage(
    scene_usd: Path,
    merged_variants: Mapping[str, Mapping[str, str]],
    check_prims: Sequence[str],
) -> tuple[float, str, dict[str, str], set[str]]:
    """Fast pure-``ovstage`` metadata scan (no GPU/renderer init, zero ``pxr``).

    Returns ``(meters_per_unit, up_axis, asset_root_rel_paths, existing_prims)``.
    """
    import ovstage

    # Pass A: read stage-level metersPerUnit & upAxis from scene_usd itself
    meters_per_unit = 1.0
    up_axis = "Z"
    st_meta = ovstage.Stage("fasim.cinema.meta_scan")
    try:
        desc_stage = ovstage.population.Desc(
            domains=ovstage.population.PopulationDomain.NONE,
            stage_metadata_paths=("metersPerUnit", "upAxis"),
        )
        ovstage.population.open_usd_with_desc(
            st_meta, str(scene_usd), 1, ovstage.population.DEFAULT_TIME, (desc_stage,)
        )
        st_meta.advance_write_floor(1).wait()
        pdict_m = ovstage.PathDictionary(st_meta)
        with st_meta.query() as q:
            with st_meta.read_attributes(
                q, [pdict_m.intern_token("usd-metadata:*")], ovstage.OrdinalRange.latest(1)
            ) as rd:
                while True:
                    grp = st_meta.fetch_read_next(rd)
                    if grp is None:
                        break
                    try:
                        for c in grp.columns:
                            aname = pdict_m.token_to_string(c.attribute)
                            if c.tensor_count == 0 or grp.prim_count == 0:
                                continue
                            didx = c.data_row_index(0) if c.has_data_index_map else 0
                            if aname == "usd-metadata:metersPerUnit":
                                val = float(c.array(0)[didx])
                                if np.isfinite(val) and val > 0.0:
                                    meters_per_unit = val
                            elif aname == "usd-metadata:upAxis":
                                tok = _decode_ovstage_scalar_string(pdict_m, c, didx).strip().upper()
                                if tok in ("Y", "Z"):
                                    up_axis = tok
                    finally:
                        st_meta.release_group(grp)
    finally:
        st_meta.destroy()

    # Pass B: apply variant selections and discover customData['fasim_asset_root_rel_path'] + prim existence
    pre_usda = build_wrapper_usda(
        scene_usd,
        meters_per_unit=meters_per_unit,
        up_axis=up_axis,
        prim_variants=merged_variants,
    )
    rel_paths: dict[str, str] = {}
    existing: set[str] = set()
    want_set = {p for p in check_prims if p}

    st_scan = ovstage.Stage("fasim.cinema.payload_scan")
    try:
        sel = ovstage.population.Selector(
            prim_predicate=ovstage.population.PrimPredicate(ovstage.population.PrimPredicateKind.ALL),
            prim_metadata_paths=("customData:fasim_asset_root_rel_path",),
        )
        desc = ovstage.population.Desc(
            domains=ovstage.population.PopulationDomain.NONE,
            selectors=(sel,),
        )
        ovstage.population.open_usd_from_string_with_desc(
            st_scan, pre_usda, 1, ovstage.population.DEFAULT_TIME, (desc,)
        )
        st_scan.advance_write_floor(1).wait()
        pdict = ovstage.PathDictionary(st_scan)

        # Read customData:fasim_asset_root_rel_path across all prims
        with st_scan.query() as q:
            with st_scan.read_attributes(
                q,
                [pdict.intern_token("usd-metadata:customData:fasim_asset_root_rel_path")],
                ovstage.OrdinalRange.latest(1),
            ) as rd:
                while True:
                    grp = st_scan.fetch_read_next(rd)
                    if grp is None:
                        break
                    try:
                        paths = pdict.get_path_strings(grp.prim_list)
                        for c in grp.columns:
                            if c.tensor_count == 0:
                                continue
                            for i in range(grp.prim_count):
                                pidx = grp.prim_index(i) if grp.has_prim_index_map else (grp.prim_offset + i)
                                didx = c.data_row_index(i) if c.has_data_index_map else i
                                rel = _decode_ovstage_scalar_string(pdict, c, didx).strip()
                                if rel:
                                    rel_paths[paths[pidx]] = rel
                    finally:
                        st_scan.release_group(grp)

        # Check existence of candidate camera/object prims
        if want_set:
            want_list = sorted(want_set)
            with pdict.create_path_list_from_strings(want_list) as plist:
                with st_scan.query_from_path_list(plist) as q_chk:
                    with st_scan.read_attributes(
                        q_chk, [pdict.intern_token("usd-path")], ovstage.OrdinalRange.latest(1)
                    ) as rd:
                        while True:
                            grp = st_scan.fetch_read_next(rd)
                            if grp is None:
                                break
                            try:
                                paths = pdict.get_path_strings(grp.prim_list)
                                for i in range(grp.prim_count):
                                    pidx = grp.prim_index(i) if grp.has_prim_index_map else (grp.prim_offset + i)
                                    existing.add(paths[pidx])
                            finally:
                                st_scan.release_group(grp)
    finally:
        st_scan.destroy()

    return meters_per_unit, up_axis, rel_paths, existing


def _read_initial_world_matrices(
    stage: Any,
    pdict: Any,
    prim_paths: Sequence[str],
    ordinal: int,
) -> dict[str, np.ndarray]:
    """Read initial ``omni:fabric:worldMatrix`` for each existing prim in ``prim_paths``."""
    import ovstage

    result: dict[str, np.ndarray] = {}
    if not prim_paths:
        return result
    tokens = [pdict.intern_token(n) for n in ("omni:fabric:worldMatrix", "omni:worldMatrix", "omni:xform")]
    with pdict.create_path_list_from_strings(list(prim_paths)) as plist:
        with stage.query_from_path_list(plist) as q:
            with stage.read_attributes(q, tokens, ovstage.OrdinalRange.latest(ordinal)) as rd:
                while True:
                    grp = stage.fetch_read_next(rd)
                    if grp is None:
                        break
                    try:
                        cols = {pdict.token_to_string(c.attribute): c for c in grp.columns}
                        mat_col = (
                            cols.get("omni:fabric:worldMatrix")
                            or cols.get("omni:worldMatrix")
                            or cols.get("omni:xform")
                        )
                        if mat_col is None or mat_col.tensor_count == 0:
                            continue
                        mats = np.array(mat_col.array(0), copy=True)
                        group_paths = pdict.get_path_strings(grp.prim_list)
                        for i in range(grp.prim_count):
                            pidx = grp.prim_index(i) if grp.has_prim_index_map else (grp.prim_offset + i)
                            didx = mat_col.data_row_index(i) if mat_col.has_data_index_map else i
                            result[group_paths[pidx]] = mats[didx]
                    finally:
                        stage.release_group(grp)
    return result


def _extract_rgb_from_step_output(step_out: Any, product_path: str) -> tuple[np.ndarray, bool]:
    """Extract contiguous ``uint8`` RGB array and convergence flag from one RenderProduct."""
    import ovrtx

    prod_out = step_out[product_path]
    frame = prod_out.frames[-1]
    rv = next(iter(frame.render_vars.values()))
    if rv.status != ovrtx.EventStatus.COMPLETED:
        raise RuntimeError(f"OVRTX RenderVar failed for {product_path}: {rv.error_message}")
    with rv.map(device=ovrtx.Device.CPU) as mapped:
        arr = np.from_dlpack(mapped).copy()
    if arr.dtype != np.uint8:
        arr = (np.clip(arr, 0.0, 1.0) * 255.0 + 0.5).astype(np.uint8)
    if arr.ndim == 3 and arr.shape[-1] == 4:
        arr = arr[..., :3]
    return np.ascontiguousarray(arr, dtype=np.uint8), bool(frame.converged)


def render_take_ovrtx(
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
    gpu: str | None = None,
    cache_root: str | Path | None = None,
    start_frame: int = 0,
) -> dict[str, Any]:
    """Standalone OVRTX + OVStage Pass 2 offline cinematography renderer."""
    from .cinema_renderer import (
        QUALITY_PRESETS,
        _build_vignette_mask,
        _composite_pip,
        _draw_subtitle_hud,
        _save_contact_sheet,
    )

    _configure_runtime_env()
    try:
        import ovrtx
        import ovstage
    except ModuleNotFoundError as exc:
        raise RuntimeError(
            "OVRTX backend requires 'ovrtx' and 'ovstage' in an isolated uv environment. "
            "Run: ./exts/fasim.replicator.sdg/scripts/setup_ovrtx_venv.sh"
        ) from exc

    take = Path(take_dir).expanduser().resolve()
    track_path = take / "stage_track.npz"
    cues_path = take / "cues.json"
    if not track_path.is_file():
        raise FileNotFoundError(f"Missing stage_track.npz in take dir: {take}")
    if not cues_path.is_file():
        raise FileNotFoundError(f"Missing cues.json in take dir: {take}")

    meta, cues = load_cues_json(cues_path)
    track = StageTrack.load(track_path)

    if camera_script is not None:
        script = load_cinema_script(camera_script)
    elif (take / "camera_script.yaml").is_file():
        script = load_cinema_script(take / "camera_script.yaml")
    else:
        script = CinemaScript()

    eff_quality = str(quality or script.quality or "hd").strip().lower()
    preset = QUALITY_PRESETS.get(eff_quality, QUALITY_PRESETS["hd"])
    eff_rendermode = str(rendermode or script.rendermode or preset["rendermode"])
    if eff_rendermode == "RaytracedLighting":
        _log("Note: OVRTX maps legacy 'RaytracedLighting' to 'RealTimePathTracing'")
        eff_rendermode = "RealTimePathTracing"
    eff_subframes = int(
        subframes
        if subframes is not None
        else (script.subframes if script.subframes is not None else preset["subframes"])
    )
    eff_cut_subframes = max(eff_subframes, int(preset.get("cut_subframes", max(eff_subframes, 3))))
    eff_aa_op = int(preset.get("aa_op", 4))
    eff_dlss = int(preset.get("dlss_mode", 3))
    eff_pt_spp = int(preset.get("pt_spp", 1))
    eff_max_bounces = int(preset.get("max_bounces", 6))
    eff_indirect_diffuse = bool(preset.get("indirect_diffuse", True))
    eff_denoiser_blend = float(preset.get("denoiser_blend", 0.0))
    post_cfg = script.post_processing
    post_active = bool(post_cfg.enabled and not no_post)
    is_pt = eff_rendermode == "PathTracing"

    # For PathTracing, OVRTX executes samplesPerIteration in a single GPU launch without
    # Hydra's multi-subframe xform sync lag. Match total spp = pt_spp * eff_subframes.
    pt_total_spp = max(1, eff_pt_spp * eff_subframes)
    pt_spp_per_iter = min(pt_total_spp, 16)
    pt_max_steps = max(1, (pt_total_spp + pt_spp_per_iter - 1) // pt_spp_per_iter + 1)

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

    _log("=" * 68)
    _log(f"Backend   : ovrtx {ovrtx.__version__} + ovstage {ovstage.__version__}")
    _log(f"Take      : {take} ({len(track)} samples, {len(track.paths)} rigid bodies, sim={track.duration_sim_s:.2f}s)")
    _log(f"Scene USD : {scene_usd}")
    mode_desc = (
        f"PathTracing ({pt_total_spp} spp, {pt_spp_per_iter}/iter, quality={eff_quality})"
        if is_pt
        else f"RealTimePathTracing ({eff_subframes} subframes, quality={eff_quality})"
    )
    _log(f"Render    : {eff_w}x{eff_h} @ {eff_fps}fps | {mode_desc}")
    _log(f"Shots ({len(scheduled)}):")
    for s in scheduled:
        _log(
            f"  [{s.start_sim_t:6.2f}s -> {s.end_sim_t:6.2f}s] {s.shot.name:24s} "
            f"mode={s.shot.mode:8s} speed={s.shot.speed:g}x  label={s.shot.label!r}"
        )
    _log("=" * 68)

    wall_t0 = time.monotonic()

    # Collect camera prim candidates to verify existence in composed stage
    candidate_cams: list[str] = []
    if script.pip.enabled and not no_pip and script.pip.camera_prim:
        candidate_cams.append(script.pip.camera_prim)
    override_cam_paths: list[str] = []
    for sched in scheduled:
        if sched.shot.mode == "camera_prim" and sched.shot.camera_prim:
            if sched.shot.camera_prim not in override_cam_paths:
                override_cam_paths.append(sched.shot.camera_prim)
                candidate_cams.append(sched.shot.camera_prim)

    ovrtx.register_schema_paths()
    stage_mpu, up_axis, rel_payloads, existing_cams = _inspect_scene_via_ovstage(
        scene_usd, merged_variants, candidate_cams
    )

    # Resolve any customData['fasim_asset_root_rel_path'] payloads
    prim_payloads: dict[str, str] = {}
    if rel_payloads:
        asset_root = _resolve_asset_root()
        for ppath, rel in sorted(rel_payloads.items()):
            full_url = _resolve_asset_url_with_fallbacks(asset_root, rel)
            prim_payloads[ppath] = full_url
            _log(f"Asset-root payload: {ppath} -> {full_url}")

    for ppath, vdict in sorted(merged_variants.items()):
        for vname, vval in sorted(vdict.items()):
            _log(f"Variant applied: {ppath}:{vname} = {vval}")

    lens_scale = usd_camera_lens_scale(stage_mpu)
    dof_active = bool(post_active and post_cfg.dof_enabled)
    bloom_active = bool(post_active and post_cfg.bloom_enabled and not is_pt)
    vignette_mask = (
        _build_vignette_mask(eff_h, eff_w, post_cfg.vignette_strength)
        if (post_active and post_cfg.vignette_enabled)
        else None
    )
    if post_active:
        # Both PathTracing and RealTimePathTracing in OVRTX trace native thin-lens DoF from UsdGeom.Camera
        dof_mode = "raytraced"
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

    cam_path = script.camera_prim
    product_defs: list[str] = []
    main_prod_path = f"{_RENDER_SCOPE}/Main"
    product_defs.append(
        _build_render_product_usda(
            "Main",
            camera_prim=cam_path,
            width=eff_w,
            height=eff_h,
            rendermode=eff_rendermode,
            pt_total_spp=pt_total_spp,
            pt_spp_per_iter=pt_spp_per_iter,
            max_bounces=eff_max_bounces,
            denoiser_blend=eff_denoiser_blend,
            indirect_diffuse=eff_indirect_diffuse,
            aa_op=eff_aa_op,
            dlss_mode=eff_dlss,
            tonemap_name=post_cfg.tonemap,
            post_active=post_active,
            dof_post_enabled=dof_active,
            bloom_active=bloom_active,
            bloom_scale=post_cfg.bloom_scale,
            bloom_cutoff=post_cfg.bloom_cutoff,
        )
    )

    pip_prod_path: str | None = None
    pip_size = (0, 0)
    if script.pip.enabled and not no_pip:
        if script.pip.camera_prim in existing_cams:
            pw = max(64, int(round(eff_w * script.pip.scale / 2.0)) * 2)
            ph = max(64, int(round(eff_h * script.pip.scale / 2.0)) * 2)
            pip_size = (pw, ph)
            pip_prod_path = f"{_RENDER_SCOPE}/PiP"
            pip_spp = max(4, min(pt_total_spp, 8))
            product_defs.append(
                _build_render_product_usda(
                    "PiP",
                    camera_prim=script.pip.camera_prim,
                    width=pw,
                    height=ph,
                    rendermode=eff_rendermode,
                    pt_total_spp=pip_spp,
                    pt_spp_per_iter=min(pip_spp, pt_spp_per_iter),
                    max_bounces=eff_max_bounces,
                    denoiser_blend=eff_denoiser_blend,
                    indirect_diffuse=eff_indirect_diffuse,
                    aa_op=eff_aa_op,
                    dlss_mode=eff_dlss,
                    tonemap_name=post_cfg.tonemap,
                    post_active=post_active,
                    dof_post_enabled=False,
                    bloom_active=False,
                    bloom_scale=0.0,
                    bloom_cutoff=post_cfg.bloom_cutoff,
                )
            )
            _log(f"PiP enabled: {script.pip.camera_prim} ({pw}x{ph}, corner={script.pip.corner})")
        else:
            _log(f"WARN PiP camera prim not found: {script.pip.camera_prim}")

    override_prod_map: dict[str, str] = {}
    for idx_o, opath in enumerate(override_cam_paths):
        if opath in existing_cams:
            pname = f"Override_{idx_o}"
            override_prod_map[opath] = f"{_RENDER_SCOPE}/{pname}"
            product_defs.append(
                _build_render_product_usda(
                    pname,
                    camera_prim=opath,
                    width=eff_w,
                    height=eff_h,
                    rendermode=eff_rendermode,
                    pt_total_spp=pt_total_spp,
                    pt_spp_per_iter=pt_spp_per_iter,
                    max_bounces=eff_max_bounces,
                    denoiser_blend=eff_denoiser_blend,
                    indirect_diffuse=eff_indirect_diffuse,
                    aa_op=eff_aa_op,
                    dlss_mode=eff_dlss,
                    tonemap_name=post_cfg.tonemap,
                    post_active=post_active,
                    dof_post_enabled=False,
                    bloom_active=False,
                    bloom_scale=0.0,
                    bloom_cutoff=post_cfg.bloom_cutoff,
                )
            )
        else:
            _log(f"WARN Override camera prim not found: {opath}")

    wrapper_usda = build_wrapper_usda(
        scene_usd,
        meters_per_unit=stage_mpu,
        up_axis=up_axis,
        prim_variants=merged_variants,
        prim_payloads=prim_payloads,
        camera_prim=cam_path,
        camera_params={
            "horizontal_aperture": float(script.horizontal_aperture * lens_scale),
            "focal_length": float(script.default_focal_length * lens_scale),
            "clipping_range": tuple(script.clipping_range),
            "focus_distance": 2.0,
            "f_stop_usd": float(post_cfg.f_stop) if dof_active else 0.0,
        },
        render_products_usda=product_defs,
    )

    repo_root = Path(__file__).resolve().parents[5]
    eff_cache = (
        Path(cache_root).expanduser().resolve()
        if cache_root
        else Path(os.environ.get("FASIM_OVRTX_CACHE") or (repo_root / ".ovrtx_cache")).expanduser().resolve()
    )
    eff_cache.mkdir(parents=True, exist_ok=True)
    log_path = Path(tempfile.gettempdir()) / f"fasim_cinema_ovrtx_{os.getpid()}.log"
    eff_gpu = str(gpu if gpu is not None else os.environ.get("FASIM_OVRTX_GPU", "0")).strip() or "0"

    cfg = ovrtx.RendererConfig(
        log_file_path=str(log_path),
        log_level=os.environ.get("FASIM_OVRTX_LOG_LEVEL", "warn"),
        cache_root_path=str(eff_cache),
        active_cuda_gpus=eff_gpu,
        enable_pathtracing=is_pt,
        enable_realtimepathtracing=(not is_pt),
    )

    renderer = None
    stage = None
    ffmpeg_proc: subprocess.Popen | None = None
    try:
        t_init0 = time.monotonic()
        renderer = ovrtx.Renderer(cfg)
        stage = ovstage.Stage(f"fasim.cinema.{os.getpid()}")
        renderer.attach_ovstage(stage)

        ordinal = 1
        ovstage.population.open_usd_from_string(
            stage,
            wrapper_usda,
            ordinal=ordinal,
            domains=ovstage.PopulationDomain.RENDERING,
        )
        stage.compute_hierarchy(ordinal, ordinal)
        stage.advance_write_floor(ordinal=ordinal).wait()
        _log(f"Stage ready in {time.monotonic() - t_init0:.2f}s (gpu={eff_gpu}, cache={eff_cache})")

        pdict = ovstage.PathDictionary(stage)
        world0 = _read_initial_world_matrices(stage, pdict, track.paths, ordinal)
        valid_paths = [p for p in track.paths if p in world0]
        valid_indices = np.array([track.paths.index(p) for p in valid_paths], dtype=np.int64)
        ss_arr = np.stack([extract_scale_shear(world0[p]) for p in valid_paths], axis=0) if valid_paths else np.zeros((0, 4, 4), dtype=np.float64)
        _log(f"Pose binder initialized: {len(valid_paths)}/{len(track.paths)} prims bound")

        director = CameraDirector(
            script,
            objects_map=meta.get("objects") or {},
            active_object_prim=str(meta.get("active_object_prim") or ""),
            base_link_prim=str(meta.get("base_link_prim") or ""),
        )

        res_scale = float(eff_h) / float(max(1, script.resolution[1]))
        eff_pip_margin = max(0, int(round(script.pip.margin_px * res_scale)))
        eff_pip_border = max(0, int(round(script.pip.border_px * res_scale)))
        eff_sub_font = max(12, int(round(script.subtitles.font_size * res_scale)))

        with (
            pdict.create_path_list_from_strings(valid_paths) as obj_plist,
            stage.query_from_path_list(obj_plist) as obj_q,
            pdict.create_path_list_from_strings([cam_path]) as cam_plist,
            stage.query_from_path_list(cam_plist) as cam_q,
        ):
            # Enable direct world-space omni:xform writes on tracked bodies and main camera
            ordinal += 1
            if valid_paths:
                stage.write_attribute(
                    obj_q,
                    "omni:resetXformStack",
                    ordinal,
                    np.full(len(valid_paths), True, dtype=np.bool_),
                    is_array=False,
                ).wait()
            stage.write_attribute(
                cam_q,
                "omni:resetXformStack",
                ordinal,
                np.array([True], dtype=np.bool_),
                is_array=False,
            ).wait()
            stage.advance_write_floor(ordinal=ordinal).wait()

            def _apply_frame_state(plan: RenderFramePlan, *, use_filter: bool) -> Any:
                nonlocal ordinal
                tfs_all = track.sample_all(plan.sim_t)
                ev = director.evaluate_frame(plan, track.sample_prim_pose, use_filter=use_filter)

                ordinal += 1
                if valid_paths:
                    m_rt = quat_pos_to_usd_matrices(tfs_all[valid_indices])
                    mats = np.ascontiguousarray(ss_arr @ m_rt, dtype=np.float64)
                    stage.write_attribute(
                        obj_q,
                        "omni:xform",
                        ordinal,
                        mats,
                        is_array=False,
                        semantic=ovstage.AttributeSemantic.MATRIX,
                    ).wait()

                cam_mat = np.ascontiguousarray(ev.world_matrix[None, :, :], dtype=np.float64)
                stage.write_attribute(
                    cam_q,
                    "omni:xform",
                    ordinal,
                    cam_mat,
                    is_array=False,
                    semantic=ovstage.AttributeSemantic.MATRIX,
                ).wait()
                stage.write_attribute(
                    cam_q,
                    "focalLength",
                    ordinal,
                    np.array([ev.focal_length * lens_scale], dtype=np.float32),
                    is_array=False,
                ).wait()
                if dof_active:
                    if ev.focus_distance is not None:
                        stage.write_attribute(
                            cam_q,
                            "focusDistance",
                            ordinal,
                            np.array([ev.focus_distance], dtype=np.float32),
                            is_array=False,
                        ).wait()
                    fstop_usd = (
                        float(ev.f_stop)
                        if (ev.f_stop is not None and ev.f_stop > 0.0)
                        else 0.0
                    )
                    stage.write_attribute(
                        cam_q,
                        "fStop",
                        ordinal,
                        np.array([fstop_usd], dtype=np.float32),
                        is_array=False,
                    ).wait()

                stage.compute_hierarchy(ordinal, ordinal)
                stage.advance_write_floor(ordinal=ordinal).wait()
                return ev

            def _step_and_read(active_prods: set[str], *, is_cut: bool) -> dict[str, np.ndarray]:
                dt_step = 1.0 / float(eff_fps)
                if is_pt:
                    renderer.clear_history(active_prods)
                    step_out = None
                    for _ in range(pt_max_steps):
                        step_out = renderer.step(active_prods, dt_step, ordinal=ordinal)
                        if all(
                            bool(step_out[p].frames and step_out[p].frames[-1].converged)
                            for p in active_prods
                        ):
                            break
                else:
                    if is_cut:
                        renderer.clear_history(active_prods)
                    n_sf = eff_cut_subframes if is_cut else eff_subframes
                    step_out = None
                    for _ in range(max(1, n_sf)):
                        step_out = renderer.step(active_prods, dt_step, ordinal=ordinal)

                assert step_out is not None
                out_imgs: dict[str, np.ndarray] = {}
                for p in active_prods:
                    img, _ = _extract_rgb_from_step_output(step_out, p)
                    out_imgs[p] = img
                del step_out
                return out_imgs

            eff_start_frame = max(0, min(int(start_frame or 0), len(plans)))

            # Warmup shaders & remote asset streaming
            if plans and eff_start_frame == 0:
                _apply_frame_state(plans[0], use_filter=False)
                warm_prods = {main_prod_path}
                if pip_prod_path is not None:
                    warm_prods.add(pip_prod_path)
                _step_and_read(warm_prods, is_cut=True)
                director.reset_filters()
            elif plans and eff_start_frame > 0:
                # Replay CameraDirector smoothing state to exact resume frame, then warm up
                # shaders + RTPT temporal history on the last few frames before eff_start_frame.
                warm_count = min(eff_start_frame, 6)
                warm_begin = eff_start_frame - warm_count
                for p_skip in plans[:warm_begin]:
                    director.evaluate_frame(p_skip, track.sample_prim_pose, use_filter=True)
                warm_prods = {main_prod_path}
                if pip_prod_path is not None:
                    warm_prods.add(pip_prod_path)
                for j_w, p_w in enumerate(plans[warm_begin:eff_start_frame]):
                    _apply_frame_state(p_w, use_filter=True)
                    _step_and_read(warm_prods, is_cut=(j_w == 0))
                _log(
                    f"Resuming from frame {eff_start_frame}/{len(plans)} "
                    f"(sim_t={plans[eff_start_frame].sim_t:.3f}s, warmed {warm_count} frames)"
                )

            def _render_one(
                plan: RenderFramePlan,
                *,
                use_filter: bool = True,
                is_cut: bool = False,
            ) -> np.ndarray:
                ev = _apply_frame_state(plan, use_filter=use_filter)

                active_main = main_prod_path
                using_override = False
                if ev.camera_prim_override and ev.camera_prim_override in override_prod_map:
                    active_main = override_prod_map[ev.camera_prim_override]
                    using_override = True

                active_prods = {active_main}
                use_pip_now = pip_prod_path is not None and not using_override
                if use_pip_now and pip_prod_path is not None:
                    active_prods.add(pip_prod_path)

                imgs = _step_and_read(active_prods, is_cut=is_cut)
                frame = imgs[active_main]

                if vignette_mask is not None and not using_override:
                    frame = np.clip(frame.astype(np.float32) * vignette_mask, 0.0, 255.0).astype(np.uint8)

                if use_pip_now and pip_prod_path is not None and pip_prod_path in imgs:
                    p_rgb = imgs[pip_prod_path]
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

            # ---- Mode 1: Fast keyframe preview ----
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
                    "backend": "ovrtx",
                    "ovrtx_version": str(ovrtx.__version__),
                    "ovstage_version": str(ovstage.__version__),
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

            render_plans = plans[eff_start_frame:]
            n_frames = len(render_plans)
            render_t0 = time.monotonic()
            prev_shot_key: tuple[str, float] | None = (
                (plans[eff_start_frame - 1].active.shot.name, plans[eff_start_frame - 1].active.start_sim_t)
                if eff_start_frame > 0
                else None
            )
            for idx, plan in enumerate(render_plans):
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
                    abs_frame = eff_start_frame + idx + 1
                    _log(
                        f"  frame {abs_frame:4d}/{len(plans)} ({100.0 * abs_frame / max(1, len(plans)):5.1f}%) "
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
                "backend": "ovrtx",
                "ovrtx_version": str(ovrtx.__version__),
                "ovstage_version": str(ovstage.__version__),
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
                "pt_total_spp": pt_total_spp if is_pt else None,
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
        gc.collect()
        if renderer is not None:
            try:
                renderer.destroy()
            except Exception:  # noqa: BLE001
                pass
        if stage is not None:
            try:
                stage.destroy()
            except Exception:  # noqa: BLE001
                pass
