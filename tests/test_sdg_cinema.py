"""Unit tests for FaSim SDG two-stage cinematography director & timeline engine."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

SDG_EXT = Path(__file__).resolve().parents[1] / "exts" / "fasim.replicator.sdg"
if str(SDG_EXT) not in sys.path:
    sys.path.insert(0, str(SDG_EXT))

from fasim.replicator.sdg.cinema_director import (  # noqa: E402
    CameraDirector,
    CinemaScript,
    CueEvent,
    StageTrack,
    build_render_timeline,
    load_cinema_script,
    look_at_to_usd_matrix,
    quat_slerp_xyzw,
    schedule_shots,
)


def test_look_at_to_usd_matrix_orthonormal_and_minus_z_forward() -> None:
    eye = np.array([2.0, -3.0, 1.5])
    target = np.array([0.5, 0.2, 1.0])
    m = look_at_to_usd_matrix(eye, target)

    assert m.shape == (4, 4)
    np.testing.assert_allclose(m[3, :3], eye, atol=1e-12)
    rot = m[:3, :3]
    # Orthonormal right-handed rotation
    np.testing.assert_allclose(rot @ rot.T, np.eye(3), atol=1e-12)
    assert np.linalg.det(rot) == pytest.approx(1.0, abs=1e-12)
    # Local -Z points directly from eye toward target
    fwd_expected = (target - eye) / np.linalg.norm(target - eye)
    np.testing.assert_allclose(-m[2, :3], fwd_expected, atol=1e-12)

    # Vertical pole safety (looking straight down)
    m_down = look_at_to_usd_matrix([0.0, 0.0, 3.0], [0.0, 0.0, 0.0])
    assert np.all(np.isfinite(m_down))
    np.testing.assert_allclose(m_down[:3, :3] @ m_down[:3, :3].T, np.eye(3), atol=1e-12)


def test_stage_track_slerp_and_prim_resolution(tmp_path: Path) -> None:
    paths = ["/World/robot/base_link", "/World/scene/part"]
    sim_times = np.array([0.0, 1.0, 2.0], dtype=np.float64)
    # Rotate base_link 90 deg around Z from t=0 to t=1, using flipped sign hemisphere at t=1
    q0 = np.array([0.0, 0.0, 0.0, 1.0])
    q90_neg = -np.array([0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0)])
    tfs = np.zeros((3, 2, 7), dtype=np.float32)
    tfs[0, 0] = [0.0, 0.0, 0.0, *q0]
    tfs[1, 0] = [1.0, 2.0, 0.0, *q90_neg]
    tfs[2, 0] = [2.0, 4.0, 0.0, *q90_neg]
    tfs[:, 1, 6] = 1.0

    npz_path = tmp_path / "stage_track.npz"
    np.savez_compressed(npz_path, paths=np.array(paths, dtype=object), sim_times=sim_times, transforms=tfs)

    track = StageTrack.load(npz_path)
    assert len(track) == 3
    assert track.duration_sim_s == pytest.approx(2.0)

    # Halfway at t=0.5 -> position (0.5, 1.0, 0.0), yaw 45 deg (shortest arc!)
    pos, quat = track.sample_prim_pose("/World/robot/base_link", 0.5)
    np.testing.assert_allclose(pos, [0.5, 1.0, 0.0], atol=1e-5)
    expected_q45 = np.array([0.0, 0.0, math.sin(math.pi / 8.0), math.cos(math.pi / 8.0)])
    assert abs(float(np.dot(quat, expected_q45))) == pytest.approx(1.0, abs=1e-5)

    # Child visual prim falls back to its recorded rigid-body ancestor
    child_pose = track.sample_prim_pose("/World/robot/base_link/visuals/mesh_0", 0.5)
    assert child_pose is not None
    np.testing.assert_allclose(child_pose[0], pos, atol=1e-5)

    # Batch sample_all matches single prim sample
    all_mid = track.sample_all(0.5)
    np.testing.assert_allclose(all_mid[0, :3], pos, atol=1e-5)


def test_timeline_constant_sim_time_and_variable_speed() -> None:
    script = CinemaScript.from_dict(
        {
            "fps": 10,
            "shots": [
                {
                    "name": "nav_fast",
                    "mode": "static",
                    "trigger": {"block": "nav", "on": "pre"},
                    "eye": [1.0, 1.0, 2.0],
                    "look_at": [0.0, 0.0, 1.0],
                    "speed": 2.0,
                    "transition": {"type": "cut"},
                },
                {
                    "name": "pick_real",
                    "mode": "static",
                    "trigger": {"block": "pick", "on": "pre"},
                    "eye": [2.0, 0.0, 1.5],
                    "look_at": [0.0, 0.0, 1.0],
                    "speed": 1.0,
                    "transition": {"type": "blend", "duration_sim_s": 0.5},
                },
            ],
        }
    )
    cues = [
        CueEvent(sim_time=0.0, block_id="nav", skill="nav.navigate_to_object", phase="pre"),
        CueEvent(sim_time=4.0, block_id="pick", skill="single_arm.pick", phase="pre"),
    ]
    scheduled, plans = build_render_timeline(script, cues, start_sim_t=0.0, end_sim_t=6.0, fps=10)
    assert [s.shot.name for s in scheduled] == ["nav_fast", "pick_real"]

    # 4s @ 2x = 2.0s video + 2s @ 1x = 2.0s video -> total ~4.0s video = 41 frames @ 10fps
    assert len(plans) in (40, 41)
    # During nav_fast (0..2s video), sim_t advances by 0.2s per 0.1s video frame
    assert plans[5].sim_t == pytest.approx(1.0, abs=1e-6)
    # After entering pick_real (t_sim >= 4.0), sim_t advances at 1.0x (0.1s per frame)
    pick_frames = [p for p in plans if p.active.shot.name == "pick_real"]
    assert pick_frames[0].sim_t == pytest.approx(4.0, abs=1e-6)
    assert pick_frames[1].sim_t == pytest.approx(4.1, abs=1e-6)
    # Blend happens over first 0.5s sim_t of pick_real
    assert pick_frames[2].blend_alpha < 1.0
    assert pick_frames[-1].blend_alpha == pytest.approx(1.0)


def test_camera_director_modes_and_blend() -> None:
    script = load_cinema_script(
        {
            "fps": 20,
            "aliases": {"robot_base": "/World/robot/base_link"},
            "shots": [
                {
                    "name": "follow_yaw",
                    "mode": "follow",
                    "trigger": {"block": "move", "on": "pre"},
                    "target": "robot_base",
                    "follow_frame": "target_yaw",
                    "offset": [-2.0, 0.0, 1.5],
                    "look_offset": [0.0, 0.0, 1.0],
                    "smooth_tau_s": 0.0,
                    "transition": "cut",
                },
                {
                    "name": "orbit_obj",
                    "mode": "orbit",
                    "trigger": {"block": "work", "on": "pre"},
                    "target": "{active_object}",
                    "radius": [2.0, 1.4],
                    "azim_deg": [0.0, 90.0],
                    "elev_deg": 20.0,
                    "duration_sim_s": 2.0,
                    "easing": "linear",
                    "transition": {"type": "blend", "duration_sim_s": 0.5},
                },
                {
                    "name": "dolly_out",
                    "mode": "dolly",
                    "trigger": {"block": "finish", "on": "pre"},
                    "eye_from": [1.0, -1.0, 1.5],
                    "eye_to": [3.0, -3.0, 2.5],
                    "target": "obj:door",
                    "duration_sim_s": 2.0,
                    "easing": "linear",
                    "transition": "cut",
                },
                {
                    "name": "fpv",
                    "mode": "camera_prim",
                    "trigger": {"block": "inspect", "on": "pre"},
                    "camera_prim": "/World/robot/head_camera",
                    "transition": "cut",
                },
            ],
        }
    )

    cues = [
        CueEvent(sim_time=0.0, block_id="move", phase="pre"),
        CueEvent(sim_time=1.0, block_id="work", phase="pre", active_object_prim="/World/scene/part"),
        CueEvent(sim_time=3.0, block_id="finish", phase="pre"),
        CueEvent(sim_time=5.0, block_id="inspect", phase="pre"),
    ]
    _, plans = build_render_timeline(script, cues, start_sim_t=0.0, end_sim_t=5.5, fps=10)

    q_yaw90 = np.array([0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0)])

    def lookup(path: str, sim_t: float):
        if path == "/World/robot/base_link":
            return np.array([sim_t, 0.0, 0.0]), q_yaw90
        if path == "/World/scene/part":
            return np.array([1.0, 2.0, 1.0]), np.array([0.0, 0.0, 0.0, 1.0])
        if path == "/World/scene/door":
            return np.array([0.5, 0.5, 1.2]), np.array([0.0, 0.0, 0.0, 1.0])
        return None

    director = CameraDirector(
        script,
        objects_map={"door": "/World/scene/door"},
        active_object_prim="/World/scene/part",
    )

    # Frame 0 (follow_yaw with yaw=+90deg -> local [-2,0,1.5] rotates to [0,-2,1.5])
    ev0 = director.evaluate_frame(plans[0], lookup, use_filter=False)
    np.testing.assert_allclose(ev0.eye, [0.0, -2.0, 1.5], atol=1e-6)
    np.testing.assert_allclose(ev0.look_at, [0.0, 0.0, 1.0], atol=1e-6)

    # Midpoint of orbit (sim_t=2.0 -> u=0.5 -> radius=1.7, azim=45deg, elev=20deg)
    orbit_mid = next(p for p in plans if abs(p.sim_t - 2.0) < 1e-6)
    ev_orb = director.evaluate_frame(orbit_mid, lookup, use_filter=False)
    assert np.linalg.norm(ev_orb.eye - np.array([1.0, 2.0, 1.0])) == pytest.approx(1.7, abs=1e-5)

    # End of dolly (sim_t=5.0 would be fpv; check sim_t=4.0 -> midpoint of dolly)
    dolly_mid = next(p for p in plans if abs(p.sim_t - 4.0) < 1e-6)
    ev_dol = director.evaluate_frame(dolly_mid, lookup, use_filter=False)
    np.testing.assert_allclose(ev_dol.eye, [2.0, -2.0, 2.0], atol=1e-6)
    np.testing.assert_allclose(ev_dol.look_at, [0.5, 0.5, 1.2], atol=1e-6)

    # FPV camera_prim override
    fpv_plan = next(p for p in plans if p.active.shot.name == "fpv")
    ev_fpv = director.evaluate_frame(fpv_plan, lookup, use_filter=False)
    assert ev_fpv.camera_prim_override == "/World/robot/head_camera"


def test_schedule_shots_subwindow_excludes_future_shots_and_snaps_first() -> None:
    script = CinemaScript.from_dict(
        {
            "fps": 30,
            "shots": [
                {"name": "s1", "mode": "static", "trigger": {"block": "b1", "on": "pre"}},
                {"name": "s2", "mode": "static", "trigger": {"block": "b2", "on": "pre"}},
                {"name": "s3", "mode": "static", "trigger": {"block": "b3", "on": "pre"}},
            ],
        }
    )
    cues = [
        CueEvent(sim_time=0.05, block_id="b1", phase="pre"),
        CueEvent(sim_time=10.0, block_id="b2", phase="pre"),
        CueEvent(sim_time=30.0, block_id="b3", phase="pre"),
    ]
    # Full range snaps s1 (0.05s <= 0.25s) cleanly to 0.0 (no 1-frame default_overview flash)
    full = schedule_shots(script, cues, start_sim_t=0.0, end_sim_t=40.0)
    assert [s.shot.name for s in full] == ["s1", "s2", "s3"]
    assert full[0].start_sim_t == pytest.approx(0.0)

    # Sub-window [12.0, 20.0] keeps only s2 (active at 12.0) and excludes future s3 (30.0)
    sub = schedule_shots(script, cues, start_sim_t=12.0, end_sim_t=20.0)
    assert [s.shot.name for s in sub] == ["s2"]
    assert sub[0].start_sim_t == pytest.approx(12.0)
    assert sub[0].end_sim_t == pytest.approx(20.0)


def test_arc_transition_exact_endpoints_direction_and_lift() -> None:
    script = CinemaScript.from_dict(
        {
            "fps": 20,
            "shots": [
                {
                    "name": "side_neg_y",
                    "mode": "static",
                    "trigger": {"block": "b1", "on": "pre"},
                    "eye": [0.0, -2.0, 1.5],
                    "look_at": [1.0, 0.0, 1.2],
                    "transition": "cut",
                },
                {
                    "name": "side_pos_y",
                    "mode": "static",
                    "trigger": {"block": "b2", "on": "pre"},
                    "eye": [0.0, 2.0, 1.5],
                    "look_at": [1.0, 0.0, 1.2],
                    "transition": {
                        "type": "blend",
                        "duration_sim_s": 2.0,
                        "easing": "smootherstep",
                        "path": "arc",
                        "arc_direction": "cw",
                        "arc_center": [1.0, 0.0, 1.2],
                        "arc_lift_z": 0.5,
                        "arc_radius_boost": -0.2,
                    },
                },
            ],
        }
    )
    cues = [
        CueEvent(sim_time=0.0, block_id="b1", phase="pre"),
        CueEvent(sim_time=1.0, block_id="b2", phase="pre"),
    ]
    _, plans = build_render_timeline(script, cues, start_sim_t=0.0, end_sim_t=3.5, fps=20)
    director = CameraDirector(script)

    def lookup(_path: str, _sim_t: float):
        return None

    # Exact continuity at start (t=1.0) and end (t=3.0) of arc transition
    p_start = next(p for p in plans if abs(p.sim_t - 1.0) < 1e-6)
    p_mid = next(p for p in plans if abs(p.sim_t - 2.0) < 1e-6)
    p_end = next(p for p in plans if abs(p.sim_t - 3.0) < 1e-6)

    ev_start = director.evaluate_frame(p_start, lookup, use_filter=False)
    ev_mid = director.evaluate_frame(p_mid, lookup, use_filter=False)
    ev_end = director.evaluate_frame(p_end, lookup, use_filter=False)

    np.testing.assert_allclose(ev_start.eye, [0.0, -2.0, 1.5], atol=1e-6)
    np.testing.assert_allclose(ev_end.eye, [0.0, 2.0, 1.5], atol=1e-6)
    # CW sweep from -Y around [1, 0] passes through -X (x < 0, y ~ 0) with peak +0.5m lift!
    assert ev_mid.eye[0] < -0.5
    assert ev_mid.eye[1] == pytest.approx(0.0, abs=1e-6)
    assert ev_mid.eye[2] == pytest.approx(2.0, abs=1e-6)
    # Radius at midpoint = sqrt(1^2 + 2^2) - 0.2
    expected_r = math.hypot(1.0, 2.0) - 0.2
    assert math.hypot(ev_mid.eye[0] - 1.0, ev_mid.eye[1]) == pytest.approx(expected_r, abs=1e-6)


def test_post_processing_spec_and_focus_fstop_blending() -> None:
    script = CinemaScript.from_dict(
        {
            "fps": 20,
            "post_processing": {
                "enabled": True,
                "tonemap": "aces",
                "dof": {"enabled": True, "f_stop": 5.6, "focus_offset_m": 0.1, "min_focus_m": 0.4},
                "bloom": {"enabled": True, "scale": 0.015, "cutoff": 3.0},
                "vignette": {"enabled": True, "strength": 0.15},
            },
            "shots": [
                {
                    "name": "wide",
                    "mode": "static",
                    "trigger": {"block": "b1", "on": "pre"},
                    "eye": [0.0, -3.0, 1.5],
                    "look_at": [0.0, 0.0, 1.5],
                    "f_stop": 8.0,
                    "transition": "cut",
                },
                {
                    "name": "closeup",
                    "mode": "static",
                    "trigger": {"block": "b2", "on": "pre"},
                    "eye": [0.0, -1.0, 1.5],
                    "look_at": [0.0, 0.0, 1.5],
                    "f_stop": 4.0,
                    "transition": {"type": "blend", "duration_sim_s": 2.0, "easing": "linear"},
                },
            ],
        }
    )
    assert script.post_processing.enabled is True
    assert script.post_processing.tonemap == "aces"
    assert script.post_processing.f_stop == pytest.approx(5.6)
    assert script.post_processing.bloom_scale == pytest.approx(0.015)
    assert script.post_processing.vignette_strength == pytest.approx(0.15)

    cues = [
        CueEvent(sim_time=0.0, block_id="b1", phase="pre"),
        CueEvent(sim_time=1.0, block_id="b2", phase="pre"),
    ]
    _, plans = build_render_timeline(script, cues, start_sim_t=0.0, end_sim_t=3.5, fps=20)
    director = CameraDirector(script)

    ev_wide = director.evaluate_frame(plans[0], lambda _p, _t: None, use_filter=False)
    assert ev_wide.focus_distance == pytest.approx(3.1, abs=1e-6)
    assert ev_wide.f_stop == pytest.approx(8.0, abs=1e-6)

    p_mid = next(p for p in plans if abs(p.sim_t - 2.0) < 1e-6)
    ev_mid = director.evaluate_frame(p_mid, lambda _p, _t: None, use_filter=False)
    assert ev_mid.focus_distance == pytest.approx(2.1, abs=1e-6)
    assert ev_mid.f_stop == pytest.approx(6.0, abs=1e-6)


def test_script_variants_and_cli_variant_spec_parser() -> None:
    from fasim.replicator.sdg.cinema_renderer import _parse_variant_specs

    script = CinemaScript.from_dict(
        {
            "fps": 60,
            "variants": {
                "/World/scene": {"background": "warehouse"},
                "/World/scene/aging_chamber": {"UpperDoor": "with_door"},
            },
        }
    )
    assert script.variants == {
        "/World/scene": {"background": "warehouse"},
        "/World/scene/aging_chamber": {"UpperDoor": "with_door"},
    }

    parsed = _parse_variant_specs(
        [
            "/World/scene:background=warehouse",
            "/World/scene/aging_chamber:UpperDoor=none",
            "/World/scene/aging_chamber:LowerDoor=with_door",
        ]
    )
    assert parsed == {
        "/World/scene": {"background": "warehouse"},
        "/World/scene/aging_chamber": {"UpperDoor": "none", "LowerDoor": "with_door"},
    }

    with pytest.raises(ValueError):
        _parse_variant_specs(["/World/scene_missing_colon=warehouse"])
    with pytest.raises(ValueError):
        _parse_variant_specs(["/World/scene:background="])


def test_ovrtx_quat_pos_and_scale_shear_math() -> None:
    from fasim.replicator.sdg.cinema_ovrtx_backend import (
        extract_scale_shear,
        quat_pos_to_usd_matrices,
    )

    # 90 deg rotation around +Z: (1, 0, 0) -> (0, 1, 0) under USD row-vector p_world = p_local @ M
    s45 = math.sin(math.pi / 4.0)
    c45 = math.cos(math.pi / 4.0)
    tfs = np.array(
        [
            [1.5, -2.0, 0.75, 0.0, 0.0, s45, c45],
            [float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    mats = quat_pos_to_usd_matrices(tfs)
    assert mats.shape == (2, 4, 4)
    p_local = np.array([1.0, 0.0, 0.0, 1.0])
    p_world = p_local @ mats[0]
    np.testing.assert_allclose(p_world[:3], [1.5, -1.0, 0.75], atol=1e-12)
    # Non-finite row safely falls back to identity
    np.testing.assert_allclose(mats[1], np.eye(4), atol=1e-12)

    # Scale-shear preservation: non-uniform scale (0.04, 0.04, 0.04) * rotated pose
    m_scaled = np.diag([0.04, 0.04, 0.04, 1.0]) @ mats[0]
    ss = extract_scale_shear(m_scaled)
    np.testing.assert_allclose(ss[:3, :3], np.diag([0.04, 0.04, 0.04]), atol=1e-12)
    # Reapplying ss to a new rigid pose preserves exact scale and translation
    m_reapplied = ss @ mats[0]
    np.testing.assert_allclose(m_reapplied, m_scaled, atol=1e-12)


def test_ovrtx_wrapper_usda_and_asset_root_resolution(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    from fasim.replicator.sdg.cinema_ovrtx_backend import (
        _build_render_product_usda,
        _resolve_asset_root,
        build_wrapper_usda,
    )
    from fasim.replicator.sdg.cinema_renderer import _parse_args

    # Test asset root resolution precedence: FASIM_OVRTX_ASSET_ROOT > ISAACSIM_ASSET_ROOT > profile
    monkeypatch.delenv("FASIM_OVRTX_ASSET_ROOT", raising=False)
    monkeypatch.delenv("ISAACSIM_ASSET_ROOT", raising=False)
    monkeypatch.delenv("ISAAC_PATH", raising=False)
    monkeypatch.delenv("ISAACSIM_DIR", raising=False)
    monkeypatch.setenv("ISAACSIM_ASSET_REGION_PROFILE", "china")
    assert _resolve_asset_root() == "https://assets.simready.cn/Assets/Isaac/6.2"

    monkeypatch.setenv("ISAACSIM_ASSET_REGION_PROFILE", "us")
    assert "omniverse-content-production" in _resolve_asset_root()

    monkeypatch.setenv("FASIM_OVRTX_ASSET_ROOT", "/mnt/local_assets/")
    assert _resolve_asset_root() == "/mnt/local_assets"

    # Test extension.toml parsing (CDN URL + Assets suffix)
    monkeypatch.delenv("FASIM_OVRTX_ASSET_ROOT", raising=False)
    monkeypatch.setenv("ISAACSIM_ASSET_REGION_PROFILE", "china")
    fake_ext = tmp_path / "exts" / "isaacsim.storage.native" / "config"
    fake_ext.mkdir(parents=True)
    (fake_ext / "extension.toml").write_text(
        '[settings]\n'
        'exts."isaacsim.storage.native".asset_region_profiles.china.cdn_url = "https://cdn.example.cn/"\n'
        'exts."isaacsim.storage.native".asset_region_profiles.china.asset_root = "https://oss.example.cn/Assets/Isaac/6.2"\n',
        encoding="utf-8",
    )
    assert _resolve_asset_root(isaac_dir=tmp_path) == "https://cdn.example.cn/Assets/Isaac/6.2"

    # Test wrapper USDA generation with nested variants + payload + camera + render products
    scene_file = tmp_path / "task1.usda"
    scene_file.write_text("#usda 1.0\n", encoding="utf-8")
    main_prod = _build_render_product_usda(
        "Main",
        camera_prim="/World/_CinemaCam",
        width=2560,
        height=1440,
        rendermode="PathTracing",
        pt_total_spp=12,
        pt_spp_per_iter=12,
        max_bounces=6,
        denoiser_blend=0.0,
        indirect_diffuse=True,
        aa_op=4,
        dlss_mode=3,
        tonemap_name="aces",
        post_active=True,
        dof_post_enabled=True,
        bloom_active=False,
        bloom_scale=0.0025,
        bloom_cutoff=12.0,
    )
    usda = build_wrapper_usda(
        scene_file,
        meters_per_unit=1.0,
        up_axis="Z",
        prim_variants={"/World/scene": {"background": "warehouse"}},
        prim_payloads={
            "/World/scene/warehouse_with_forklifts": "https://assets.simready.cn/Assets/Isaac/6.2/Isaac/Environments/Simple_Warehouse/warehouse_with_forklifts.usd"
        },
        camera_prim="/World/_CinemaCam",
        camera_params={
            "horizontal_aperture": 36.0,
            "focal_length": 24.0,
            "clipping_range": (0.05, 1000.0),
            "focus_distance": 2.0,
            "f_stop_usd": 560.0,
        },
        render_products_usda=[main_prod],
    )
    assert f"@{scene_file.resolve().as_posix()}@" in usda
    assert 'string background = "warehouse"' in usda
    assert "prepend payload = @https://assets.simready.cn/Assets/Isaac/6.2/Isaac/Environments/Simple_Warehouse/warehouse_with_forklifts.usd@" in usda
    assert 'def Camera "_CinemaCam"' in usda
    assert 'def Scope "_CinemaRender"' in usda
    assert "uint omni:rtx:pt:samplesPerPixel = 12" in usda
    assert "int omni:rtx:pt:samplesPerIteration = 12" in usda
    assert "bool omni:rtx:post:dof:enabled = 0" in usda  # raytraced DoF in PT, post DoF off
    assert "bool omni:rtx:post:lensFlares:enabled = 0" in usda  # PT bloom guard

    # CLI argument parsing for --backend ovrtx / --gpu / --cache-root
    ns = _parse_args(["/tmp/take", "--backend", "ovrtx", "--gpu", "1", "--cache-root", "/tmp/cache"])
    assert ns.backend == "ovrtx"
    assert ns.gpu == "1"
    assert ns.cache_root == "/tmp/cache"


def test_usd_camera_lens_scale_avoids_thin_lens_singularity() -> None:
    from fasim.replicator.sdg.cinema_director import usd_camera_lens_scale

    # Standard cm stage (mpu=0.01): 1 USD lens unit = 1 mm -> scale = 1.0
    assert usd_camera_lens_scale(0.01) == pytest.approx(1.0)
    # Meter stage (mpu=1.0): 1 USD lens unit = 100 mm -> scale = 0.01
    s_m = usd_camera_lens_scale(1.0)
    assert s_m == pytest.approx(0.01)
    # FOV ratio focalLength/horizontalAperture is invariant
    assert (24.0 * s_m) / (36.0 * s_m) == pytest.approx(24.0 / 36.0)
    # Physical focal length in meters is 0.024 m (24 mm), never 2.4 m (which caused s_o == f blowup)
    physical_f_m = (24.0 * s_m) * (0.1 * 1.0)
    assert physical_f_m == pytest.approx(0.024)






