"""Unit tests for 4-wheel swerve inverse kinematics (fasim.steering.nodes.swerve)."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import numpy as np


_SWERVE_PATH = (
    Path(__file__).resolve().parents[1]
    / "exts"
    / "fasim.steering.nodes"
    / "fasim"
    / "steering"
    / "nodes"
    / "swerve.py"
)
_SPEC = importlib.util.spec_from_file_location("fasim_swerve", _SWERVE_PATH)
assert _SPEC is not None and _SPEC.loader is not None
sw = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(sw)

_S2_XY = [0.23072, 0.21738, -0.22928, 0.21738, -0.23072, -0.21738, 0.22928, -0.21738]
_STEER = ["fl_steer_joint", "rl_steer_joint", "rr_steer_joint", "fr_steer_joint"]
_WHEEL = ["fl_wheel_joint", "rl_wheel_joint", "rr_wheel_joint", "fr_wheel_joint"]


def test_wall_flip_no_chatter_deadlock() -> None:
    """Crossing ±max_steer_angle with noisy MPPI cmd_vel must unwind once cleanly, never chatter."""
    mem = sw.SwerveMemory()
    dt = 1.0 / 60.0
    zero_vel_ticks = 0
    reversals = 0
    prev_deg = None
    prev_dir = 0
    for k in range(420):
        t = k * dt
        if t < 2.5:
            ang = np.radians(60.0 * t)
        else:
            ang = np.radians(150.0 + 1.5 * np.sin(2.0 * np.pi * 3.0 * (t - 2.5)))
        vx = 0.15 * np.cos(ang)
        vy = 0.15 * np.sin(ang)
        pos, vel, _, _ = sw.compute_swerve(
            mem,
            vx,
            vy,
            0.0,
            linear_gain=14.28,
            angular_gain=1.04,
            flip_vel_scale=0.35,
            dt=dt,
            msg_count=k,
            wheel_xy=_S2_XY,
            steer_joints=_STEER,
            wheel_joints=_WHEEL,
            steer_slew=7.5,
            hold_steer_on_stop=True,
            command_timeout=0.25,
            linear_deadband=0.008,
            angular_deadband=0.015,
            align_full=0.3491,
            align_zero=1.2217,
            flip_hysteresis=0.5236,
            max_steer_angle=2.618,
            cmd_tau=0.06,
            linear_accel=2.5,
            angular_accel=4.0,
            wheel_accel=0.0,
        )
        fr_deg = float(np.degrees(pos[3]))
        if t >= 2.5:
            if abs(float(vel[3])) < 0.05:
                zero_vel_ticks += 1
            if prev_deg is not None and abs(fr_deg - prev_deg) > 1.0:
                cur_dir = 1 if fr_deg > prev_deg else -1
                if prev_dir != 0 and cur_dir != prev_dir:
                    reversals += 1
                prev_dir = cur_dir
            prev_deg = fr_deg

    # One clean unwind takes ~0.35s (~21 ticks); previously 126/276 ticks were dead-stopped with 27 reversals.
    assert zero_vel_ticks < 30, f"Too many dead-stopped ticks during wall unwind: {zero_vel_ticks}"
    assert reversals <= 1, f"Wall chattering reversals detected: {reversals}"
    assert abs(float(np.degrees(pos[3])) - (-30.0)) < 5.0


def test_icr_on_wheel_does_not_stall_chassis() -> None:
    """When the ICR passes directly over one wheel pod, that near-zero wheel must not freeze the other 3."""
    mem = sw.SwerveMemory()
    dt = 1.0 / 60.0
    # Warm up steady turn
    for k in range(60):
        sw.compute_swerve(
            mem,
            0.20,
            0.0,
            0.40,
            linear_gain=14.28,
            angular_gain=1.0,
            flip_vel_scale=0.35,
            dt=dt,
            msg_count=k,
            wheel_xy=_S2_XY,
            steer_joints=_STEER,
            wheel_joints=_WHEEL,
            steer_slew=7.5,
            hold_steer_on_stop=True,
            command_timeout=0.25,
            linear_deadband=0.008,
            angular_deadband=0.015,
            align_full=0.3491,
            align_zero=1.2217,
            flip_hysteresis=0.5236,
            max_steer_angle=2.618,
            cmd_tau=0.0,
            linear_accel=0.0,
            angular_accel=0.0,
        )
    # Place ICR right on top of fl wheel (x=0.23072, y=0.21738):
    # vx - w*y_fl ≈ 0, vy + w*x_fl ≈ 0 with tiny 1 mm/s opposite noise
    w = 1.0
    vx = w * 0.21738 - 0.001
    vy = -w * 0.23072 + 0.001
    _, vel, _, _ = sw.compute_swerve(
        mem,
        vx,
        vy,
        w,
        linear_gain=14.28,
        angular_gain=1.0,
        flip_vel_scale=0.35,
        dt=dt,
        msg_count=61,
        wheel_xy=_S2_XY,
        steer_joints=_STEER,
        wheel_joints=_WHEEL,
        steer_slew=7.5,
        hold_steer_on_stop=True,
        command_timeout=0.25,
        linear_deadband=0.008,
        angular_deadband=0.015,
        align_full=0.3491,
        align_zero=1.2217,
        flip_hysteresis=0.5236,
        max_steer_angle=2.618,
        cmd_tau=0.0,
        linear_accel=0.0,
        angular_accel=0.0,
    )
    assert abs(float(vel[0])) < 1e-6  # fl is at ICR, held at 0
    # Other wheels must keep rolling, not frozen by fl's noisy atan2
    assert float(np.max(np.abs(vel[1:]))) > 2.0
