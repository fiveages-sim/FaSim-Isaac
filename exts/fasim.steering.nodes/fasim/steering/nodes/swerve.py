"""4-wheel steer inverse kinematics.

Wheel centers, joint names, slew, and stop behavior all come from the node
inputs. Nothing in this module is a chassis preset.

State stays on the instance. A ScriptNode kept the same values in module globals,
which is what made Isaac disable every OmniGraph until the user opted in.
"""

from __future__ import annotations

import numpy as np

_SPEED_EPS = 1e-6


def _wrap_to_pi(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def _angle_diff(target, reference):
    return _wrap_to_pi(target - reference)


def _pick_steer_and_wheel_speed(
    raw_angle, speed, ref_angle, flip_hysteresis=0.0, prev_sign=0.0, max_abs=0.0
):
    a = _wrap_to_pi(raw_angle)
    va = speed
    b = _wrap_to_pi(raw_angle + np.pi)
    vb = -speed

    if max_abs > 0.0:
        da = abs(a - ref_angle)
        db = abs(b - ref_angle)
        candidates = []
        if abs(a) <= max_abs + 1e-9:
            candidates.append((a, va, da, 1.0))
        if abs(b) <= max_abs + 1e-9:
            candidates.append((b, vb, db, -1.0))
        if not candidates:
            return (a, va) if abs(a) <= abs(b) else (b, vb)
        if len(candidates) == 1:
            return candidates[0][0], candidates[0][1]
        cand_a, cand_b = candidates[0], candidates[1]
    else:
        da = abs(_angle_diff(a, ref_angle))
        db = abs(_angle_diff(b, ref_angle))
        cand_a = (a, va, da, 1.0)
        cand_b = (b, vb, db, -1.0)

    if prev_sign != 0.0 and flip_hysteresis > 0.0:
        keep, switch = (cand_a, cand_b) if prev_sign > 0.0 else (cand_b, cand_a)
        if switch[2] < keep[2] - flip_hysteresis:
            return switch[0], switch[1]
        return keep[0], keep[1]

    if cand_b[2] < cand_a[2]:
        return cand_b[0], cand_b[1]
    return cand_a[0], cand_a[1]


def _align_scale(err, full, zero):
    if zero <= full:
        return 1.0
    amount = abs(err)
    if amount <= full:
        return 1.0
    if amount >= zero:
        return 0.0
    return (zero - amount) / (zero - full)


class SwerveMemory:
    def __init__(self):
        self.reset()

    def reset(self):
        self.prev_pos_cmd = np.zeros(4)
        self.prev_vel_unscaled = np.zeros(4)
        self.steer_actual = np.zeros(4)
        self.unwind_active = np.zeros(4, dtype=bool)
        self.has_prev_steer = False
        self.was_stopped = True
        self.last_msg_count = -1
        self.since_msg = 0.0
        self.held_vx = 0.0
        self.held_vy = 0.0
        self.held_omega = 0.0
        self.cmd_filt = np.zeros(3)
        self.cmd_slew = np.zeros(3)
        self.prev_wheel_cmd = np.zeros(4)


def _custom_geometry(wheel_xy, steer_joints, wheel_joints):
    xy = np.asarray([] if wheel_xy is None else wheel_xy, dtype=float).reshape(-1)
    steer = tuple("" if name is None else str(name) for name in (steer_joints or []))
    wheels = tuple("" if name is None else str(name) for name in (wheel_joints or []))
    steer = tuple(name for name in steer if name)
    wheels = tuple(name for name in wheels if name)
    if xy.size != 8 or len(steer) != 4 or len(wheels) != 4:
        raise ValueError(
            "swerve geometry needs wheelXY (8 numbers, x y for fl rl rr fr), "
            f"4 steer joint names and 4 wheel joint names; got {xy.size} numbers, "
            f"{len(steer)} steer names, {len(wheels)} wheel names"
        )
    return xy.reshape(4, 2), steer, wheels


def compute_swerve(
    memory: SwerveMemory,
    vx: float,
    vy: float,
    omega_cmd: float,
    linear_gain: float,
    angular_gain: float,
    flip_vel_scale: float,
    dt: float = 0.0,
    msg_count: int = 0,
    wheel_xy=None,
    steer_joints=None,
    wheel_joints=None,
    steer_slew: float = 0.0,
    hold_steer_on_stop: bool = True,
    command_timeout: float = 0.0,
    linear_deadband: float = 0.0,
    angular_deadband: float = 0.0,
    align_full: float = 0.0,
    align_zero: float = 0.0,
    flip_hysteresis: float = 0.0,
    max_steer_angle: float = 0.0,
    cmd_tau: float = 0.0,
    linear_accel: float = 0.0,
    angular_accel: float = 0.0,
    wheel_accel: float = 0.0,
):
    """Return steer positions, wheel velocities, steer joint names, wheel joint names."""
    wheels, steer_names, wheel_names = _custom_geometry(wheel_xy, steer_joints, wheel_joints)
    if hold_steer_on_stop:
        pos_cmd, vel_cmd = _compute_hold_steer(
            memory, vx, vy, omega_cmd, linear_gain, angular_gain, flip_vel_scale, dt, msg_count,
            wheels, steer_slew, command_timeout, linear_deadband, angular_deadband,
            align_full, align_zero, flip_hysteresis, max_steer_angle, cmd_tau,
            linear_accel, angular_accel, wheel_accel,
        )
    else:
        pos_cmd, vel_cmd = _compute_snap_steer(
            memory, vx, vy, omega_cmd, linear_gain, angular_gain, flip_vel_scale, wheels
        )
    return pos_cmd, vel_cmd, steer_names, wheel_names


def _compute_snap_steer(memory, vx, vy, omega_cmd, linear_gain, angular_gain, flip_vel_scale, wheels):
    flip_vel_scale = max(0.0, min(1.0, float(flip_vel_scale)))
    pos_cmd = np.zeros(4)
    vel_cmd = np.zeros(4)
    omega = float(omega_cmd) * float(angular_gain)
    vx = float(vx)
    vy = float(vy)

    for i in range(4):
        x_i, y_i = wheels[i]
        vx_total = vx + (-omega * y_i)
        vy_total = vy + (omega * x_i)
        angle = np.arctan2(vy_total, vx_total)
        speed = np.linalg.norm([vx_total, vy_total])
        if speed < _SPEED_EPS:
            pos_cmd[i] = memory.prev_pos_cmd[i] if memory.has_prev_steer else 0.0
            vel_cmd[i] = 0.0
        else:
            ref = memory.prev_pos_cmd[i] if memory.has_prev_steer else 0.0
            pos_cmd[i], vel_cmd[i] = _pick_steer_and_wheel_speed(angle, speed, ref)
            if memory.has_prev_steer:
                previous = memory.prev_vel_unscaled[i]
                current = vel_cmd[i]
                if (
                    abs(previous) > _SPEED_EPS
                    and abs(current) > _SPEED_EPS
                    and previous * current < 0
                    and flip_vel_scale < 1.0
                ):
                    vel_cmd[i] *= flip_vel_scale

    vel_cmd[:] *= float(linear_gain)
    if np.linalg.norm([vx, vy]) < 0.0001 and abs(float(omega_cmd)) < 0.0001:
        pos_cmd[:] = 0
        vel_cmd[:] = 0

    inv_gain = 1.0 / float(linear_gain) if float(linear_gain) != 0.0 else 0.0
    memory.prev_vel_unscaled = vel_cmd * inv_gain
    memory.prev_pos_cmd = pos_cmd.copy()
    memory.has_prev_steer = True
    return pos_cmd, vel_cmd


def _compute_hold_steer(
    memory, vx_in, vy_in, omega_in, linear_gain, angular_gain, flip_vel_scale, dt, msg_count,
    wheels, slew_rad_s, command_timeout, linear_deadband, angular_deadband,
    align_full, align_zero, flip_hysteresis, max_steer_angle, cmd_tau,
    linear_accel, angular_accel, wheel_accel,
):
    flip_vel_scale = max(0.0, min(1.0, float(flip_vel_scale)))
    dt = float(dt or 0.0)
    if dt <= 1e-6 or dt > 0.1:
        dt = 1.0 / 60.0
    msg_count = int(msg_count or 0)
    vx_in = float(vx_in)
    vy_in = float(vy_in)
    omega_in = float(omega_in)

    if msg_count != memory.last_msg_count:
        memory.last_msg_count = msg_count
        memory.since_msg = 0.0
        memory.held_vx = vx_in
        memory.held_vy = vy_in
        memory.held_omega = omega_in
    else:
        memory.since_msg += dt

    timeout = float(command_timeout)
    if timeout > 0.0 and (memory.last_msg_count < 0 or memory.since_msg > timeout):
        vx = 0.0
        vy = 0.0
        omega_cmd = 0.0
    else:
        vx = memory.held_vx
        vy = memory.held_vy
        omega_cmd = memory.held_omega

    cmd = np.array([vx, vy, omega_cmd], dtype=float)
    tau = float(cmd_tau)
    if tau > 0.0:
        memory.cmd_filt += (1.0 - np.exp(-dt / tau)) * (cmd - memory.cmd_filt)
    else:
        memory.cmd_filt[:] = cmd
    if float(linear_accel) > 0.0:
        lin_step = float(linear_accel) * dt
        memory.cmd_slew[:2] += np.clip(memory.cmd_filt[:2] - memory.cmd_slew[:2], -lin_step, lin_step)
    else:
        memory.cmd_slew[:2] = memory.cmd_filt[:2]
    if float(angular_accel) > 0.0:
        ang_step = float(angular_accel) * dt
        memory.cmd_slew[2] += np.clip(memory.cmd_filt[2] - memory.cmd_slew[2], -ang_step, ang_step)
    else:
        memory.cmd_slew[2] = memory.cmd_filt[2]
    vx, vy, omega_cmd = float(memory.cmd_slew[0]), float(memory.cmd_slew[1]), float(memory.cmd_slew[2])

    if np.linalg.norm([vx, vy]) < float(linear_deadband) and abs(omega_cmd) < float(angular_deadband):
        vx = 0.0
        vy = 0.0
        omega_cmd = 0.0

    omega = omega_cmd * float(angular_gain)
    pos_cmd = np.zeros(4)
    vel_cmd = np.zeros(4)
    stopped = abs(vx) < _SPEED_EPS and abs(vy) < _SPEED_EPS and abs(omega_cmd) < _SPEED_EPS
    max_abs = float(max_steer_angle)
    # Per-wheel near-zero speed deadzone prevents an ICR-on-wheel singularity
    # (ill-conditioned atan2 on 1-2 mm/s noise) from triggering a 180° flip that
    # freezes all four wheels via min(aligns).
    wheel_speed_eps = max(_SPEED_EPS, float(linear_deadband))
    wheel_speeds = np.zeros(4)
    wheel_angles = np.zeros(4)
    for i in range(4):
        x_i, y_i = wheels[i]
        vx_total = vx - omega * y_i
        vy_total = vy + omega * x_i
        wheel_angles[i] = np.arctan2(vy_total, vx_total)
        wheel_speeds[i] = np.linalg.norm([vx_total, vy_total])
    max_wheel_speed = float(np.max(wheel_speeds))
    # A wheel whose speed is negligible relative to the chassis motion (ICR near
    # that wheel pod) holds its steer rather than stalling the entire base.
    icr_hold_eps = max(wheel_speed_eps, 0.08 * max_wheel_speed)

    active_wheel = np.zeros(4, dtype=bool)
    starting_from_stop = memory.was_stopped and not stopped
    for i in range(4):
        angle = float(wheel_angles[i])
        speed = float(wheel_speeds[i])
        if stopped or speed < icr_hold_eps:
            pos_cmd[i] = memory.steer_actual[i] if memory.has_prev_steer else 0.0
            vel_cmd[i] = 0.0
            memory.unwind_active[i] = False
        else:
            active_wheel[i] = True
            # While a wheel is actively unwinding from a ±max_abs wall flip, compare
            # against the committed destination branch (prev_pos_cmd) rather than
            # the in-transit steer_actual so 1-2 deg cmd_vel noise near ±max_abs
            # cannot abort the flip and trap the chassis in a chattering deadlock.
            # When starting from rest with a wheel left parked outside ±90 deg,
            # re-center toward 0 so the next turn starts with >=60 deg margin to ±max_abs.
            if (
                max_abs > 0.0
                and starting_from_stop
                and memory.has_prev_steer
                and abs(memory.steer_actual[i]) > 0.5 * np.pi
            ):
                ref = 0.0
                prev_sign = 0.0
            elif memory.has_prev_steer and memory.unwind_active[i]:
                ref = memory.prev_pos_cmd[i]
                prev_sign = float(np.sign(memory.prev_vel_unscaled[i]))
            elif memory.has_prev_steer:
                ref = memory.steer_actual[i]
                prev_sign = float(np.sign(memory.prev_vel_unscaled[i]))
            else:
                ref = 0.0
                prev_sign = 0.0
            pos_cmd[i], vel_cmd[i] = _pick_steer_and_wheel_speed(
                angle, speed, ref,
                flip_hysteresis=float(flip_hysteresis),
                prev_sign=prev_sign,
                max_abs=max_abs,
            )
            if max_abs > 0.0 and memory.has_prev_steer:
                jump = abs(pos_cmd[i] - memory.steer_actual[i])
                if jump > 0.5 * np.pi:
                    memory.unwind_active[i] = True
                elif memory.unwind_active[i] and jump <= max(float(align_full), 0.25):
                    memory.unwind_active[i] = False
            else:
                memory.unwind_active[i] = False
            if memory.has_prev_steer:
                previous = memory.prev_vel_unscaled[i]
                current = vel_cmd[i]
                if (
                    abs(previous) > _SPEED_EPS
                    and abs(current) > _SPEED_EPS
                    and previous * current < 0
                    and flip_vel_scale < 1.0
                ):
                    vel_cmd[i] *= flip_vel_scale

    # Coordinated group-wall unwind: when any wheel is already forced to unwind
    # across ±max_abs (temporarily slowing the chassis), proactively unwind any
    # sibling wheel sitting outside ±90 deg (whose mirrored branch is substantially
    # closer to 0) on the same tick so all outer-branch wheels pivot together in
    # parallel instead of staggering sequential dead-stops 1-2 s apart.
    if max_abs > 0.0 and memory.has_prev_steer and np.any(memory.unwind_active):
        sync_thresh = min(max(0.0, max_abs - 0.45), 0.5 * np.pi)
        for i in range(4):
            if not active_wheel[i] or memory.unwind_active[i]:
                continue
            if abs(pos_cmd[i]) > sync_thresh and abs(memory.steer_actual[i]) > sync_thresh:
                alt = _wrap_to_pi(pos_cmd[i] + np.pi)
                if abs(alt) <= max_abs + 1e-9 and abs(alt) < abs(pos_cmd[i]) - 0.25:
                    pos_cmd[i] = alt
                    vel_cmd[i] = -vel_cmd[i]
                    memory.unwind_active[i] = True

    ik_vel = vel_cmd.copy()
    slew = float(slew_rad_s)
    max_step = np.pi if slew <= 0.0 else slew * dt
    aligns = np.ones(4)
    for i in range(4):
        if max_abs > 0.0:
            err = pos_cmd[i] - memory.steer_actual[i]
            memory.steer_actual[i] = float(
                np.clip(memory.steer_actual[i] + np.clip(err, -max_step, max_step), -max_abs, max_abs)
            )
            align_err = pos_cmd[i] - memory.steer_actual[i]
            if memory.unwind_active[i] and abs(align_err) <= max(float(align_full), 0.25):
                memory.unwind_active[i] = False
        else:
            err = _angle_diff(pos_cmd[i], memory.steer_actual[i])
            memory.steer_actual[i] = _wrap_to_pi(memory.steer_actual[i] + np.clip(err, -max_step, max_step))
            align_err = _angle_diff(pos_cmd[i], memory.steer_actual[i])
        aligns[i] = _align_scale(align_err, float(align_full), float(align_zero)) if active_wheel[i] else 1.0
    if stopped:
        vel_cmd[:] = 0.0
    else:
        vel_cmd *= float(np.min(aligns))
        vel_cmd[:] *= float(linear_gain)

    if float(wheel_accel) > 0.0:
        max_dv = float(wheel_accel) * dt
        vel_cmd = memory.prev_wheel_cmd + np.clip(vel_cmd - memory.prev_wheel_cmd, -max_dv, max_dv)
    memory.prev_wheel_cmd = vel_cmd.copy()

    memory.prev_vel_unscaled = ik_vel
    memory.prev_pos_cmd = pos_cmd.copy()
    memory.has_prev_steer = True
    memory.was_stopped = stopped
    return memory.steer_actual.copy(), vel_cmd
