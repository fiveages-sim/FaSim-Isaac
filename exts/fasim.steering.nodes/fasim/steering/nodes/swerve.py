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


def _pick_steer_and_wheel_speed(raw_angle, speed, ref_angle, flip_hysteresis=0.0):
    a = _wrap_to_pi(raw_angle)
    va = speed
    b = _wrap_to_pi(raw_angle + np.pi)
    vb = -speed
    da = abs(_angle_diff(a, ref_angle))
    db = abs(_angle_diff(b, ref_angle))
    if db < da - flip_hysteresis:
        return b, vb
    return a, va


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
        self.has_prev_steer = False
        self.last_msg_count = -1
        self.since_msg = 0.0
        self.held_vx = 0.0
        self.held_vy = 0.0
        self.held_omega = 0.0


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
):
    """Return steer positions, wheel velocities, steer joint names, wheel joint names."""
    wheels, steer_names, wheel_names = _custom_geometry(wheel_xy, steer_joints, wheel_joints)
    if hold_steer_on_stop:
        pos_cmd, vel_cmd = _compute_hold_steer(
            memory, vx, vy, omega_cmd, linear_gain, angular_gain, flip_vel_scale, dt, msg_count,
            wheels, steer_slew, command_timeout, linear_deadband, angular_deadband,
            align_full, align_zero, flip_hysteresis,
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
    align_full, align_zero, flip_hysteresis,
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

    if np.linalg.norm([vx, vy]) < float(linear_deadband) and abs(omega_cmd) < float(angular_deadband):
        vx = 0.0
        vy = 0.0
        omega_cmd = 0.0

    omega = omega_cmd * float(angular_gain)
    pos_cmd = np.zeros(4)
    vel_cmd = np.zeros(4)
    stopped = abs(vx) < _SPEED_EPS and abs(vy) < _SPEED_EPS and abs(omega_cmd) < _SPEED_EPS

    for i in range(4):
        x_i, y_i = wheels[i]
        vx_total = vx - omega * y_i
        vy_total = vy + omega * x_i
        angle = np.arctan2(vy_total, vx_total)
        speed = np.linalg.norm([vx_total, vy_total])
        if stopped or speed < _SPEED_EPS:
            pos_cmd[i] = memory.steer_actual[i] if memory.has_prev_steer else 0.0
            vel_cmd[i] = 0.0
        else:
            ref = memory.steer_actual[i] if memory.has_prev_steer else 0.0
            pos_cmd[i], vel_cmd[i] = _pick_steer_and_wheel_speed(
                angle, speed, ref, flip_hysteresis=float(flip_hysteresis)
            )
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

    ik_vel = vel_cmd.copy()
    slew = float(slew_rad_s)
    max_step = np.pi if slew <= 0.0 else slew * dt
    aligns = np.ones(4)
    for i in range(4):
        err = _angle_diff(pos_cmd[i], memory.steer_actual[i])
        memory.steer_actual[i] = _wrap_to_pi(memory.steer_actual[i] + np.clip(err, -max_step, max_step))
        aligns[i] = _align_scale(
            _angle_diff(pos_cmd[i], memory.steer_actual[i]), float(align_full), float(align_zero)
        )
    if stopped:
        vel_cmd[:] = 0.0
    else:
        vel_cmd *= float(np.min(aligns))
        vel_cmd[:] *= float(linear_gain)

    memory.prev_vel_unscaled = ik_vel
    memory.prev_pos_cmd = pos_cmd.copy()
    memory.has_prev_steer = True
    return memory.steer_actual.copy(), vel_cmd
