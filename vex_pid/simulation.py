"""
VEX PID Demo — physics + control simulation.

SimStep holds one physics timestep of state.
build_steps runs the full simulation and returns a list of SimStep.
"""

import math
from typing import NamedTuple

from .constants import (
    DT_PHYS, SIM_TIMEOUT, WHEEL_CIRC, WHEEL_BASE_IN,
    FWD_DRIFT_RATE, TRN_RESIST_K,
    max_fwd_ips, max_trn_dps,
    clamp, quantize_dist, quantize_angle,
)
from .pid_controller import PIDController


class SimStep(NamedTuple):
    rx: float; ry: float; rh: float          # actual position/heading
    ix: float; iy: float; ih: float          # ideal position/heading
    left_rpm: float; right_rpm: float        # per-wheel RPM
    bp_p: float; bp_i: float; bp_d: float   # BasePower PID P/I/D terms
    hdg_p: float; hdg_i: float; hdg_d: float  # HeadingCorrection PID P/I/D terms


def build_steps(
    cmds,
    fl: float, fr: float,
    kp_base: float, ki_base: float, kd_base: float,
    kp_hdg: float, ki_hdg: float, kd_hdg: float,
    hdg_ratio: float,
    pid_hz: float, motor_rpm: float,
    pos_tol: float, hdg_tol: float,
    open_loop: bool,
    init_x: float, init_y: float, init_h: float,
) -> list:
    """
    Physics + control simulation.  Returns list[SimStep].

    Motor model
    -----------
    At motor_rpm RPM (VEX Blue: 0-600) on 3" omni wheels:
      linear speed  = rpm/60 x pi x 3         [in/s]
      turning speed = linear x 360/(pi x WHEEL_BASE)  [deg/s]

    Open-loop motor control
    -----------------------
    Forward X"  : motor spins X/WHEEL_CIRC revolutions at full RPM.
                  No sensor reads; friction drift accumulates uncorrected.
    Turn Y deg  : each drive wheel spins pi x WHEEL_BASE x |Y|/360 / WHEEL_CIRC
                  revolutions in opposite directions.

    PID motor control  (closed-loop)
    ---------------------------------
    Every 1/pid_hz seconds the controller reads the quantized encoder,
    computes PID(error), and sends a new speed command to the motor.
    Between updates the motor holds its last commanded speed.

    Arrival tolerance
    -----------------
    Forward: done when |fwd_error| < pos_tol AND |hdg_error| < hdg_tol
             AND |ideal_error| < pos_tol  (after 0.3 s).
    Turn:    done when |ang_error| < hdg_tol AND |ideal_ang_error| < hdg_tol
             (after 0.1 s).
    """
    dt     = DT_PHYS
    dt_pid = 1.0 / pid_hz

    fwd_speed = max_fwd_ips(motor_rpm)   # in/s at full power
    trn_speed = max_trn_dps(motor_rpm)   # deg/s at full power

    rx, ry, rh = init_x, init_y, init_h
    ix, iy, ih = init_x, init_y, init_h

    fwd_drift_per_in = FWD_DRIFT_RATE * (fr - fl)
    avg_friction     = (fl + fr) / 2.0

    steps: list = []

    for cmd, target in cmds:
        sign = 1.0 if target >= 0 else -1.0

        # ── OPEN LOOP ──────────────────────────────────────────────────────────
        if open_loop:
            if motor_rpm <= 0:
                continue  # motor off → no movement

            if cmd == "Forward":
                revolutions = abs(target) / WHEEL_CIRC
                time_needed = revolutions / (motor_rpm / 60.0)
                t = 0.0
                while t < time_needed:
                    d_a = sign * fwd_speed * dt
                    rh += fwd_drift_per_in * d_a
                    rx += d_a * math.sin(math.radians(rh))
                    ry += d_a * math.cos(math.radians(rh))

                    d_i = sign * fwd_speed * dt
                    ix += d_i * math.sin(math.radians(ih))
                    iy += d_i * math.cos(math.radians(ih))

                    t += dt
                    steps.append(SimStep(
                        rx=rx, ry=ry, rh=rh,
                        ix=ix, iy=iy, ih=ih,
                        left_rpm=sign * motor_rpm,
                        right_rpm=sign * motor_rpm,
                        bp_p=0.0, bp_i=0.0, bp_d=0.0,
                        hdg_p=0.0, hdg_i=0.0, hdg_d=0.0,
                    ))

            elif cmd == "Turn":
                arc         = math.pi * WHEEL_BASE_IN * abs(target) / 360.0
                revolutions = arc / WHEEL_CIRC
                time_needed = revolutions / (motor_rpm / 60.0)
                t = 0.0
                while t < time_needed:
                    raw_trn = sign * trn_speed * dt
                    rh += raw_trn * (1.0 - TRN_RESIST_K * avg_friction)
                    ih += raw_trn   # ideal: no friction resistance

                    t += dt
                    steps.append(SimStep(
                        rx=rx, ry=ry, rh=rh,
                        ix=ix, iy=iy, ih=ih,
                        left_rpm=sign * motor_rpm,
                        right_rpm=-sign * motor_rpm,
                        bp_p=0.0, bp_i=0.0, bp_d=0.0,
                        hdg_p=0.0, hdg_i=0.0, hdg_d=0.0,
                    ))

            continue  # next command

        # ── PID CLOSED LOOP ────────────────────────────────────────────────────
        if cmd == "Forward":
            pid_base = PIDController()   # BasePower PID
            pid_hdg  = PIDController()   # HeadingCorrection PID
            pid_i    = PIDController()   # ideal path (uses base coefficients)

            fwd_a = lat_a = fwd_i = 0.0
            htgt_a     = rh              # intended heading at command start
            motor_a    = motor_i = 0.0
            motor_left = motor_right = 0.0
            hdg_corr   = 0.0
            last_pid   = -dt_pid         # trigger immediate first tick
            t = 0.0

            while t < SIM_TIMEOUT:
                # Actual step: differential-drive kinematic model
                motor_avg = (motor_left + motor_right) / 2.0
                d_a  = motor_avg * fwd_speed * dt
                # Friction-induced heading drift (residual after PID correction)
                rh  += fwd_drift_per_in * d_a
                # Differential steering: left faster → CW (positive heading)
                rh  += (motor_left - motor_right) / 2.0 * trn_speed * dt
                rx  += d_a * math.sin(math.radians(rh))
                ry  += d_a * math.cos(math.radians(rh))
                dh   = rh - htgt_a
                fwd_a += d_a * math.cos(math.radians(dh))
                lat_a += d_a * math.sin(math.radians(dh))

                # Ideal step (no friction, single motor)
                d_i   = motor_i * fwd_speed * dt
                ix   += d_i * math.sin(math.radians(ih))
                iy   += d_i * math.cos(math.radians(ih))
                fwd_i += d_i

                # PID update at pid_hz
                if t - last_pid >= dt_pid - 1e-9:
                    pid_dt = max((t - last_pid) if last_pid >= 0 else dt_pid, dt)

                    # BasePower PID — controls average forward velocity
                    fwd_q_a = quantize_dist(fwd_a)
                    err_a   = target - fwd_q_a
                    base_power = clamp(
                        pid_base.update(err_a, pid_dt, kp_base, ki_base, kd_base),
                        -1.0, 1.0)

                    # HeadingCorrection PID — differential left/right split
                    hdg_err  = rh - htgt_a
                    hdg_corr = clamp(
                        pid_hdg.update(-hdg_err, pid_dt, kp_hdg, ki_hdg, kd_hdg),
                        -0.5, 0.5)
                    motor_left  = clamp(base_power + hdg_ratio * hdg_corr, -1.0, 1.0)
                    motor_right = clamp(base_power - hdg_ratio * hdg_corr, -1.0, 1.0)
                    motor_a = base_power  # for reference

                    fwd_q_i = quantize_dist(fwd_i)
                    err_i   = target - fwd_q_i
                    motor_i = clamp(
                        pid_i.update(err_i, pid_dt, kp_base, ki_base, kd_base),
                        -1.0, 1.0)

                    last_pid = t

                t += dt
                steps.append(SimStep(
                    rx=rx, ry=ry, rh=rh,
                    ix=ix, iy=iy, ih=ih,
                    left_rpm=motor_left * motor_rpm,
                    right_rpm=motor_right * motor_rpm,
                    bp_p=pid_base.last_p, bp_i=pid_base.last_i, bp_d=pid_base.last_d,
                    hdg_p=pid_hdg.last_p, hdg_i=pid_hdg.last_i, hdg_d=pid_hdg.last_d,
                ))

                if (t > 0.3
                        and abs(target - fwd_a) < pos_tol
                        and abs(rh - htgt_a) < hdg_tol
                        and abs(target - fwd_i) < pos_tol):
                    break

        elif cmd == "Turn":
            pid_base = PIDController()
            pid_i    = PIDController()
            ang_a = ang_i = 0.0
            motor_a = motor_i = 0.0
            last_pid = -dt_pid
            t = 0.0

            while t < SIM_TIMEOUT:
                raw_a  = motor_a * trn_speed * dt
                eff_a  = raw_a * (1.0 - TRN_RESIST_K * avg_friction)
                rh    += eff_a
                ang_a += eff_a

                raw_i  = motor_i * trn_speed * dt
                ih    += raw_i
                ang_i += raw_i

                if t - last_pid >= dt_pid - 1e-9:
                    pid_dt  = max((t - last_pid) if last_pid >= 0 else dt_pid, dt)

                    ang_q_a = quantize_angle(ang_a)
                    err_a   = target - ang_q_a
                    motor_a = clamp(
                        pid_base.update(err_a, pid_dt, kp_base, ki_base, kd_base),
                        -1.0, 1.0)

                    ang_q_i = quantize_angle(ang_i)
                    err_i   = target - ang_q_i
                    motor_i = clamp(
                        pid_i.update(err_i, pid_dt, kp_base, ki_base, kd_base),
                        -1.0, 1.0)

                    last_pid = t

                t += dt
                # For a CW turn (sign=+1): left wheel fwd, right wheel rev
                steps.append(SimStep(
                    rx=rx, ry=ry, rh=rh,
                    ix=ix, iy=iy, ih=ih,
                    left_rpm=sign * motor_a * motor_rpm,
                    right_rpm=-sign * motor_a * motor_rpm,
                    bp_p=pid_base.last_p, bp_i=pid_base.last_i, bp_d=pid_base.last_d,
                    hdg_p=0.0, hdg_i=0.0, hdg_d=0.0,
                ))

                if (t > 0.1
                        and abs(target - ang_a) < hdg_tol
                        and abs(target - ang_i) < hdg_tol):
                    break

    return steps
