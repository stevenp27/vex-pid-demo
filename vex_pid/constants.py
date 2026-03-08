"""
VEX PID Demo — constants and pure utility functions.
No classes, no tkinter imports.
"""

import math

# ─────────────────────────────────────────────────────────────────────────────
# Field / visual constants
# ─────────────────────────────────────────────────────────────────────────────
FIELD_IN   = 144          # 12 ft × 12 ft in inches
ROBOT_IN   = 18           # robot body size (18" max)
CANVAS_PX  = 576          # canvas pixels  (144 × 4)
SCALE      = CANVAS_PX / FIELD_IN
MAX_CMDS   = 10
ANIM_MS    = 14           # fixed animation timer interval (ms)
WHEEL_W_IN = 1.5
WHEEL_L_IN = 4.0

# ─────────────────────────────────────────────────────────────────────────────
# Physics / simulation constants
# ─────────────────────────────────────────────────────────────────────────────
PHYS_HZ       = 200               # physics substep rate (Hz)
DT_PHYS       = 1.0 / PHYS_HZ    # physics timestep (s)
SIM_TIMEOUT   = 30.0              # max simulated seconds per command

WHEEL_BASE_IN = 15.0              # effective center-to-center drive-wheel distance
WHEEL_CIRC    = math.pi * 3.0     # 3" omni wheel circumference ≈ 9.425 in

# VEX V5 Rotation Sensor
ENCODER_RES_DEG = 0.088           # degrees per count
DIST_PER_COUNT  = WHEEL_CIRC * ENCODER_RES_DEG / 360.0   # ≈ 0.00230 in/count

# Friction model
FWD_DRIFT_RATE = 0.5              # deg/in/unit-net-friction  (fr - fl)
TRN_RESIST_K   = 0.45             # fraction of turn speed lost per unit avg-friction

# PID
INTEG_LIMIT = 300.0               # integral anti-windup cap
SPEED_TOL   = 0.004               # motor output below this → consider settled


# ─────────────────────────────────────────────────────────────────────────────
# Speed helpers  (derived from motor RPM + wheel geometry)
# ─────────────────────────────────────────────────────────────────────────────

def max_fwd_ips(rpm: float) -> float:
    """Max linear speed (in/s) at given motor RPM on 3" wheel."""
    return max(rpm, 0.0) / 60.0 * WHEEL_CIRC


def max_trn_dps(rpm: float) -> float:
    """Max turn speed (deg/s) at given motor RPM.
    Each drive wheel travels arc = π × WHEEL_BASE × θ/360, so
    deg/s = linear_speed × 360 / (π × WHEEL_BASE).
    """
    if rpm <= 0:
        return 0.0
    return max_fwd_ips(rpm) * 360.0 / (math.pi * WHEEL_BASE_IN)


# ─────────────────────────────────────────────────────────────────────────────
# Coordinate helpers
# ─────────────────────────────────────────────────────────────────────────────

def field_to_canvas(x_in: float, y_in: float) -> tuple:
    """Field inches (+y up, origin bottom-left) → canvas px (+y down, origin top-left)."""
    return x_in * SCALE, CANVAS_PX - y_in * SCALE


def local_to_canvas(cx: float, cy: float, h_deg: float,
                    lx_in: float, ly_in: float) -> tuple:
    """Robot-local → canvas.  Local: +x = right, +y = forward.
    h_deg: compass heading (0 = north, CW positive)."""
    hr = math.radians(h_deg)
    cos_h, sin_h = math.cos(hr), math.sin(hr)
    px = cx + (lx_in * cos_h + ly_in * sin_h) * SCALE
    py = cy + (lx_in * sin_h - ly_in * cos_h) * SCALE
    return px, py


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def friction_wheel_color(f: float) -> str:
    return (f"#{int(lerp(0x99, 0xdd, f)):02x}"
            f"{int(lerp(0x99, 0x44, f)):02x}"
            f"{int(lerp(0x99, 0x11, f)):02x}")


def quantize_dist(d: float) -> float:
    return round(d / DIST_PER_COUNT) * DIST_PER_COUNT


def quantize_angle(a: float) -> float:
    return round(a / ENCODER_RES_DEG) * ENCODER_RES_DEG
