#!/usr/bin/env python3
"""
VEX V5 VRC PID Controller Demo
================================
Simulates a 4-wheeled, 2WD (rear-drive) robot on a 12' x 12' VEX field.

Motor model  : VEX Blue motor  0-600 RPM on 3" omni wheels
Encoders     : VEX V5 Rotation Sensor (0.088 deg/count) on dead-wheel pods
               - Forward dead wheel  -> distance traveled
               - Lateral dead wheel  -> sideways deviation (heading correction)
               - Drive-wheel differential -> heading change during turns

Open-loop    : Motor commanded for exact revolutions (no feedback)
Closed-loop  : Two PIDs — BasePower (distance) + HeadingCorrection (heading)
               Both update motor speed at user-specified Hz
"""

import math
import tkinter as tk
from tkinter import ttk

from vex_pid.constants import (
    FIELD_IN, ROBOT_IN, CANVAS_PX, SCALE, MAX_CMDS,
    ANIM_MS, DT_PHYS, PHYS_HZ, WHEEL_BASE_IN, WHEEL_CIRC,
    max_fwd_ips, max_trn_dps, clamp,
)
from vex_pid.simulation import build_steps, SimStep
from vex_pid.drawing import draw_field, draw_path, draw_robot
from vex_pid.charts import ChartsPanel


# ─────────────────────────────────────────────────────────────────────────────
# Application
# ─────────────────────────────────────────────────────────────────────────────

class VEXPIDDemo:

    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("VEX V5 PID Controller Demo")
        self.root.configure(bg="#1a1a2e")
        self.root.resizable(True, True)

        self.rx = self.ry = self.rh = 0.0
        self.ix = self.iy = self.ih = 0.0
        self.init_x = self.init_y = self.init_h = 0.0

        self.actual_path: list = []
        self.ideal_path:  list = []

        self.anim_steps: list = []
        self.animating  = False
        self._anim_id: str | None = None
        self._step_accum = 0.0    # fractional-step accumulator for sim speed
        self._all_steps: list = []

        self._build_ui()
        self._draw_field()
        self._apply_start()

    # ═══════════════════════════════════════════════════════════════════════════
    # UI construction
    # ═══════════════════════════════════════════════════════════════════════════

    def _build_ui(self) -> None:
        main = tk.Frame(self.root, bg="#1a1a2e")
        main.pack(padx=10, pady=10)

        # ── Top row: field canvas + scrollable controls ───────────────────────
        top_row = tk.Frame(main, bg="#1a1a2e")
        top_row.pack(fill=tk.X)

        # ── Left: canvas ─────────────────────────────────────────────────────
        left = tk.Frame(top_row, bg="#1a1a2e")
        left.pack(side=tk.LEFT, anchor="n")

        tk.Label(left, text="VEX V5 Field  (12\u2032 \u00d7 12\u2032)",
                 bg="#1a1a2e", fg="#e0e0e0",
                 font=("Segoe UI", 12, "bold")).pack(pady=(0, 4))

        tk.Frame(left, bg="white", bd=2, relief="solid").pack()
        border = left.winfo_children()[-1]
        self.canvas = tk.Canvas(border, width=CANVAS_PX, height=CANVAS_PX,
                                bg="#2e7d32", highlightthickness=0)
        self.canvas.pack()

        leg = tk.Frame(left, bg="#1a1a2e")
        leg.pack(fill=tk.X, pady=6)
        self._legend_item(leg, "#29b6f6", "Actual path (with friction)")
        self._legend_item(leg, "#a5d6a7", "Ideal path (no friction)", dash=True)
        self._legend_item(leg, "#ef5350", "Front of robot")

        # Live telemetry bar (2 lines: actual / target)
        self._telem_var = tk.StringVar(value="")
        tk.Label(left, textvariable=self._telem_var,
                 bg="#0d1b2a", fg="#e0f7fa",
                 font=("Consolas", 10, "bold"),
                 anchor="w", justify="left", relief="flat", padx=8, pady=4,
                 width=72).pack(fill=tk.X)

        self.status_var = tk.StringVar(
            value="Set starting position, enter commands, then click Run.")
        tk.Label(left, textvariable=self.status_var,
                 bg="#1a1a2e", fg="#90caf9",
                 font=("Segoe UI", 9), wraplength=CANVAS_PX).pack()

        # ── Right: scrollable controls ────────────────────────────────────────
        right_outer = tk.Frame(top_row, bg="#1a1a2e")
        right_outer.pack(side=tk.LEFT, anchor="n", fill=tk.BOTH,
                         expand=True, padx=(14, 0))

        rcanvas = tk.Canvas(right_outer, bg="#1a1a2e",
                            highlightthickness=0, width=430)
        vsb = ttk.Scrollbar(right_outer, orient="vertical",
                            command=rcanvas.yview)
        rcanvas.configure(yscrollcommand=vsb.set)
        vsb.pack(side=tk.RIGHT, fill=tk.Y)
        rcanvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        right = tk.Frame(rcanvas, bg="#1a1a2e")
        rcanvas.create_window((0, 0), window=right, anchor="nw")
        right.bind("<Configure>",
                   lambda e: rcanvas.configure(
                       scrollregion=rcanvas.bbox("all")))
        rcanvas.bind_all("<MouseWheel>",
                         lambda e: rcanvas.yview_scroll(
                             int(-1 * (e.delta / 120)), "units"))

        self._build_start_panel(right)
        self._build_commands_panel(right)
        self._build_friction_panel(right)
        self._build_motor_panel(right)
        self._build_pid_panel(right)
        self._build_accuracy_panel(right)
        self._build_buttons(right)

        # ── Bottom row: charts ────────────────────────────────────────────────
        charts_outer = tk.Frame(main, bg="#1a1a2e")
        charts_outer.pack(fill=tk.X, pady=(10, 0))
        self._charts = ChartsPanel(charts_outer)

    # ── Legend ────────────────────────────────────────────────────────────────

    def _legend_item(self, parent, color: str, label: str, dash=False) -> None:
        f = tk.Frame(parent, bg="#1a1a2e")
        f.pack(side=tk.LEFT, padx=6)
        c = tk.Canvas(f, width=30, height=8, bg="#1a1a2e", highlightthickness=0)
        c.pack(side=tk.LEFT)
        if dash:
            c.create_line(0, 4, 30, 4, fill=color, width=2, dash=(5, 4))
        else:
            c.create_line(0, 4, 30, 4, fill=color, width=2)
        tk.Label(f, text=label, bg="#1a1a2e", fg="#bbb",
                 font=("Segoe UI", 8)).pack(side=tk.LEFT)

    # ── Starting position ─────────────────────────────────────────────────────

    def _build_start_panel(self, parent) -> None:
        f = self._lf(parent, "Starting Position")

        def slider_row(frame, label, var, lo, hi, res, fmt):
            r = tk.Frame(frame, bg="#1a1a2e")
            r.pack(fill=tk.X, pady=2, padx=6)
            tk.Label(r, text=label, width=16, anchor="w",
                     bg="#1a1a2e", fg="#cccccc",
                     font=("Segoe UI", 9)).pack(side=tk.LEFT)
            lbl = tk.Label(r, text=fmt(var.get()), width=7, anchor="w",
                           bg="#1a1a2e", fg="#90caf9",
                           font=("Segoe UI", 9, "bold"))

            def on_ch(_=None, _v=var, _l=lbl, _f=fmt):
                _l.config(text=_f(_v.get()))
                if not self.animating:
                    self._apply_start()

            tk.Scale(r, variable=var, from_=lo, to=hi,
                     orient=tk.HORIZONTAL, resolution=res, length=195,
                     showvalue=False, bg="#1a1a2e", fg="#ccc",
                     highlightthickness=0, troughcolor="#37474f",
                     activebackground="#90caf9",
                     command=on_ch).pack(side=tk.LEFT)
            lbl.pack(side=tk.LEFT)

        self.sv_x       = tk.DoubleVar(value=72.0)
        self.sv_y       = tk.DoubleVar(value=20.0)
        self.sv_heading = tk.DoubleVar(value=0.0)

        slider_row(f, "X position (in):", self.sv_x, 9, 135, 1,
                   lambda v: f'{v:.0f}"')
        slider_row(f, "Y position (in):", self.sv_y, 9, 135, 1,
                   lambda v: f'{v:.0f}"')
        slider_row(f, "Heading (\u00b0):", self.sv_heading, -180, 180, 1,
                   lambda v: f"{v:.0f}\u00b0")

        tk.Label(f,
                 text="Heading: 0\u00b0 = North (\u2191)    + = Clockwise    \u2212 = Counter-CW",
                 bg="#1a1a2e", fg="#546e7a",
                 font=("Segoe UI", 8)).pack(anchor="w", padx=6, pady=(0, 4))

    def _apply_start(self) -> None:
        self.init_x = float(self.sv_x.get())
        self.init_y = float(self.sv_y.get())
        self.init_h = float(self.sv_heading.get())
        self.rx, self.ry, self.rh = self.init_x, self.init_y, self.init_h
        self.ix, self.iy, self.ih = self.init_x, self.init_y, self.init_h
        self.actual_path   = [(self.rx, self.ry)]
        self.ideal_path    = [(self.ix, self.iy)]
        self._live_left_rpm  = 0.0
        self._live_right_rpm = 0.0
        if hasattr(self, '_telem_var'):
            self._update_telem(0.0)
        self._refresh_canvas()

    # ── Commands ──────────────────────────────────────────────────────────────

    def _build_commands_panel(self, parent) -> None:
        f = self._lf(parent, "Movement Commands  (up to 10)")

        hdr = tk.Frame(f, bg="#263238")
        hdr.pack(fill=tk.X, padx=4, pady=(4, 0))
        for txt, w in [("#", 2), ("Type", 9), ("Value", 9), ("Unit", 5)]:
            tk.Label(hdr, text=txt, width=w, bg="#263238", fg="#90a4ae",
                     font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT)

        self.cmd_types:  list = []
        self.cmd_values: list = []

        for i in range(MAX_CMDS):
            row = tk.Frame(f, bg="#1a1a2e")
            row.pack(fill=tk.X, padx=4, pady=1)

            tk.Label(row, text=str(i + 1), width=2, bg="#1a1a2e",
                     fg="#546e7a", font=("Segoe UI", 8)).pack(side=tk.LEFT)

            t_var = tk.StringVar(value="Forward")
            u_lbl = tk.Label(row, text="in", width=5, anchor="w",
                             bg="#1a1a2e", fg="#90a4ae", font=("Segoe UI", 8))

            cb = ttk.Combobox(row, textvariable=t_var,
                              values=["Forward", "Turn"],
                              width=8, state="readonly",
                              font=("Segoe UI", 8))
            cb.pack(side=tk.LEFT, padx=(0, 4))
            cb.bind("<<ComboboxSelected>>",
                    lambda _, lbl=u_lbl, v=t_var:
                        lbl.config(text="in" if v.get() == "Forward" else "deg"))
            cb.bind("<<ComboboxSelected>>",
                    lambda _: self._update_est_time(), add="+")

            v_var = tk.StringVar()
            entry = tk.Entry(row, textvariable=v_var, width=8,
                             bg="#263238", fg="#e0e0e0",
                             insertbackground="white", font=("Segoe UI", 9),
                             relief="flat", bd=3)
            entry.pack(side=tk.LEFT, padx=(0, 4))
            entry.bind("<KeyRelease>", lambda _: self._update_est_time())

            u_lbl.pack(side=tk.LEFT)
            self.cmd_types.append(t_var)
            self.cmd_values.append(v_var)

    # ── Friction ──────────────────────────────────────────────────────────────

    def _build_friction_panel(self, parent) -> None:
        f = self._lf(parent, "Front Wheel Friction")

        tk.Label(f,
                 text=("Friction on a passive front wheel resists rolling and rotation.\n"
                       "Forward: heading drifts off course each inch traveled.\n"
                       "Turns:   resists rotation \u2014 PID compensates (may overshoot);\n"
                       "         open loop under-turns permanently."),
                 bg="#1a1a2e", fg="#546e7a", font=("Segoe UI", 8),
                 justify="left").pack(anchor="w", padx=6, pady=(4, 4))

        self.sv_fl = tk.DoubleVar(value=0.0)
        self.sv_fr = tk.DoubleVar(value=0.0)

        for label, var, note in [
            ("Left front:",  self.sv_fl, "\u2192 drifts left / resists CW turns"),
            ("Right front:", self.sv_fr, "\u2192 drifts right / resists CCW turns"),
        ]:
            r = tk.Frame(f, bg="#1a1a2e")
            r.pack(fill=tk.X, padx=6, pady=3)
            tk.Label(r, text=label, width=14, anchor="w",
                     bg="#1a1a2e", fg="#cccccc",
                     font=("Segoe UI", 9)).pack(side=tk.LEFT)
            lbl = tk.Label(r, text="0.00", width=5, anchor="w",
                           bg="#1a1a2e", fg="#ef9a9a",
                           font=("Segoe UI", 9, "bold"))

            def on_fr(_=None, _l=lbl, _v=var):
                _l.config(text=f"{_v.get():.2f}")
                if not self.animating:
                    self._draw_robot()

            tk.Scale(r, variable=var, from_=0.0, to=1.0,
                     orient=tk.HORIZONTAL, resolution=0.05, length=160,
                     showvalue=False, bg="#1a1a2e", fg="#ccc",
                     highlightthickness=0, troughcolor="#37474f",
                     activebackground="#ef9a9a",
                     command=on_fr).pack(side=tk.LEFT)
            lbl.pack(side=tk.LEFT)
            tk.Label(r, text=note, bg="#1a1a2e", fg="#546e7a",
                     font=("Segoe UI", 7)).pack(side=tk.LEFT, padx=(4, 0))

    # ── Motor & simulation ────────────────────────────────────────────────────

    def _build_motor_panel(self, parent) -> None:
        f = self._lf(parent, "Motor & Simulation")

        # Motor speed
        r1 = tk.Frame(f, bg="#1a1a2e")
        r1.pack(fill=tk.X, pady=3, padx=6)
        tk.Label(r1, text="Motor speed:", width=16, anchor="w",
                 bg="#1a1a2e", fg="#cccccc",
                 font=("Segoe UI", 9)).pack(side=tk.LEFT)
        self.sv_motor_rpm = tk.DoubleVar(value=200.0)
        self._rpm_lbl = tk.Label(r1, text="200 RPM", width=9, anchor="w",
                                 bg="#1a1a2e", fg="#80cbc4",
                                 font=("Segoe UI", 9, "bold"))

        def on_rpm(_=None):
            self._rpm_lbl.config(text=f"{self.sv_motor_rpm.get():.0f} RPM")
            self._update_speed_detail()
            self._update_est_time()

        tk.Scale(r1, variable=self.sv_motor_rpm, from_=0, to=600,
                 orient=tk.HORIZONTAL, resolution=5, length=195,
                 showvalue=False, bg="#1a1a2e", fg="#ccc",
                 highlightthickness=0, troughcolor="#37474f",
                 activebackground="#80cbc4",
                 command=on_rpm).pack(side=tk.LEFT)
        self._rpm_lbl.pack(side=tk.LEFT)

        self._speed_detail_lbl = tk.Label(f, text="",
                                          bg="#1a1a2e", fg="#546e7a",
                                          font=("Segoe UI", 8))
        self._speed_detail_lbl.pack(anchor="w", padx=6)
        self._update_speed_detail()

        tk.Label(f, text="VEX Blue motor: 0\u2013600 RPM free speed",
                 bg="#1a1a2e", fg="#37474f",
                 font=("Segoe UI", 7)).pack(anchor="w", padx=6, pady=(0, 4))

        # Simulation speed
        tk.Frame(f, bg="#37474f", height=1).pack(fill=tk.X, padx=6, pady=(2, 6))

        r2 = tk.Frame(f, bg="#1a1a2e")
        r2.pack(fill=tk.X, pady=3, padx=6)
        tk.Label(r2, text="Simulation speed:", width=16, anchor="w",
                 bg="#1a1a2e", fg="#cccccc",
                 font=("Segoe UI", 9)).pack(side=tk.LEFT)
        self.sv_sim_speed = tk.DoubleVar(value=100.0)
        spd_lbl = tk.Label(r2, text="100%", width=6, anchor="w",
                           bg="#1a1a2e", fg="#90caf9",
                           font=("Segoe UI", 9, "bold"))

        def on_sim(_=None):
            spd_lbl.config(text=f"{self.sv_sim_speed.get():.0f}%")

        tk.Scale(r2, variable=self.sv_sim_speed, from_=25, to=200,
                 orient=tk.HORIZONTAL, resolution=5, length=195,
                 showvalue=False, bg="#1a1a2e", fg="#ccc",
                 highlightthickness=0, troughcolor="#37474f",
                 activebackground="#90caf9",
                 command=on_sim).pack(side=tk.LEFT)
        spd_lbl.pack(side=tk.LEFT)

        tk.Label(f, text="100% = real-time playback at arena scale.",
                 bg="#1a1a2e", fg="#37474f",
                 font=("Segoe UI", 7)).pack(anchor="w", padx=6, pady=(0, 4))

        # Estimated run time
        tk.Frame(f, bg="#37474f", height=1).pack(fill=tk.X, padx=6, pady=(2, 4))

        self._est_time_lbl = tk.Label(
            f, text="Estimated run time: \u2014",
            bg="#1a1a2e", fg="#a5d6a7",
            font=("Segoe UI", 9, "bold"))
        self._est_time_lbl.pack(anchor="w", padx=6, pady=(2, 0))

        self._est_detail_lbl = tk.Label(
            f, text="", bg="#1a1a2e", fg="#546e7a",
            font=("Segoe UI", 8), justify="left")
        self._est_detail_lbl.pack(anchor="w", padx=6, pady=(0, 4))

    def _update_speed_detail(self) -> None:
        rpm = self.sv_motor_rpm.get()
        ips = max_fwd_ips(rpm)
        dps = max_trn_dps(rpm)
        self._speed_detail_lbl.config(
            text=f"\u2248 {ips:.1f} in/s linear   \u2248 {dps:.0f} \u00b0/s turning")

    def _update_est_time(self) -> None:
        """Recompute and display estimated nominal run time (no PID settling, no friction)."""
        if not hasattr(self, '_est_time_lbl'):
            return
        try:
            cmds = self._parse_commands_silent()
        except Exception:
            self._est_time_lbl.config(text="Estimated run time: \u2014 (invalid command)")
            return

        rpm = self.sv_motor_rpm.get()
        if not cmds:
            self._est_time_lbl.config(text="Estimated run time: \u2014")
            self._est_detail_lbl.config(text="")
            return
        if rpm <= 0:
            self._est_time_lbl.config(text="Estimated run time: \u2014 (motor speed is 0)")
            return

        fwd_ips   = max_fwd_ips(rpm)
        trn_dps   = max_trn_dps(rpm)
        total_t   = 0.0
        total_rev = 0.0
        lines: list = []

        for i, (cmd, val) in enumerate(cmds):
            if cmd == "Forward":
                t   = abs(val) / fwd_ips
                rev = abs(val) / WHEEL_CIRC
                total_t   += t
                total_rev += rev
                lines.append(
                    f"  [{i+1}] Forward {val:+.1f}\"\u2192 {t:.2f} s   {rev:.2f} rev/wheel")
            elif cmd == "Turn":
                arc = math.pi * WHEEL_BASE_IN * abs(val) / 360.0
                t   = arc / fwd_ips
                rev = arc / WHEEL_CIRC
                total_t   += t
                total_rev += rev
                lines.append(
                    f"  [{i+1}] Turn {val:+.1f}\u00b0 \u2192 {t:.2f} s   {rev:.2f} rev/wheel")

        self._est_time_lbl.config(
            text=f"Estimated run time: {total_t:.2f} s  "
                 f"({total_rev:.2f} total wheel-revolutions)")
        self._est_detail_lbl.config(text="\n".join(lines))

    # ── PID controller ────────────────────────────────────────────────────────

    def _build_pid_panel(self, parent) -> None:
        f = self._lf(parent, "PID Controller")

        # Open-loop toggle
        self.sv_open_loop = tk.BooleanVar(value=False)
        tog = tk.Frame(f, bg="#1a1a2e")
        tog.pack(fill=tk.X, padx=6, pady=(6, 4))
        self._ol_btn = tk.Button(
            tog, text="  Open Loop  (PID OFF)",
            bg="#37474f", fg="#ccc",
            activebackground="#455a64", activeforeground="white",
            font=("Segoe UI", 10, "bold"), relief="flat", bd=0,
            padx=10, pady=4, cursor="hand2",
            command=self._toggle_open_loop)
        self._ol_btn.pack(side=tk.LEFT)
        tk.Label(tog,
                 text="  Toggle: closed-loop (PID feedback)\n"
                      "  vs open-loop (revolutions only, no correction).",
                 bg="#1a1a2e", fg="#546e7a",
                 font=("Segoe UI", 8), justify="left").pack(side=tk.LEFT, padx=(8, 0))

        tk.Label(f,
                 text=("Encoder: VEX V5 Rotation Sensor (0.088\u00b0/count) on 3\u2033 omni wheels.\n"
                       "Forward: dead-wheel \u2192 BasePower PID (distance) + HeadingCorrection PID.\n"
                       "Turns:   drive-wheel differential \u2192 BasePower PID (heading angle).\n"
                       "Motor speed is updated at the PID frequency."),
                 bg="#1a1a2e", fg="#546e7a", font=("Segoe UI", 8),
                 justify="left").pack(anchor="w", padx=6, pady=(2, 6))

        self._pid_widgets: list = []

        def coeff_row(frame, label, var, lo, hi, res, color, tip):
            r = tk.Frame(frame, bg="#1a1a2e")
            r.pack(fill=tk.X, pady=2, padx=6)
            name_lbl = tk.Label(r, text=label, width=4, anchor="w",
                                bg="#1a1a2e", fg=color,
                                font=("Segoe UI", 10, "bold"))
            name_lbl.pack(side=tk.LEFT)
            val_lbl = tk.Label(r, text=f"{var.get():.4f}", width=8, anchor="w",
                               bg="#1a1a2e", fg=color, font=("Segoe UI", 9))

            def on_ch(_=None, _v=var, _l=val_lbl):
                _l.config(text=f"{_v.get():.4f}")

            sl = tk.Scale(r, variable=var, from_=lo, to=hi,
                          orient=tk.HORIZONTAL, resolution=res, length=180,
                          showvalue=False, bg="#1a1a2e", fg="#ccc",
                          highlightthickness=0, troughcolor="#37474f",
                          activebackground=color, command=on_ch)
            sl.pack(side=tk.LEFT)
            val_lbl.pack(side=tk.LEFT)
            tip_lbl = tk.Label(r, text=tip, bg="#1a1a2e", fg="#546e7a",
                               font=("Segoe UI", 7))
            tip_lbl.pack(side=tk.LEFT, padx=(4, 0))
            self._pid_widgets.extend([r, name_lbl, sl, val_lbl, tip_lbl])

        # ── BasePower PID sub-section ─────────────────────────────────────────
        bp_sn = "VEX.BasePower.TLabelframe"
        bp_style = ttk.Style()
        bp_style.configure(bp_sn, background="#1a1a2e")
        bp_style.configure(f"{bp_sn}.Label", background="#1a1a2e",
                           foreground="#80cbc4", font=("Segoe UI", 9, "bold"))
        bp_frame = ttk.LabelFrame(f, text="BasePower PID  (Drag Wheel / Distance Sensor)",
                                  style=bp_sn)
        bp_frame.pack(fill=tk.X, padx=6, pady=(0, 6))
        self._pid_widgets.append(bp_frame)

        self.sv_kp_base = tk.DoubleVar(value=0.050)
        self.sv_ki_base = tk.DoubleVar(value=0.002)
        self.sv_kd_base = tk.DoubleVar(value=0.010)

        coeff_row(bp_frame, "Kp:", self.sv_kp_base, 0.0, 0.5, 0.005,
                  "#80cbc4", "response speed")
        coeff_row(bp_frame, "Ki:", self.sv_ki_base, 0.0, 0.05, 0.001,
                  "#ffcc80", "steady-state error")
        coeff_row(bp_frame, "Kd:", self.sv_kd_base, 0.0, 0.5, 0.005,
                  "#ef9a9a", "overshoot damping")

        # ── HeadingCorrection PID sub-section ─────────────────────────────────
        hc_sn = "VEX.HeadingCorr.TLabelframe"
        hc_style = ttk.Style()
        hc_style.configure(hc_sn, background="#1a1a2e")
        hc_style.configure(f"{hc_sn}.Label", background="#1a1a2e",
                           foreground="#ce93d8", font=("Segoe UI", 9, "bold"))
        hc_frame = ttk.LabelFrame(f, text="HeadingCorrection PID  (Inertial Sensor)",
                                  style=hc_sn)
        hc_frame.pack(fill=tk.X, padx=6, pady=(0, 6))
        self._pid_widgets.append(hc_frame)

        self.sv_kp_hdg = tk.DoubleVar(value=0.025)
        self.sv_ki_hdg = tk.DoubleVar(value=0.000)
        self.sv_kd_hdg = tk.DoubleVar(value=0.003)

        coeff_row(hc_frame, "Kp:", self.sv_kp_hdg, 0.0, 0.5, 0.005,
                  "#80cbc4", "response speed")
        coeff_row(hc_frame, "Ki:", self.sv_ki_hdg, 0.0, 0.05, 0.001,
                  "#ffcc80", "steady-state error")
        coeff_row(hc_frame, "Kd:", self.sv_kd_hdg, 0.0, 0.5, 0.005,
                  "#ef9a9a", "overshoot damping")

        # ── Heading Correction Ratio ──────────────────────────────────────────
        hr_row = tk.Frame(f, bg="#1a1a2e")
        hr_row.pack(fill=tk.X, pady=(2, 2), padx=6)
        hr_name = tk.Label(hr_row, text="Heading Correction Ratio:", width=24,
                           anchor="w", bg="#1a1a2e", fg="#ce93d8",
                           font=("Segoe UI", 9, "bold"))
        hr_name.pack(side=tk.LEFT)

        self.sv_hdg_ratio = tk.DoubleVar(value=1.0)
        hr_val_lbl = tk.Label(hr_row, text="1.00", width=5, anchor="w",
                              bg="#1a1a2e", fg="#ce93d8",
                              font=("Segoe UI", 9, "bold"))

        def on_hr(_=None):
            hr_val_lbl.config(text=f"{self.sv_hdg_ratio.get():.2f}")

        hr_sl = tk.Scale(hr_row, variable=self.sv_hdg_ratio, from_=0.0, to=2.0,
                         orient=tk.HORIZONTAL, resolution=0.05, length=160,
                         showvalue=False, bg="#1a1a2e", fg="#ccc",
                         highlightthickness=0, troughcolor="#37474f",
                         activebackground="#ce93d8", command=on_hr)
        hr_sl.pack(side=tk.LEFT)
        hr_val_lbl.pack(side=tk.LEFT)

        hr_note = tk.Label(f,
                           text="(0 = no correction,  1 = normal,  2 = aggressive)",
                           bg="#1a1a2e", fg="#546e7a", font=("Segoe UI", 8))
        hr_note.pack(anchor="w", padx=6, pady=(0, 4))
        self._pid_widgets.extend([hr_row, hr_name, hr_sl, hr_val_lbl, hr_note])

        # ── Update rate ───────────────────────────────────────────────────────
        hz_row = tk.Frame(f, bg="#1a1a2e")
        hz_row.pack(fill=tk.X, pady=(8, 2), padx=6)
        hz_name = tk.Label(hz_row, text="Update rate:", width=13, anchor="w",
                           bg="#1a1a2e", fg="#cccccc", font=("Segoe UI", 9))
        hz_name.pack(side=tk.LEFT)
        self.sv_pid_hz = tk.DoubleVar(value=50.0)
        hz_lbl = tk.Label(hz_row, text="50.0 Hz", width=8, anchor="w",
                          bg="#1a1a2e", fg="#90caf9",
                          font=("Segoe UI", 9, "bold"))

        def on_hz(_=None):
            hz_lbl.config(text=f"{self.sv_pid_hz.get():.1f} Hz")

        hz_sl = tk.Scale(hz_row, variable=self.sv_pid_hz, from_=0.1, to=100.0,
                         orient=tk.HORIZONTAL, resolution=0.1, length=180,
                         showvalue=False, bg="#1a1a2e", fg="#ccc",
                         highlightthickness=0, troughcolor="#37474f",
                         activebackground="#90caf9", command=on_hz)
        hz_sl.pack(side=tk.LEFT)
        hz_lbl.pack(side=tk.LEFT)

        hz_note = tk.Label(f,
                           text="Low Hz \u2192 coarse/stepped updates.  "
                                "High Hz \u2192 smoother, closer to continuous.",
                           bg="#1a1a2e", fg="#546e7a", font=("Segoe UI", 8))
        hz_note.pack(anchor="w", padx=6, pady=(2, 4))
        self._pid_widgets.extend([hz_row, hz_name, hz_sl, hz_lbl, hz_note])

    def _toggle_open_loop(self) -> None:
        ol = not self.sv_open_loop.get()
        self.sv_open_loop.set(ol)
        if ol:
            self._ol_btn.config(text="\u26a1  Open Loop  (PID OFF)",
                                bg="#e65100", fg="white",
                                activebackground="#bf360c")
            state = tk.DISABLED
        else:
            self._ol_btn.config(text="  Open Loop  (PID OFF)",
                                bg="#37474f", fg="#ccc",
                                activebackground="#455a64")
            state = tk.NORMAL
        for w in self._pid_widgets:
            try:
                w.config(state=state)
            except tk.TclError:
                pass  # frames and LabelFrames don't accept state

    # ── Arrival accuracy ──────────────────────────────────────────────────────

    def _build_accuracy_panel(self, parent) -> None:
        f = self._lf(parent, "Arrival Accuracy")

        tk.Label(f,
                 text=("Thresholds that define 'arrived'.  In PID mode, the simulation\n"
                       "stops each command when both enabled conditions are met.\n"
                       "In open-loop mode, the motor runs for the full revolution count;\n"
                       "accuracy is shown in the status bar as a post-run result."),
                 bg="#1a1a2e", fg="#546e7a", font=("Segoe UI", 8),
                 justify="left").pack(anchor="w", padx=6, pady=(4, 6))

        self.sv_use_pos_tol = tk.BooleanVar(value=True)
        self.sv_pos_tol     = tk.DoubleVar(value=1.0)
        self.sv_use_hdg_tol = tk.BooleanVar(value=True)
        self.sv_hdg_tol     = tk.DoubleVar(value=2.0)

        for use_var, lbl_text, val_var, lo, hi, res, unit, color in [
            (self.sv_use_pos_tol, "Position tolerance:",
             self.sv_pos_tol, 0.1, 10.0, 0.1, "in", "#80cbc4"),
            (self.sv_use_hdg_tol, "Heading tolerance:",
             self.sv_hdg_tol, 0.1, 10.0, 0.1, "\u00b0", "#ffcc80"),
        ]:
            r = tk.Frame(f, bg="#1a1a2e")
            r.pack(fill=tk.X, padx=6, pady=3)

            tk.Checkbutton(r, variable=use_var,
                           bg="#1a1a2e", fg=color,
                           activebackground="#1a1a2e",
                           selectcolor="#263238",
                           font=("Segoe UI", 9)).pack(side=tk.LEFT)

            tk.Label(r, text=lbl_text, width=19, anchor="w",
                     bg="#1a1a2e", fg="#cccccc",
                     font=("Segoe UI", 9)).pack(side=tk.LEFT)

            val_lbl = tk.Label(r, text=f"{val_var.get():.1f} {unit}",
                               width=8, anchor="w",
                               bg="#1a1a2e", fg=color,
                               font=("Segoe UI", 9, "bold"))

            def on_ch(_=None, _v=val_var, _l=val_lbl, _u=unit):
                _l.config(text=f"{_v.get():.1f} {_u}")

            tk.Scale(r, variable=val_var, from_=lo, to=hi,
                     orient=tk.HORIZONTAL, resolution=res, length=140,
                     showvalue=False, bg="#1a1a2e", fg="#ccc",
                     highlightthickness=0, troughcolor="#37474f",
                     activebackground=color,
                     command=on_ch).pack(side=tk.LEFT)
            val_lbl.pack(side=tk.LEFT)

    # ── Buttons ───────────────────────────────────────────────────────────────

    def _build_buttons(self, parent) -> None:
        f = tk.Frame(parent, bg="#1a1a2e")
        f.pack(fill=tk.X, pady=(6, 4))

        btn = dict(font=("Segoe UI", 11, "bold"), relief="flat",
                   bd=0, padx=10, pady=5, cursor="hand2")

        self.btn_run = tk.Button(
            f, text="\u25b6  Run", bg="#2e7d32", fg="white",
            activebackground="#388e3c", activeforeground="white",
            command=self._run, **btn)
        self.btn_run.pack(side=tk.LEFT, padx=(0, 6))

        self.btn_stop = tk.Button(
            f, text="\u25a0  Stop", bg="#b71c1c", fg="white",
            activebackground="#c62828", activeforeground="white",
            command=self._stop, state=tk.DISABLED, **btn)
        self.btn_stop.pack(side=tk.LEFT, padx=(0, 6))

        self.btn_reset = tk.Button(
            f, text="\u27f3  Reset", bg="#1565c0", fg="white",
            activebackground="#1976d2", activeforeground="white",
            command=self._reset, **btn)
        self.btn_reset.pack(side=tk.LEFT, padx=(0, 6))

        tk.Button(f, text="Clear Path", bg="#37474f", fg="white",
                  activebackground="#455a64", activeforeground="white",
                  command=self._clear_path, **btn).pack(side=tk.LEFT)

    # ═══════════════════════════════════════════════════════════════════════════
    # Drawing (delegate to vex_pid.drawing module functions)
    # ═══════════════════════════════════════════════════════════════════════════

    def _draw_field(self) -> None:
        draw_field(self.canvas)

    def _draw_path(self) -> None:
        draw_path(self.canvas, self.actual_path, self.ideal_path)

    def _draw_robot(self) -> None:
        draw_robot(self.canvas, self.rx, self.ry, self.rh,
                   self.sv_fl.get(), self.sv_fr.get())

    def _refresh_canvas(self) -> None:
        self._draw_path()
        self._draw_robot()

    # ═══════════════════════════════════════════════════════════════════════════
    # Simulation
    # ═══════════════════════════════════════════════════════════════════════════

    def _parse_commands_silent(self) -> list:
        """Parse commands; raises ValueError on bad input."""
        cmds = []
        for i in range(MAX_CMDS):
            raw = self.cmd_values[i].get().strip()
            if not raw:
                continue
            cmds.append((self.cmd_types[i].get(), float(raw)))
        return cmds

    def _parse_commands(self) -> list | None:
        cmds = []
        for i in range(MAX_CMDS):
            raw = self.cmd_values[i].get().strip()
            if not raw:
                continue
            try:
                val = float(raw)
            except ValueError:
                self.status_var.set(f"Error: command {i + 1} has an invalid value.")
                return None
            cmds.append((self.cmd_types[i].get(), val))
        return cmds

    # ═══════════════════════════════════════════════════════════════════════════
    # Animation
    # ═══════════════════════════════════════════════════════════════════════════

    def _run(self) -> None:
        if self.animating:
            return

        cmds = self._parse_commands()
        if cmds is None:
            return
        if not cmds:
            self.status_var.set("No commands entered — fill in at least one row.")
            return

        self._apply_start()

        kp_base   = self.sv_kp_base.get()
        ki_base   = self.sv_ki_base.get()
        kd_base   = self.sv_kd_base.get()
        kp_hdg    = self.sv_kp_hdg.get()
        ki_hdg    = self.sv_ki_hdg.get()
        kd_hdg    = self.sv_kd_hdg.get()
        hdg_ratio = self.sv_hdg_ratio.get()
        pid_hz    = self.sv_pid_hz.get()
        fl        = self.sv_fl.get()
        fr        = self.sv_fr.get()
        rpm       = self.sv_motor_rpm.get()
        ol        = self.sv_open_loop.get()
        pos_tol   = self.sv_pos_tol.get() if self.sv_use_pos_tol.get() else 0.05
        hdg_tol   = self.sv_hdg_tol.get() if self.sv_use_hdg_tol.get() else 0.10

        self.status_var.set("Computing simulation\u2026")
        self.root.update_idletasks()

        self.anim_steps = build_steps(
            cmds, fl, fr,
            kp_base, ki_base, kd_base,
            kp_hdg, ki_hdg, kd_hdg,
            hdg_ratio,
            pid_hz, rpm,
            pos_tol, hdg_tol,
            open_loop=ol,
            init_x=self.init_x, init_y=self.init_y, init_h=self.init_h,
        )
        self._all_steps = list(self.anim_steps)   # copy before animation pops them

        self._sim_total_steps = len(self.anim_steps)

        # Capture final destination (last ideal position in the step list)
        if self.anim_steps:
            last = self.anim_steps[-1]
            self._final_target = (last.ix, last.iy, last.ih)
        else:
            self._final_target = (self.init_x, self.init_y, self.init_h)

        # Force-stop threshold: 3x estimated nominal run time
        fwd_ips  = max_fwd_ips(rpm)
        est_time = 0.0
        if rpm > 0:
            for c, v in cmds:
                if c == "Forward":
                    est_time += abs(v) / fwd_ips
                elif c == "Turn":
                    est_time += math.pi * WHEEL_BASE_IN * abs(v) / 360.0 / fwd_ips
        self._force_stop_steps = int(3 * est_time * PHYS_HZ) if est_time > 0 else None
        self._steps_played = 0

        self.animating   = True
        self._step_accum = 0.0
        self.btn_run.config(state=tk.DISABLED)
        self.btn_stop.config(state=tk.NORMAL)
        mode = "Open Loop" if ol else "PID"
        self.status_var.set(f"Running\u2026  [{mode}  |  {rpm:.0f} RPM]")
        self._tick()

    def _tick(self) -> None:
        if not self.animating or not self.anim_steps:
            self._finish_anim()
            return

        # Accumulator converts sim-speed % + PHYS_HZ into steps/frame.
        # 100 % -> PHYS_HZ x ANIM_MS/1000 ~= 2.8 steps/frame (real-time).
        self._step_accum += PHYS_HZ * ANIM_MS / 1000.0 * (
            self.sv_sim_speed.get() / 100.0)

        if self._step_accum < 1.0:
            # Slow speed: not yet time for the next step — keep timer alive
            self._anim_id = self.root.after(ANIM_MS, self._tick)
            return

        n = int(self._step_accum)
        self._step_accum -= n

        left_rpm = right_rpm = 0.0
        for _ in range(n):
            if not self.anim_steps:
                break
            step = self.anim_steps.pop(0)
            rx, ry, rh = step.rx, step.ry, step.rh
            ix, iy, ih = step.ix, step.iy, step.ih
            left_rpm, right_rpm = step.left_rpm, step.right_rpm
            self.rx, self.ry, self.rh = rx, ry, rh
            self.actual_path.append((rx, ry))
            self.ideal_path.append((ix, iy))
            self._steps_played += 1

        # Use per-wheel RPM stored in the step tuple
        self._live_left_rpm  = left_rpm
        self._live_right_rpm = right_rpm

        self._refresh_canvas()
        self._update_telem(self._steps_played * DT_PHYS)

        # Force-stop if we've played 3x the estimated nominal time
        if (self._force_stop_steps is not None
                and self._steps_played >= self._force_stop_steps):
            self.anim_steps.clear()
            self._finish_anim(force_stopped=True)
            return

        self._anim_id = self.root.after(ANIM_MS, self._tick)

    def _update_telem(self, t: float) -> None:
        tx, ty, th = getattr(self, '_final_target',
                             (self.init_x, self.init_y, self.init_h))
        left_rpm  = getattr(self, '_live_left_rpm',  0.0)
        right_rpm = getattr(self, '_live_right_rpm', 0.0)
        self._telem_var.set(
            f"\u23f1 {t:5.2f}s  L:{left_rpm:+6.1f} RPM  R:{right_rpm:+6.1f} RPM\n"
            f"Act: X:{self.rx:6.1f}\" Y:{self.ry:6.1f}\" Hdg:{self.rh:6.1f}\u00b0"
            f"  \u2502  Tgt: X:{tx:6.1f}\" Y:{ty:6.1f}\" Hdg:{th:6.1f}\u00b0"
        )

    def _finish_anim(self, force_stopped: bool = False) -> None:
        self.animating = False
        self.btn_run.config(state=tk.NORMAL)
        self.btn_stop.config(state=tk.DISABLED)

        import math as _math
        drift    = _math.hypot(self.rx - self.ix, self.ry - self.iy)
        mode     = "Open Loop" if self.sv_open_loop.get() else "PID"
        act_time = getattr(self, '_steps_played', 0) * DT_PHYS
        pos_str  = (f"Pos: ({self.rx:.1f}\", {self.ry:.1f}\")  "
                    f"Heading: {self.rh:.1f}\u00b0  |  "
                    f"Path drift vs ideal: {drift:.2f}\"")
        if force_stopped:
            lim = getattr(self, '_force_stop_steps', 0) * DT_PHYS
            self.status_var.set(
                f"\u26a0 Force-stopped at 3\u00d7 est. time ({lim:.2f}s limit, "
                f"{act_time:.2f}s played)  [{mode}]  \u2014  {pos_str}"
            )
        else:
            self.status_var.set(
                f"Done [{mode}]  \u23f1 {act_time:.2f}s actual.  {pos_str}"
            )

        # Update charts with the full recorded step list
        all_steps = getattr(self, '_all_steps', [])
        self._charts.update(all_steps, self._steps_played)

    def _stop(self) -> None:
        if self._anim_id:
            self.root.after_cancel(self._anim_id)
            self._anim_id = None
        self.animating = False
        self.btn_run.config(state=tk.NORMAL)
        self.btn_stop.config(state=tk.DISABLED)
        self.status_var.set("Stopped.")

    def _reset(self) -> None:
        if self.animating:
            self._stop()
        self._apply_start()
        self.status_var.set("Reset to starting position.")

    def _clear_path(self) -> None:
        if self.animating:
            return
        self.actual_path = [(self.rx, self.ry)]
        self.ideal_path  = [(self.rx, self.ry)]
        self._refresh_canvas()

    # ═══════════════════════════════════════════════════════════════════════════
    # Utility
    # ═══════════════════════════════════════════════════════════════════════════

    def _lf(self, parent, title: str) -> ttk.LabelFrame:
        sn = f"VEX.{title}.TLabelframe"
        s  = ttk.Style()
        s.configure(sn, background="#1a1a2e")
        s.configure(f"{sn}.Label", background="#1a1a2e",
                    foreground="#90caf9", font=("Segoe UI", 10, "bold"))
        f = ttk.LabelFrame(parent, text=title, style=sn)
        f.pack(fill=tk.X, pady=(0, 8), padx=2)
        return f


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────

def main() -> None:
    root = tk.Tk()
    VEXPIDDemo(root)
    root.mainloop()


if __name__ == "__main__":
    main()
