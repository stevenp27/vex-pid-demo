"""
VEX PID Demo — matplotlib charts panel.

Three subplots side by side:
  Left  : Motor Power (RPM) — Left and Right wheel RPM vs time
  Middle: BasePower PID Terms — P, I, D, Total vs time
  Right : HeadingCorrection PID Terms — P, I, D, Total vs time

If matplotlib is not installed, shows a fallback label.
"""

import tkinter as tk

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False

# Dark theme colours
BG   = "#0d1117"
GRID = "#21262d"
TEXT = "#c9d1d9"

# Chart line colours
C_LEFT  = "#29b6f6"   # left RPM
C_RIGHT = "#ff8a65"   # right RPM
C_P     = "#69db7c"   # P term
C_I     = "#ffd43b"   # I term
C_D     = "#ff6b6b"   # D term
C_TOT   = "#e9ecef"   # total (dashed)


class ChartsPanel:
    """Embedded matplotlib figure with 3 side-by-side subplots."""

    def __init__(self, parent: tk.Widget) -> None:
        self._parent = parent

        if not HAS_MATPLOTLIB:
            tk.Label(
                parent,
                text="Charts require matplotlib.  Run:  pip install matplotlib",
                bg="#1a1a2e", fg="#ef9a9a",
                font=("Segoe UI", 10),
                pady=12,
            ).pack(fill=tk.X, padx=10)
            self._canvas_widget = None
            return

        self._fig = Figure(figsize=(13, 3.8), dpi=88,
                           facecolor=BG, tight_layout=True)

        self._ax_rpm, self._ax_bp, self._ax_hdg = self._fig.subplots(1, 3)
        self._style_axes()

        fc = FigureCanvasTkAgg(self._fig, master=parent)
        self._canvas_widget = fc.get_tk_widget()
        self._canvas_widget.pack(fill=tk.X, padx=4, pady=4)
        self._fc = fc

        self.clear()

    # ── internal helpers ──────────────────────────────────────────────────────

    def _style_ax(self, ax, title: str) -> None:
        ax.set_facecolor(BG)
        ax.set_title(title, color=TEXT, fontsize=9, pad=4)
        ax.tick_params(colors=TEXT, labelsize=7)
        for spine in ax.spines.values():
            spine.set_color(GRID)
        ax.grid(True, color=GRID, linewidth=0.6, linestyle="--")
        ax.xaxis.label.set_color(TEXT)
        ax.yaxis.label.set_color(TEXT)

    def _style_axes(self) -> None:
        self._style_ax(self._ax_rpm, "Motor Power (RPM)")
        self._style_ax(self._ax_bp,  "BasePower PID Terms")
        self._style_ax(self._ax_hdg, "HeadingCorrection PID Terms")

        self._ax_rpm.set_xlabel("Time (s)", fontsize=7)
        self._ax_rpm.set_ylabel("RPM",      fontsize=7)
        self._ax_bp.set_xlabel("Time (s)",  fontsize=7)
        self._ax_bp.set_ylabel("Output",    fontsize=7)
        self._ax_hdg.set_xlabel("Time (s)", fontsize=7)
        self._ax_hdg.set_ylabel("Output",   fontsize=7)

    # ── public API ────────────────────────────────────────────────────────────

    def update(self, steps: list, played: int) -> None:
        """Re-draw all three charts using steps[:played]."""
        if self._canvas_widget is None:
            return

        subset = steps[:played] if played > 0 else []

        self._ax_rpm.cla()
        self._ax_bp.cla()
        self._ax_hdg.cla()
        self._style_axes()

        if not subset:
            self._fc.draw()
            return

        from .constants import DT_PHYS
        n = len(subset)
        ts = [i * DT_PHYS for i in range(n)]

        left_rpms  = [s.left_rpm  for s in subset]
        right_rpms = [s.right_rpm for s in subset]

        bp_p = [s.bp_p for s in subset]
        bp_i = [s.bp_i for s in subset]
        bp_d = [s.bp_d for s in subset]
        bp_t = [s.bp_p + s.bp_i + s.bp_d for s in subset]

        hdg_p = [s.hdg_p for s in subset]
        hdg_i = [s.hdg_i for s in subset]
        hdg_d = [s.hdg_d for s in subset]
        hdg_t = [s.hdg_p + s.hdg_i + s.hdg_d for s in subset]

        # Motor Power
        self._ax_rpm.plot(ts, left_rpms,  color=C_LEFT,  linewidth=1.0,
                          label="Left",  alpha=0.9)
        self._ax_rpm.plot(ts, right_rpms, color=C_RIGHT, linewidth=1.0,
                          label="Right", alpha=0.9)
        leg_rpm = self._ax_rpm.legend(fontsize=7, facecolor=BG,
                                       edgecolor=GRID, labelcolor=TEXT,
                                       loc="upper right")

        # BasePower PID Terms
        self._ax_bp.plot(ts, bp_p, color=C_P, linewidth=0.9, label="P", alpha=0.9)
        self._ax_bp.plot(ts, bp_i, color=C_I, linewidth=0.9, label="I", alpha=0.9)
        self._ax_bp.plot(ts, bp_d, color=C_D, linewidth=0.9, label="D", alpha=0.9)
        self._ax_bp.plot(ts, bp_t, color=C_TOT, linewidth=1.1, label="Total",
                         linestyle="--", alpha=0.85)
        self._ax_bp.legend(fontsize=7, facecolor=BG, edgecolor=GRID,
                           labelcolor=TEXT, loc="upper right")

        # HeadingCorrection PID Terms
        self._ax_hdg.plot(ts, hdg_p, color=C_P, linewidth=0.9, label="P", alpha=0.9)
        self._ax_hdg.plot(ts, hdg_i, color=C_I, linewidth=0.9, label="I", alpha=0.9)
        self._ax_hdg.plot(ts, hdg_d, color=C_D, linewidth=0.9, label="D", alpha=0.9)
        self._ax_hdg.plot(ts, hdg_t, color=C_TOT, linewidth=1.1, label="Total",
                          linestyle="--", alpha=0.85)
        self._ax_hdg.legend(fontsize=7, facecolor=BG, edgecolor=GRID,
                            labelcolor=TEXT, loc="upper right")

        self._fc.draw()

    def clear(self) -> None:
        """Show empty axes (e.g. before first run)."""
        if self._canvas_widget is None:
            return
        self._ax_rpm.cla()
        self._ax_bp.cla()
        self._ax_hdg.cla()
        self._style_axes()
        self._fc.draw()
