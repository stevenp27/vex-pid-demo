"""
VEX PID Demo — standalone drawing functions for the tkinter canvas.
"""

import math
import tkinter as tk

from .constants import (
    CANVAS_PX, SCALE, ROBOT_IN, WHEEL_W_IN, WHEEL_L_IN,
    field_to_canvas, local_to_canvas, friction_wheel_color,
)


def draw_field(canvas: tk.Canvas) -> None:
    """Draw VEX field grid, midlines, border, and axis labels."""
    c = canvas
    c.delete("field")
    for i in range(7):
        x = i * 24 * SCALE
        c.create_line(x, 0, x, CANVAS_PX, fill="#1b5e20", width=1, tags="field")
        c.create_line(0, x, CANVAS_PX, x, fill="#1b5e20", width=1, tags="field")
    mid = CANVAS_PX / 2
    c.create_line(mid, 0, mid, CANVAS_PX, fill="#388e3c", width=2, tags="field")
    c.create_line(0, mid, CANVAS_PX, mid, fill="#388e3c", width=2, tags="field")
    c.create_rectangle(1, 1, CANVAS_PX - 1, CANVAS_PX - 1,
                       outline="#ffffff", width=3, tags="field")
    for i in range(1, 7):
        bx, _ = field_to_canvas(i * 24, 0)
        c.create_text(bx, CANVAS_PX - 9, text=f'{i * 24}"',
                      fill="#4caf50", font=("Arial", 7), tags="field")
        _, ly = field_to_canvas(0, i * 24)
        c.create_text(9, ly, text=f'{i * 24}"',
                      fill="#4caf50", font=("Arial", 7), tags="field")


def draw_path(canvas: tk.Canvas,
              actual_path: list,
              ideal_path: list) -> None:
    """Draw the actual (blue) and ideal (green dashed) paths on the canvas."""
    c = canvas
    c.delete("path")
    if len(ideal_path) >= 2:
        pts = [v for x, y in ideal_path for v in field_to_canvas(x, y)]
        c.create_line(pts, fill="#a5d6a7", width=2, dash=(5, 4), tags="path")
    if len(actual_path) >= 2:
        pts = [v for x, y in actual_path for v in field_to_canvas(x, y)]
        c.create_line(pts, fill="#29b6f6", width=2, tags="path")


def draw_robot(canvas: tk.Canvas,
               rx: float, ry: float, rh: float,
               fl: float, fr: float) -> None:
    """Draw the robot body, wheels, heading arrow, and center dot."""
    c = canvas
    c.delete("robot")
    cx, cy = field_to_canvas(rx, ry)
    h = rh
    hw, hh = ROBOT_IN / 2, ROBOT_IN / 2

    def ltc(lx: float, ly: float) -> tuple:
        return local_to_canvas(cx, cy, h, lx, ly)

    body = [ltc(-hw, -hh), ltc(hw, -hh), ltc(hw, hh), ltc(-hw, hh)]
    c.create_polygon([v for pt in body for v in pt],
                     fill="#b0bec5", outline="#78909c", width=2, tags="robot")
    c.create_line(body[3][0], body[3][1], body[2][0], body[2][1],
                  fill="#ef5350", width=4, tags="robot")

    ww, wl = WHEEL_W_IN / 2, WHEEL_L_IN / 2
    sx = hw + ww
    fy =  hh - WHEEL_L_IN / 2
    by = -(hh - WHEEL_L_IN / 2)

    def draw_wheel(lx: float, ly: float, color: str) -> None:
        pts = [ltc(lx - ww, ly - wl), ltc(lx + ww, ly - wl),
               ltc(lx + ww, ly + wl), ltc(lx - ww, ly + wl)]
        c.create_polygon([v for pt in pts for v in pt],
                         fill=color, outline="#222", width=1, tags="robot")

    draw_wheel(-sx, by, "#212121")
    draw_wheel( sx, by, "#212121")
    draw_wheel(-sx, fy, friction_wheel_color(fl))
    draw_wheel( sx, fy, friction_wheel_color(fr))

    tip = ltc(0, hh * 0.6)
    c.create_line(cx, cy, tip[0], tip[1], fill="#ef5350", width=2,
                  arrow=tk.LAST, arrowshape=(8, 10, 3), tags="robot")
    c.create_oval(cx - 3, cy - 3, cx + 3, cy + 3,
                  fill="white", outline="", tags="robot")
