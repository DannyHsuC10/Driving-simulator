"""Driving canvas and live instruments for the workbench."""

import math
import tkinter as tk
from tkinter import ttk

import numpy as np

from ._vendor.suspension.engine import G
from ._vendor.suspension.project import CORNERS

from .course_map import CourseMap
from .driving_scene import CAMERA_VIEWS, value


INK = "#142b41"
MUTED = "#506579"
GRID = "#d7e2e9"
COLORS = ("#245e9b", "#376c94", "#197b82", "#57a5a0")


class DrivingView(ttk.Frame):
    def __init__(self, parent):
        super().__init__(parent, padding=7)
        self.geometry = None
        self.camera = tk.StringVar(value="跟車")
        self.vtk_scene = None
        self.renderer_error = None
        self.speed_text = tk.StringVar(value="— km/h")
        self.g_limit, self.load_limit = 2., 1500.
        self.resize_job = None
        self.columnconfigure(0, weight=1)
        self.rowconfigure(1, weight=1)
        self.toolbar = controls = ttk.Frame(self)
        controls.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        camera = ttk.Combobox(controls, textvariable=self.camera, values=tuple(CAMERA_VIEWS), width=12, state="readonly")
        camera.pack(side="left", padx=(6, 0))
        camera.bind("<<ComboboxSelected>>", lambda event: self.render())
        ttk.Label(controls, textvariable=self.speed_text, font=("Segoe UI", 13, "bold")).pack(side="right")

        content = ttk.Frame(self)
        content.grid(row=1, column=0, sticky="nsew")
        content.columnconfigure(0, weight=1)
        content.rowconfigure(0, weight=1)
        self.scene = tk.Frame(content, background="#dae6e4", width=240, height=235)
        self.scene.grid(row=0, column=0, sticky="nsew", padx=(0, 7))
        self.scene_message = tk.Label(self.scene, background="#dae6e4", foreground=MUTED)
        self.scene.bind("<Map>", self.resize)
        self.scene.bind("<Destroy>", self.close_renderer)
        self.pedals = tk.Canvas(content, background="white", highlightthickness=0, height=69)
        self.pedals.grid(row=1, column=0, sticky="ew", padx=(0, 7), pady=(6, 0))
        instruments = ttk.Frame(content)
        instruments.grid(row=0, column=1, rowspan=2, sticky="nsew")
        instruments.columnconfigure(0, weight=1)
        instruments.rowconfigure((0, 1, 2), weight=1)
        self.course_map = CourseMap(instruments)
        self.course_map.grid(row=0, column=0, sticky="nsew", pady=(0, 5))
        self.accel = tk.Canvas(instruments, background="white", highlightthickness=0, width=181, height=110)
        self.accel.grid(row=1, column=0, sticky="nsew", pady=(0, 5))
        self.loads = tk.Canvas(instruments, background="white", highlightthickness=0, width=181, height=110)
        self.loads.grid(row=2, column=0, sticky="nsew")
        for canvas in (self.scene, self.pedals, self.course_map, self.accel, self.loads):
            canvas.bind("<Configure>", self.resize)

    def resize(self, _event=None):
        if self.resize_job is None:
            self.resize_job = self.after_idle(self.redraw)

    def redraw(self):
        self.resize_job = None
        self.render()

    def close_renderer(self, _event=None):
        if self.vtk_scene is not None:
            self.vtk_scene.close()
            self.vtk_scene = None

    def show_scene_message(self, message):
        if self.vtk_scene is not None:
            self.vtk_scene.hide()
        self.scene_message.configure(text=message, wraplength=max(100, self.scene.winfo_width() - 24))
        self.scene_message.place(relx=.5, rely=.5, anchor="center")

    def scene_size(self):
        size = self.scene.winfo_width(), self.scene.winfo_height()
        if min(size) < 120 or not self.scene.winfo_ismapped():
            return None
        if self.vtk_scene is None and self.renderer_error is None:
            try:
                from .vtk_driving_scene import VtkDrivingScene

                self.vtk_scene = VtkDrivingScene(self.scene)
            except ImportError:
                self.renderer_error = "試駕畫面需要 Windows 版 VTK。請安裝 requirements.txt 中的依賴後重新啟動。"
            except (OSError, RuntimeError) as error:
                self.renderer_error = f"無法開啟 VTK 試駕畫面。\n{error}"
        if self.renderer_error is not None:
            self.show_scene_message(self.renderer_error)
            return None
        if not self.vtk_scene.window.GetShowWindow():
            self.scene_message.place_forget()
        return size

    def draw_preview(self, position, heading, road):
        size = self.scene_size()
        if size is not None:
            self.vtk_scene.draw_preview(position, heading, road, size, self.camera.get())

    def draw_row(self, row):
        self.speed_text.set(f"{3.6 * row['speed_mps']:.1f} km/h")
        size = self.scene_size()
        if size is not None:
            self.vtk_scene.draw(self.geometry, row, size, self.camera.get())
        self.draw_pedals(row)
        self.draw_acceleration(row)
        self.draw_loads(row)

    def draw_pedals(self, row):
        canvas = self.pedals
        width = canvas.winfo_width()
        canvas.delete("all")
        steering_left = width - 106
        bar_end = max(49, steering_left - 52)
        for y, title, key, color in ((20, "油門", "throttle", "#197b82"), (49, "煞車", "brake", "#b95031")):
            reading = value(row, key, np.nan)
            canvas.create_text(9, y, text=title, anchor="w", fill=INK)
            canvas.create_rectangle(49, y - 5, bar_end, y + 5, fill="#e4ecf0", outline="")
            if np.isfinite(reading):
                right = 49 + (bar_end - 49) * float(np.clip(reading, 0., 1.))
                canvas.create_rectangle(49, y - 5, right, y + 5, fill=color, outline="", tags=key)
            canvas.create_text(steering_left - 8, y, text=f"{reading:.0%}" if np.isfinite(reading) else "—",
                               anchor="e", fill=INK)
        self.draw_steering(row, steering_left)

    def draw_steering(self, row, left):
        canvas = self.pedals
        command = value(row, "steer_command_deg", np.nan)
        available = np.isfinite(command)
        angle = math.radians(-command) if available else 0.
        color = INK if available else GRID
        x, y, radius = left + 53, 43, 16
        canvas.create_line(left, 9, left, 60, fill=GRID)
        canvas.create_text(x, 11, text="Steering Cmd", fill=INK, font=("Segoe UI", 9, "bold"))
        canvas.create_oval(x - radius, y - radius, x + radius, y + radius, outline=color, width=2)
        for spoke in (-math.pi / 2., math.pi / 2., math.pi):
            direction = angle + spoke
            canvas.create_line(x, y, x + radius * math.sin(direction), y - radius * math.cos(direction),
                               fill=color, width=2)
        canvas.create_oval(x - 3, y - 3, x + 3, y + 3, fill=color, outline="")
        canvas.create_line(x + (radius - 4) * math.sin(angle), y - (radius - 4) * math.cos(angle),
                           x + radius * math.sin(angle), y - radius * math.cos(angle),
                           fill="#197b82" if available else GRID, width=3, tags="steering_marker")
        canvas.create_text(x, 63, text=f"{command:+.1f}°" if available else "—",
                           fill=INK, font=("Segoe UI", 8), tags="steering_reading")

    def draw_acceleration(self, row):
        canvas = self.accel
        width, height = canvas.winfo_width(), canvas.winfo_height()
        canvas.delete("all")
        canvas.create_text(10, 12, text="加速度圓 (g)", anchor="w", fill=INK, font=("Microsoft JhengHei UI", 10, "bold"))
        x, y = width / 2., (height + 1.) / 2.
        radius = max(2., min(x - 24., y - 31.))
        canvas.create_line(x - radius, y, x + radius, y, fill=GRID)
        canvas.create_line(x, y - radius, x, y + radius, fill=GRID)
        for fraction in (.5, 1.):
            rr = fraction * radius
            canvas.create_oval(x - rr, y - rr, x + rr, y + rr, outline=GRID)
        canvas.create_text(x, y - radius - 9, text="+ax", fill=MUTED, font=("Segoe UI", 8))
        canvas.create_text(x - radius - 11, y, text="+ay", fill=MUTED, font=("Segoe UI", 8))
        canvas.create_text(width - 7, 12, text=f"±{self.g_limit:g}", anchor="e", fill=MUTED)
        ax, ay = value(row, "ax_mps2", np.nan) / G, value(row, "ay_mps2") / G
        if np.isfinite(ax):
            px, py = x - ay * radius / self.g_limit, y - ax * radius / self.g_limit
            canvas.create_line(x, y, px, py, fill="#5b979a", tags="g_vector")
            canvas.create_oval(px - 4, py - 4, px + 4, py + 4, fill="#197b82", outline="white", tags="g_point")
        x_label = f"{ax:+.2f}" if np.isfinite(ax) else "—"
        canvas.create_text(x, height - 13, text=f"ax {x_label}   ay {ay:+.2f}", fill=INK, tags="g_reading")

    def draw_loads(self, row):
        canvas = self.loads
        width, height = canvas.winfo_width(), canvas.winfo_height()
        canvas.delete("all")
        canvas.create_text(10, 12, text="四輪輪荷 (N)", anchor="w", fill=INK, font=("Microsoft JhengHei UI", 10, "bold"))
        canvas.create_text(width - 8, 12, text=f"{self.load_limit:.0f}", anchor="e", fill=MUTED)
        top, bottom = 36., height - 24.
        canvas.create_line(8, top, width - 8, top, fill=GRID, dash=(3, 3))
        canvas.create_line(8, bottom, width - 8, bottom, fill=GRID)
        span = (width - 16.) / 4.
        for i, (corner, color) in enumerate(zip(CORNERS, COLORS)):
            x = 8. + (i + .5) * span
            reading = value(row, f"{corner}_fz_n", np.nan)
            y = bottom
            if np.isfinite(reading):
                y -= (bottom - top) * float(np.clip(reading / self.load_limit, 0., 1.))
                canvas.create_rectangle(x - span * .28, y, x + span * .28, bottom,
                                        fill=color, outline="", tags=f"load_{corner}")
            canvas.create_text(x, y - 8, text=f"{reading:.0f}" if np.isfinite(reading) else "—",
                               fill=INK, font=("Segoe UI", 8), tags=f"value_{corner}")
            canvas.create_text(x, bottom + 12, text=corner, fill=MUTED, font=("Segoe UI", 9))
