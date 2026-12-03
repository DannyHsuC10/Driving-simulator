"""Live keyboard driving and instruments for the desktop workbench."""

import math
from time import monotonic
import tkinter as tk
from tkinter import messagebox, ttk

import numpy as np

from ._vendor.suspension.engine import G
from ._vendor.suspension.project import CORNERS
from .driving_scene import road_markings
from .driving_view import DrivingView
from .manual_drive import DRIVE_KEYS, DriveLoop


class DrivingTest(DrivingView):
    def __init__(self, parent, *, start, save):
        super().__init__(parent)
        self.drive = None
        self.loop = None
        self.preview = None
        self.start_drive = start
        self.save_drive = save
        self.keys = set()
        self.space_held = False
        self.releases = {}
        self.timer = None
        self.running = False
        self.displayed_time = 0.
        self.info = tk.StringVar(value="按「開始試駕」載入目前設定")
        self.play = ttk.Button(self.toolbar, text="開始試駕", command=self.toggle, style="Run.TButton")
        self.play.pack(side="left", padx=(6, 0))
        self.restart = ttk.Button(self.toolbar, text="重新試駕", command=self.restart_drive, state="disabled")
        self.restart.pack(side="left", padx=(4, 0))
        self.save = ttk.Button(self.toolbar, text="儲存遙測", command=self.save_session, state="disabled")
        self.save.pack(side="left", padx=(4, 0))
        controls = ttk.Frame(self)
        controls.grid(row=2, column=0, sticky="ew", pady=(6, 0))
        ttk.Label(controls, text="W／↑ 油門　S／↓ 煞車　A／← 左轉　D／→ 右轉　空白鍵 暫停／繼續").pack(anchor="w")
        ttk.Label(controls, textvariable=self.info).pack(anchor="w")
        self.scene.configure(takefocus=True)
        self.scene.bind("<Button-1>", lambda event: self.scene.focus_set())
        self.scene_message.bind("<Button-1>", lambda event: self.scene.focus_set())
        self.scene.bind("<KeyPress>", self.press)
        self.scene.bind("<KeyRelease>", self.release)
        self.scene.bind("<FocusOut>", self.lose_focus)
        self.bind("<Unmap>", lambda event: self.pause())

    def press(self, event):
        key = event.keysym.lower()
        if key in DRIVE_KEYS or key == "space":
            if key in self.releases:
                self.after_cancel(self.releases.pop(key))
            if key == "space":
                if not self.space_held:
                    self.space_held = True
                    self.toggle()
            elif self.running:
                self.keys.add(key)
                self.loop.set_keys(self.keys)
            return "break"

    def release(self, event):
        key = event.keysym.lower()
        if (key in self.keys or key == "space") and key not in self.releases:
            # A repeat press can follow a synthetic release before the next idle.
            self.releases[key] = self.after_idle(self.finish_release, key)
            return "break"

    def finish_release(self, key):
        self.releases.pop(key, None)
        self.keys.discard(key)
        if key == "space":
            self.space_held = False
        elif self.running:
            self.loop.set_keys(self.keys)

    def lose_focus(self, _event):
        self.pause()
        self.space_held = False

    def toggle(self):
        if self.running:
            self.pause()
        elif self.drive is None:
            self.restart_drive()
        else:
            self.resume()

    def restart_drive(self):
        self.pause()
        try:
            drive, geometry, course_name = self.start_drive()
        except (OSError, TypeError, ValueError, KeyError, RuntimeError) as error:
            messagebox.showerror("無法開始試駕", str(error), parent=self)
            return
        if self.loop is not None:
            self.loop.close()
        self.drive, self.geometry, self.course_name = drive, geometry, course_name
        self.course_map.set_course(geometry.centerline, drive.state[:2])
        self.loop = DriveLoop(drive)
        self.restart.configure(state="normal")
        self.save.configure(state="disabled")
        self.displayed_time = 0.
        self.g_limit, self.load_limit = 2., 1500.
        self.resume()

    def resume(self):
        self.scene.focus_set()
        self.running = True
        self.play.configure(text="暫停")
        self.render()
        self.loop.resume()
        self.timer = self.after(33, self.tick)

    def pause(self):
        self.running = False
        for key in self.keys:
            if key in self.releases:
                self.after_cancel(self.releases.pop(key))
        self.keys.clear()
        if self.timer is not None:
            self.after_cancel(self.timer)
            self.timer = None
        if self.drive is not None:
            self.loop.pause()
            self.play.configure(text="繼續")
            self.render()

    def close(self):
        self.pause()
        if self.loop is not None:
            self.loop.close()
        self.close_renderer()

    def save_session(self):
        self.pause()
        self.save_drive(self.drive)

    def tick(self):
        self.timer = None
        if not self.running:
            return
        now = monotonic()
        error = self.loop.error
        if error is not None:
            self.pause()
            messagebox.showerror("試駕已暫停", str(error), parent=self)
            return
        if self.drive.rows[-1]["time_s"] != self.displayed_time:
            self.render()
        elapsed_ms = round(1000. * (monotonic() - now))
        self.timer = self.after(max(8, 33 - elapsed_ms), self.tick)

    def preview_track(self, track):
        self.preview = None
        if track is not None:
            centerline = np.vstack((track.xy, track.xy[0]))
            self.preview = track.xy[0], track.heading, road_markings(centerline, 2. * track.half_width)
            self.course_map.set_course(centerline, track.xy[0])
        else:
            self.course_map.set_course(np.empty((0, 2)), (0., 0.))
        self.render()

    def render(self):
        if self.drive is None:
            if self.preview is not None:
                position, heading, road = self.preview
                self.draw_preview(position, heading, road)
                self.course_map.draw_position(position, heading)
            else:
                self.show_scene_message(self.renderer_error or "開始試駕後可使用 WASD 或方向鍵")
                self.course_map.draw_position((0., 0.), 0.)
            return
        row = self.drive.rows[-1]
        if self.displayed_time == 0. and row["time_s"] > 0.:
            self.save.configure(state="normal")
        self.displayed_time = row["time_s"]
        self.g_limit = max(self.g_limit, math.ceil(2. * math.hypot(row["ax_mps2"], row["ay_mps2"]) / G) / 2.)
        self.load_limit = max(self.load_limit, 250. * math.ceil(
            max(row[f"{corner}_fz_n"] for corner in CORNERS) / 250.))
        status = "試駕中" if self.running else "已暫停"
        assistance = "".join(f"　{name} 介入" for name in ("ABS", "TCS")
                             if row[f"{name.lower()}_reduction"] > .01)
        self.info.set(f"{status}　{self.course_name}　{row['distance_m']:.1f} m{assistance}")
        self.draw_row(row)
        self.course_map.draw_position((row["x_m"], row["y_m"]), math.radians(row["yaw_deg"]))
