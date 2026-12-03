"""Top-down course outline with a fixed orientation and live vehicle marker."""

import math
import tkinter as tk

import numpy as np


class CourseMap(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, background="white", highlightthickness=0, width=181, height=160)
        self.set_course(np.empty((0, 2)), (0., 0.))

    def set_course(self, centerline, start):
        self.centerline = centerline
        self.start = np.asarray(start, dtype=float)
        # Leave room to see movement even on an open pad without a marked course.
        self.low, self.high = self.start - 10., self.start + 10.
        if len(centerline):
            self.low = np.minimum(self.low, centerline.min(axis=0))
            self.high = np.maximum(self.high, centerline.max(axis=0))
        self.size = None

    def project(self, position):
        return (position - self.world_center) * self.scale * [1., -1.] + self.canvas_center

    def draw_position(self, position, yaw):
        position = np.asarray(position)
        width, height = self.winfo_width(), self.winfo_height()
        if width < 60 or height < 65:
            return
        if np.any(position < self.low) or np.any(position > self.high):
            margin = .1 * (self.high - self.low)
            self.low = np.minimum(self.low, position - margin)
            self.high = np.maximum(self.high, position + margin)
            self.size = None
        if self.size != (width, height):
            self.draw_course(width, height)
        x, y = self.project(position)
        forward = np.array([math.cos(yaw), -math.sin(yaw)])
        side = np.array([-forward[1], forward[0]])
        center = np.array([x, y])
        triangle = (center + 7. * forward,
                    center - 4. * forward + 4.5 * side,
                    center - 4. * forward - 4.5 * side)
        self.coords(self.car, *np.ravel(triangle))

    def draw_course(self, width, height):
        self.size = (width, height)
        self.world_center = (self.low + self.high) / 2.
        self.canvas_center = np.array([width / 2., (height + 19.) / 2.])
        self.scale = min((width - 30.) / (self.high[0] - self.low[0]),
                         (height - 49.) / (self.high[1] - self.low[1]))
        self.delete("all")
        self.create_text(10, 12, anchor="w", text="小地圖", fill="#142b41",
                         font=("Microsoft JhengHei UI", 10, "bold"))
        if len(self.centerline) >= 2:
            pixels = np.rint(self.project(self.centerline)).astype(int)
            distinct = np.r_[True, np.any(pixels[1:] != pixels[:-1], axis=1)]
            if distinct.sum() >= 2:
                self.create_line(*pixels[distinct].ravel(), fill="#81959e", width=2,
                                 joinstyle="round", tags="map_course")
        x, y = self.project(self.start)
        self.create_oval(x - 7, y - 7, x + 7, y + 7, fill="white", outline="#a25230",
                         width=2, tags="map_start")
        label_on_right = x < width - 42
        self.create_text(x + (9 if label_on_right else -9), y, anchor="w" if label_on_right else "e",
                         text="起點", fill="#813a20", tags="map_start_label")
        self.car = self.create_polygon(x, y, x, y, x, y, fill="#006e6b",
                                       outline="white", width=1, tags="map_car")
