"""Sample a closed LINE/ARC test course."""

from pathlib import Path

import numpy as np

from ._vendor.lapsim.track import read_sections


DEFAULT_TRACK_WIDTH_M = 5.


class Track:
    def __init__(self, sections, width):
        self.half_width = width / 2.
        endpoints = zip(sections, sections[1:] + sections[:1])
        if any(np.hypot(a.x[-1] - b.x[0], a.y[-1] - b.y[0]) > .01 for a, b in endpoints):
            raise ValueError("Track requires connected LINE/ARC sections and a closed centerline")
        self.xy = np.concatenate([np.column_stack((part.x[:-1], part.y[:-1])) for part in sections])
        delta = np.roll(self.xy, -1, axis=0) - self.xy
        segments = np.linalg.norm(delta, axis=1)
        if len(segments) < 5 or np.any(segments <= 1e-6):
            raise ValueError("Track requires at least five distinct centerline segments")
        self.heading = np.arctan2(delta[0, 1], delta[0, 0])

    @classmethod
    def from_csv(cls, path, *, width=DEFAULT_TRACK_WIDTH_M, step=.35):
        if not np.isfinite([width, step]).all() or min(width, step) <= 0:
            raise ValueError("Track width and sampling distance must be finite and positive")
        return cls(read_sections(Path(path), width, step), width)
