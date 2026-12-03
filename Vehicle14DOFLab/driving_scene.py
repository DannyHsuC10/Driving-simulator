"""Geometry and camera settings for the VTK driving scene."""

from dataclasses import dataclass
from functools import cached_property

import numpy as np

from ._vendor.suspension.project import CORNERS


def road_markings(centerline, width):
    if len(centerline) < 2:
        return centerline, centerline, np.empty((0, 3, 2))
    steps = np.linalg.norm(np.diff(centerline, axis=0), axis=1)
    points = centerline[np.r_[True, steps > 1e-5]]
    if len(points) < 2:
        return points, points, np.empty((0, 3, 2))

    segments = np.diff(points, axis=0)
    length = np.linalg.norm(segments, axis=1)
    normals = np.column_stack((-segments[:, 1], segments[:, 0])) / length[:, None]
    closed = np.linalg.norm(points[-1] - points[0]) <= 1e-5
    before = np.vstack((normals[-1] if closed else normals[0], normals))
    after = np.vstack((normals, normals[0] if closed else normals[-1]))
    # Join the offset lines at each vertex and limit the miter at sharp turns.
    alignment = np.einsum("ij,ij->i", before, after)
    offset = (width / 2.) * (before + after) / np.maximum(.5, 1. + alignment[:, None])

    station = np.r_[0., length.cumsum()]
    starts = np.arange(0., station[-1], 2.6)
    samples = np.minimum(starts[:, None] + [0., .6, 1.2], station[-1])
    dashes = np.stack([np.interp(samples, station, axis) for axis in points.T], axis=-1)
    return points + offset, points - offset, dashes


@dataclass
class DrivingGeometry:
    axles: np.ndarray
    radius: float
    cg_height: float
    road: tuple
    centerline: np.ndarray

    @classmethod
    def build(cls, axles, radius, cg_height, centerline, width):
        return cls(axles, radius, cg_height, road_markings(centerline, width), centerline)

    @cached_property
    def body_mesh(self):
        return tuple(body_faces(self))

    @cached_property
    def wheel_meshes(self):
        return {side: tuple(wheel_faces(self.radius, side)) for side in (-1, 1)}


def rotation(yaw, pitch=0., roll=0.):
    cy, sy = np.cos(yaw), np.sin(yaw)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cr, sr = np.cos(roll), np.sin(roll)
    return (np.array([[cy, -sy, 0.], [sy, cy, 0.], [0., 0., 1.]])
            @ np.array([[cp, 0., -sp], [0., 1., 0.], [sp, 0., cp]])
            @ np.array([[1., 0., 0.], [0., cr, -sr], [0., sr, cr]]))


def value(row, key, fallback=0.):
    reading = row.get(key, fallback)
    return float(reading) if np.isfinite(reading) else fallback


def vehicle_pose(geometry, row):
    world = np.array([row["x_m"], row["y_m"], 0.])
    yaw = np.radians(value(row, "yaw_deg"))
    roll, pitch = np.radians([value(row, "roll_deg"), value(row, "pitch_deg")])
    origin = world + [0., 0., geometry.cg_height + value(row, "heave_mm") / 1000.]
    body = rotation(yaw, pitch, roll)
    hubs = np.column_stack((geometry.axles, np.full(4, geometry.radius - geometry.cg_height)))
    hubs = hubs @ body.T + origin
    hubs[:, 2] += [value(row, f"{corner}_wheel_travel_mm") / 1000. for corner in CORNERS]
    return world, yaw, origin, body, hubs


def body_faces(geometry):
    def prism(front, rear, half_front, half_rear, floor, roof, color, shade):
        bottom = np.array([[front, half_front, floor], [rear, half_rear, floor],
                           [rear, -half_rear, floor], [front, -half_front, floor]])
        top = bottom.copy()
        top[:, 2] = roof
        yield top, color
        for i in range(4):
            j = (i + 1) % 4
            yield np.array([bottom[i], bottom[j], top[j], top[i]]), shade

    front, rear = geometry.axles[0, 0], geometry.axles[2, 0]
    half_track = min(geometry.axles[0, 1], geometry.axles[2, 1])
    base = -geometry.cg_height + .095
    yield from prism(front * .40, rear - .13, .50 * half_track, .65 * half_track, base, .16, "#197b82", "#13545e")
    yield from prism(front + .38, front * .40, .18 * half_track, .50 * half_track, base, .06, "#39a2a2", "#186571")
    yield from prism(front + .43, front + .19, .87 * half_track, .87 * half_track,
                     base - .015, base + .02, "#30838a", "#17434c")
    yield from prism(rear - .18, rear - .40, .88 * half_track, .88 * half_track, .19, .23, "#39a2a2", "#13545e")
    yield from prism(front * .09, rear * .44, .28 * half_track, .38 * half_track, .16, .185, "#182a35", "#14232b")
    yield from prism(rear * .10, rear * .30, .18 * half_track, .18 * half_track, .185, .29, "#f3bb67", "#b77e38")


def wheel_faces(radius, side):
    phase = np.linspace(0., 2. * np.pi, 16, endpoint=False)
    radial = np.column_stack((np.cos(phase), np.zeros(len(phase)), np.sin(phase)))
    offset = np.array([0., .09 * side, 0.])
    outside, inside = offset + radius * radial, -offset + radius * radial
    for i in range(len(phase)):
        j = (i + 1) % len(phase)
        yield np.array([outside[i], outside[j], inside[j], inside[i]]), "#202e37" if i % 2 else "#293943"
    yield outside, "#17252d"
    yield inside, "#17252d"
    yield np.array([0., .092 * side, 0.]) + .62 * radius * radial, "#778c97"


def wheel_marker(radius, side):
    y, z = .093 * side, -.012 * side
    return np.array([[0., y, z], [.57 * radius, y, z], [.57 * radius, y, -z], [0., y, -z]])


# Chase offsets in metres (behind, right, above, ahead), then zoom, vertical framing and far clip.
CAMERA_VIEWS = {
    "跟車": (5.5, 3.4, 3.2, 1.05, 1., .55, 30.),
    "後上方跟車": (6.2, 0., 5.3, 4.6, .95, .50, 75.),
    "俯視": (6., 1.5, 16.5, 7.3, .77, .54, 65.),
}


class Camera:
    def __init__(self, center, yaw, width, height, view):
        behind, right_offset, height_offset, look_ahead, zoom, self.center_y, self.far = CAMERA_VIEWS[view]
        forward = np.array([np.cos(yaw), np.sin(yaw), 0.])
        left = np.array([-forward[1], forward[0], 0.])
        self.eye = center - behind * forward - right_offset * left + np.array([0., 0., height_offset])
        target = center + look_ahead * forward
        direction = target - self.eye
        direction /= np.linalg.norm(direction)
        right = np.cross(direction, [0., 0., 1.])
        right /= np.linalg.norm(right)
        self.axes = np.array([right, np.cross(right, direction), direction])
        self.focal = zoom * min(width * 1.2, height * 1.18)
