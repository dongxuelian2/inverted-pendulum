"""Capsule links, circular obstacles, rectangular enclosure and joint limits."""

from dataclasses import dataclass

import numpy as np

from .model import DOWN, UP


@dataclass(frozen=True)
class Scene:
    name: str
    walls: tuple
    disks: tuple = ()
    angle_max: tuple = (3.9, 2.70, 2.70)
    speed_max: tuple = (15., 23., 25.)
    torque_max: float = 12.
    duration: float = 2.4

    def __post_init__(self):
        if (np.shape(self.walls) != (2, 2) or np.shape(self.angle_max) != (3,)
                or np.shape(self.speed_max) != (3,)
                or (len(self.disks) and np.shape(self.disks) != (len(self.disks), 3))):
            raise ValueError("Invalid scene dimensions")
        values = np.r_[np.ravel(self.walls), np.ravel(self.disks), self.angle_max,
                       self.speed_max, self.torque_max, self.duration]
        if (not np.isfinite(values).all() or np.any(np.diff(self.walls, axis=-1) <= 0)
                or any(d[2] <= 0 for d in self.disks) or min(self.angle_max) <= 0
                or min(self.speed_max) <= 0 or self.torque_max <= 0 or self.duration <= 0):
            raise ValueError("Invalid scene parameters")

    def endpoints_fit(self, plant, direction):
        endpoints = np.stack((DOWN, direction * UP))
        return np.min(clearances(plant, self, endpoints[:, :3])) > 0 and (
            np.abs(endpoints[:, :3]) < self.angle_max).all()


def point_segment(point, a, b):
    d = b - a
    fraction = np.sum((point - a) * d, axis=-1) / np.sum(d * d, axis=-1)
    closest = a + np.clip(fraction, 0, 1)[..., None] * d
    return np.linalg.norm(point - closest, axis=-1)


def cross(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def segment_distance(a, b, c, d):
    nearest = np.minimum.reduce((point_segment(a, c, d), point_segment(b, c, d),
                                 point_segment(c, a, b), point_segment(d, a, b)))
    # A transversal crossing can have positive distances at all four endpoints.
    ab, cd = b - a, d - c
    crossing = ((cross(ab, c - a) * cross(ab, d - a) < 0)
                & (cross(cd, a - c) * cross(cd, b - c) < 0))
    return np.where(crossing, 0., nearest)


def clearances(plant, scene, q):
    """Signed boundary gaps in meters. Last column is nonadjacent self clearance."""
    p = plant.joints(q)
    a, b = p[..., :-1, :], p[..., 1:, :]
    lower, upper = np.asarray(scene.walls).T
    walls = np.concatenate(((p - lower).min(axis=-2), (upper - p).min(axis=-2)), axis=-1)
    obstacles = [point_segment(np.array([x, y]), a, b) - r - plant.radius
                 for x, y, r in scene.disks]
    self_gap = segment_distance(a[..., 0, :], b[..., 0, :],
                                a[..., 2, :], b[..., 2, :]) - 2 * plant.radius
    return np.concatenate((walls - plant.radius, *obstacles, self_gap[..., None]), axis=-1)


def margins(plant, scene, state, torque):
    gaps = clearances(plant, scene, state[..., :3])
    return np.stack((gaps[..., :-1].min(axis=-1), gaps[..., -1],
                     np.min(scene.angle_max - np.abs(state[..., :3]), axis=-1),
                     np.min(scene.speed_max - np.abs(state[..., 3:]), axis=-1),
                     scene.torque_max - np.abs(torque)), axis=-1)


SCENES = {
    "open": Scene("Open chamber", ((-1., 1.), (-1., 1.))),
    "slalom": Scene("Staggered posts", ((-.65, .65), (-.97, .97)),
                    ((.27, -.52, .095), (-.25, .53, .115))),
    "gates": Scene("Offset gates", ((-.61, .68), (-.98, .98)),
                   ((-.27, -.53, .105), (.34, .55, .11), (.53, -.15, .085))),
    "keyhole": Scene("Keyhole bend", ((-.63, .59), (-.95, .95)),
                     ((-.29, -.51, .10), (-.47, .38, .09), (.28, .53, .11)),
                     speed_max=(15., 24., 28.), torque_max=13., duration=2.8),
}
