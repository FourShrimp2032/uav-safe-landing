"""A downward ultrasonic rangefinder over the analytic test worlds.

The sensor reports its first echo: the distance to the nearest surface
point inside its cone. The surface around the landing spot is sampled once
on a grid, so a whole descent stays fast.
"""
import math

import numpy as np

from make_worlds import terrain_height


def surface_height(world, x, y):
    h = terrain_height(world, x, y)
    for o in world["objects"]:
        if o["kind"] == "rock":
            s = o["size"]
            if abs(x - o["x"]) < s / 2 and abs(y - o["y"]) < 0.4 * s:
                h = max(h, terrain_height(world, o["x"], o["y"]) + 0.6 * s)
        if o["kind"] == "bush":
            d2 = (x - o["x"]) ** 2 + (y - o["y"]) ** 2
            if d2 < o["r"] ** 2:
                h = max(h, 0.6 * o["r"] + math.sqrt(o["r"] ** 2 - d2))
    return h


class Sonar:
    def __init__(self, world, xy, radius=2.0, step=0.03, cone_deg=40.0,
                 range_min=0.28, range_max=7.5):
        g = np.arange(-radius, radius + step / 2, step)
        X, Y = np.meshgrid(xy[0] + g, xy[1] + g)
        Z = np.vectorize(lambda x, y: surface_height(world, x, y))(X, Y)
        self.pts = np.c_[X.ravel(), Y.ravel(), Z.ravel()]
        self.cos_half = math.cos(math.radians(cone_deg / 2))
        self.range_min, self.range_max = range_min, range_max

    def read(self, sensor_xyz):
        d = self.pts - np.asarray(sensor_xyz, float)
        r = np.linalg.norm(d, axis=1)
        keep = (-d[:, 2] >= self.cos_half * r) & (r >= self.range_min) & (r <= self.range_max)
        return float(r[keep].min()) if keep.any() else math.inf
