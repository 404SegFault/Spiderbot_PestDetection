"""MoistureMap: the soil moisture measured so far."""
from __future__ import absolute_import, division

import math

import numpy as np

RADIUS = 0.6  # probe readings this close to a sign (m) count as its soil moisture


class MoistureMap(object):
    """The latest /moisture_map from spiderbot_mapping: a nav_msgs/OccupancyGrid in the
    map frame where 0 = not measured and 1-98 = moisture. The probe only measures where
    the robot has walked, so most cells are unmeasured."""

    def __init__(self):
        self.grid = None

    def update(self, grid):
        self.grid = grid

    def near(self, x, y, radius=RADIUS):
        """Mean measured moisture within radius of map position (x, y), or None if none
        has been measured there."""
        m = self.grid
        if m is None:
            return None
        info = m.info
        grid = np.array(m.data, dtype=np.int16).reshape(info.height, info.width)
        i0, j0 = int((x - info.origin.position.x) / info.resolution), int((y - info.origin.position.y) / info.resolution)
        r = int(math.ceil(radius / info.resolution))
        patch = grid[max(j0 - r, 0):j0 + r + 1, max(i0 - r, 0):i0 + r + 1]
        measured = patch[patch > 0]
        return float(measured.mean()) if measured.size else None

    def measured(self):
        """The moisture of every measured cell (numpy array) and the area of one cell (m2),
        or None if nothing has been measured yet."""
        m = self.grid
        if m is None:
            return None
        values = np.array(m.data, dtype=np.int16)
        values = values[values > 0]
        return (values, m.info.resolution ** 2) if values.size else None
