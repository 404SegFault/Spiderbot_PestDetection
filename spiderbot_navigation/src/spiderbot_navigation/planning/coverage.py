"""Coverage: what the camera has seen so far."""
from __future__ import absolute_import, division

import numpy as np


class Coverage(object):
    """What the camera has seen so far, as a set of grid cell keys (see grid.key()), so it
    survives the planning grid being rebuilt as SLAM's map grows."""

    def __init__(self):
        self.seen = set()

    def mark(self, grid, x, y, yaw):
        """Record the target cells the camera sees with the robot at map pose (x, y, yaw)."""
        _, cells = grid.view([(x, y)], yaw)
        cells = cells[grid.target[cells]]
        self.seen.update(grid.keys[cells].tolist())

    def mask(self, grid):
        """grid's cells seen so far, as a flat bool array."""
        return np.in1d(grid.keys, np.fromiter(self.seen, dtype=np.int64, count=len(self.seen)))
