"""Spot: a place on the route to stand and look."""
from __future__ import absolute_import, division


class Spot(object):
    """A place to stand and look: map pose (x, y, yaw), plus the keys of the target cells
    it should newly see and what each is worth."""

    def __init__(self, x, y, yaw, keys, weights):
        self.x, self.y, self.yaw = x, y, yaw
        self.keys, self.weights = keys, weights

    def gain(self, seen):
        """Weighted amount of its targets not yet in the set of seen keys."""
        return float(sum(w for k, w in zip(self.keys.tolist(), self.weights.tolist()) if k not in seen))
