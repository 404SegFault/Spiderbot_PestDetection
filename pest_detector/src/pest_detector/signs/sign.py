"""Sign: one pest sign on the map."""
from __future__ import absolute_import, division

import copy
import math

from pest_detector.labels import NAMES


class Sign(object):
    """One pest sign on the map: what kind it is, where, and how often and how confidently
    it's been seen. Each sighting averages into its position.

      label     one of labels.LABELS
      pos       numpy (x, y, z) in the map frame
      n         sightings
      score     the detector's highest confidence for it, 0-1
      first     time first seen (s)
      last      time last seen (s)
      moisture  soil moisture near it (None if not measured)
      risk      "HIGH" or "MEDIUM"
                moisture and risk are set when it's rated (signs.risk.rate), on the
                copies SignList.confirmed() returns"""

    def __init__(self, label, pos, score, stamp):
        self.label, self.pos, self.n, self.score = label, pos, 1, score
        self.first = self.last = stamp
        self.moisture = self.risk = None

    @property
    def name(self):
        """What the report calls it, e.g. "Termite mud tube"."""
        return NAMES[self.label]

    def distance_to(self, pos):
        """Distance (m) from this sign to a map position, on the floor plan (x, y only)."""
        return math.hypot(self.pos[0] - pos[0], self.pos[1] - pos[1])

    def add_sighting(self, pos, score, stamp):
        """Another sighting of this sign, at map position pos."""
        self.pos = (self.pos * self.n + pos) / (self.n + 1)
        self.n += 1
        self.score = max(self.score, score)
        self.last = stamp

    def absorb(self, twin):
        """Fold in a twin (another sign of the same kind close by), weighted by sightings."""
        self.pos = (self.pos * self.n + twin.pos * twin.n) / (self.n + twin.n)
        self.n += twin.n
        self.score = max(self.score, twin.score)
        self.first = min(self.first, twin.first)

    def copy(self):
        return copy.copy(self)  # pos is replaced, never changed in place, so sharing it is safe
