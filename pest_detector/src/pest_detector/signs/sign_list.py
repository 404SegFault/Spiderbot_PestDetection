"""SignList: merging sightings into signs, and confirming them."""
from __future__ import absolute_import, division

from pest_detector.signs.sign import Sign

# Sightings of the same kind within this distance (m) are one sign. Tubes stay tight: they
# can be under half a metre apart along a wall.
MERGE_RADIUS = {"termite_mud_tube": 0.3, "rodent_droppings": 0.5, "rodent_burrow": 0.4}
# Confirmed signs of the same kind this close (m) are reported as one: a sign's position
# drifts as sightings average in, so twins can survive the merge above.
CONSOLIDATE_RADIUS = {"termite_mud_tube": 0.3, "rodent_droppings": 0.75, "rodent_burrow": 0.6}


class SignList(object):
    """Every sign seen so far. Each sighting merges into the nearest sign of the same kind
    within MERGE_RADIUS, or starts a new one. A sign is confirmed once it's been seen
    `confirm` times, which filters out one-off false detections."""

    def __init__(self, confirm):
        self.confirm = confirm
        self.signs = []  # Sign, in the order they were first seen

    def add(self, label, pos, score, stamp):
        """One sighting: a sign of kind `label` at map position pos (numpy x, y, z)."""
        near = [s for s in self.signs if s.label == label and s.distance_to(pos) <= MERGE_RADIUS[label]]
        if near:
            min(near, key=lambda s: s.distance_to(pos)).add_sighting(pos, score, stamp)
        else:
            self.signs.append(Sign(label, pos, score, stamp))

    def confirmed(self):
        """The confirmed signs, as copies (rating them doesn't change the list). Twins
        within CONSOLIDATE_RADIUS are folded into the more-seen one, and droppings right
        by a burrow are dropped."""
        signs = []
        for s in sorted((s for s in self.signs if s.n >= self.confirm), key=lambda s: -s.n):
            twin = next((k for k in signs if k.label == s.label and
                         k.distance_to(s.pos) <= CONSOLIDATE_RADIUS[s.label]), None)
            if twin is None:
                signs.append(s.copy())
            else:
                twin.absorb(s)
        burrows = [s.pos for s in signs if s.label == "rodent_burrow"]
        # From further away a burrow's hole can break up into specks that look like droppings
        return [s for s in signs if not (s.label == "rodent_droppings" and any(
            s.distance_to(b) < 0.3 for b in burrows))]
