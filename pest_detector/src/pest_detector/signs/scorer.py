"""Scorer: scoring a run against the simulated world's answer key."""
from __future__ import absolute_import, division

import math

# Answer-key types the detector can't see: the camera is tilted down and the joists are overhead
OUT_OF_VIEW = {"damaged_wood": "overhead joists are above the camera's view"}
# What each decoy could be mistaken for
LOOK_ALIKE = {"mud_smear": "termite_mud_tube", "pebbles": "rodent_droppings", "water_stain": "damaged_wood"}
MATCH_RADIUS = 0.5  # a reported sign this close (m) to an answer-key sign of the same kind finds it


class Scorer(object):
    """Simulation only. Scores the reported signs against the world's answer key
    (spiderbot_gazebo writes it with the world): signs found and missed, false alarms,
    decoys ignored, and how close the robot came to each sign.

    truth: the answer key's signs, dicts with type, x, y (world frame), where (a
    description) and decoy (true/false)."""

    def __init__(self, truth):
        self.truth = truth
        self.path = []  # the robot's true positions (world frame), for "closest approach"

    def add_position(self, x, y):
        """The robot's true position now; kept every 5 cm."""
        if not self.path or math.hypot(x - self.path[-1][0], y - self.path[-1][1]) > 0.05:
            self.path.append((x, y))

    def lines(self, found):
        """The report's scoring section. found: the reported signs as (label, world position)."""

        def detected(kind, x, y):
            return [p for label, p in found if label == kind and math.hypot(p[0] - x, p[1] - y) <= MATCH_RADIUS]

        def closest(x, y):
            return min(math.hypot(px - x, py - y) for px, py in self.path) if self.path else float("nan")

        real = [t for t in self.truth if not t["decoy"]]
        detectable = [t for t in real if t["type"] not in OUT_OF_VIEW]
        hits = [t for t in detectable if detected(t["type"], t["x"], t["y"])]
        decoys = [t for t in self.truth if t["decoy"]]
        fooled = [t for t in decoys if detected(LOOK_ALIKE.get(t["type"], ""), t["x"], t["y"])]
        false_alarms = [(label, p) for label, p in found if not any(
            t["type"] == label and math.hypot(t["x"] - p[0], t["y"] - p[1]) <= MATCH_RADIUS for t in real)]
        lines = ["## Scoring against the simulation's answer key", "",
                 "- Found **%d of %d** detectable pest signs." % (len(hits), len(detectable)),
                 "- False alarms: **%d**." % len(false_alarms),
                 "- Decoys ignored: **%d of %d**." % (len(decoys) - len(fooled), len(decoys)), "",
                 "| Answer-key sign | Where | Result | Robot's closest approach |", "|---|---|---|---|"]
        for t in self.truth:
            if t["decoy"]:
                result = "decoy, wrongly reported" if t in fooled else "decoy, correctly ignored"
            elif t["type"] in OUT_OF_VIEW:
                result = "not detectable (%s)" % OUT_OF_VIEW[t["type"]]
            else:
                result = "**found**" if t in hits else "missed"
            lines.append("| %s | %s | %s | %.1f m |" % (t["type"], t["where"], result, closest(t["x"], t["y"])))
        for label, p in false_alarms:
            lines.append("| (false alarm) %s | %.2f, %.2f in world | reported, but nothing there | |" % (label, p[0], p[1]))
        return lines + [""]
